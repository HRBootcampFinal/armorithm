"""위협 구역 판단 모델 v0.7.7 시험 (저장소 단독 실행용).

얇은 상자 격자 보완, 가시선 경계 처리(J_HOLD), L2 시간 1.5 s. v0.7.6 설정은 옛 동작을 재현해야 한다.
합성 시험이다 (평지·가정 트랙). 실제 환경 검증이 아니다.
"""
import ast
import copy
import os
import unittest

import numpy as np

from tank_autonomy.decide.threat import config
from tank_autonomy.decide.threat.inputs import InputReceiver, Msg
from tank_autonomy.decide.threat.inputs.model import (EnemyTrack, InputFrame, InputQuality, OwnState,
                                                      TerrainGrid, TurretSpec)
from tank_autonomy.decide.threat.inputs.terrain_adapter import grid_from_local
from tank_autonomy.decide.threat.quality import Q
from tank_autonomy.decide.threat.zones import CODE, compute_escape
from tank_autonomy.decide.threat.zones import boundary as B
from tank_autonomy.decide.threat.zones.threat import angdiff, compute_threat

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
N = 260                       # 260 × 260 m, 2 m 칸 → 130 × 130
C = 2.0
EX, EZ = 130.0, 20.0


def grid(heights=None, blocked=None):
    n = int(N / C)
    h = np.zeros((n, n)) if heights is None else heights
    b = np.zeros((n, n), bool) if blocked is None else blocked
    return TerrainGrid(0.0, 0.0, C, n, n, h, b, "interface")


def trk(tid="E", x=EX, z=EZ, az=0.0, sigma=0.5, q=Q.OK, pitch=None, frame=None, state="OBSERVED"):
    return EnemyTrack(tid, 10.0, state, 10.0, 1.0, x, z, (1.0, 0.0, 1.0), 0.0, 0.0, az, sigma, 0.0, "tank", 0.9, q,
                      (), pitch, frame)


def frm(tracks, g=None, own=(EX, EZ + 60.0), tur=True):
    g = g or grid()
    qual = InputQuality(own=Q.OK, own_pose=Q.OK, mode="simulation",
                        own_fields={"position": Q.OK, "turret_az": Q.OK, "gun_pitch": Q.OK},
                        tracks={t.track_id: t.quality for t in tracks}, terrain=Q.OK, turret=Q.OK)
    o = OwnState(10.0, None if own is None else own[0], 0.0, None if own is None else own[1],
                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, None)
    return InputFrame(1, 10.0, o, list(tracks), g, TurretSpec(40.0, 5.0, -5.0, 10.0, "local") if tur else None, [], qual)


def lv(tg, x, z):
    return tg.level_at(x, z)["level"]


P76 = os.path.join(ROOT, "config", "threat", "risk_engine_v0.7.6.json")
P77 = os.path.join(ROOT, "config", "threat", "risk_engine_v0.7.7.json")
V76 = config.load(P76)
V77 = config.load(P77)
FLAT_RAW = np.zeros((301, 301), np.int32)
THIN = (140.0, 160.0, 80.55, 81.25)          # 20 × 0.7 m, z 방향 칸 중심(80.5, 81.5) 사이 → 기존 규칙 0칸
GRAZE = (150.3, 170.0, 70.0, 80.0)           # 적 (150, 40)에서 북쪽 선 x = 150과 0.3 m
SX, SZ = 150.0, 40.0


def local(boxes, fill=None, heights=None):
    g = grid_from_local(FLAT_RAW, 300.0, 600.0, 1.0, boxes, thin_fill=fill)
    if heights is not None:
        from dataclasses import replace
        g = replace(g, heights=heights)
    return g


def only(cfg, **kw):
    c = copy.deepcopy(cfg)
    for k, v in kw.items():
        sec, key = k.split("__")
        if v is None:
            c[sec].pop(key, None)
        else:
            c[sec][key] = v
    return c


V76_FILL = only(V76, terrain_local__thin_box_fill="axis_min_one_cell")             # 조건 B
V76_BND = only(V76_FILL, zones__obstacle_boundary=V77["zones"]["obstacle_boundary"])  # 조건 C


def run(cfg, g, tracks=None, off=0.0, tur=True, own=(SX, SZ + 60.0)):
    return compute_threat(frm(tracks or [trk(x=SX, z=SZ, az=0.0)], g=g, own=own, tur=tur), cfg, obstacle_offset_x_m=off)


class ConfigFiles(unittest.TestCase):
    def test_v077_values(self):
        self.assertEqual(V77["param_version"], "0.7.7")
        self.assertEqual(V77["zones"]["l2_horizon_s"], 1.5)
        self.assertEqual(V77["zones"]["escape"]["safe_hold_s"], 2.0)             # 안전 유지 시간은 그대로
        self.assertEqual(V77["terrain_local"]["thin_box_fill"], "axis_min_one_cell")
        self.assertEqual(V77["zones"]["obstacle_boundary"]["method"], "box_segment_translation")
        self.assertIsNone(V77["zones"]["obstacle_offset_by_map"]["maps"]["shortdist2"]["offset_x_m"])   # 보정 미정 유지
        self.assertEqual(V77["zones"]["obstacle_offset_x_m"], V76["zones"]["obstacle_offset_x_m"])

    def test_only_intended_keys_differ(self):
        a, b = copy.deepcopy(V76), copy.deepcopy(V77)
        for c in (a, b):
            c.pop("param_version")
            c["terrain_local"] = {k: v for k, v in c["terrain_local"].items() if "thin_box_fill" not in k}
            c["zones"].pop("obstacle_boundary", None)
            c["zones"].pop("l2_horizon_s")
            for m in ("_status", "_basis", "_purpose"):
                c["zones"][m] = {k: v for k, v in c["zones"][m].items() if k not in ("l2_horizon_s", "obstacle_boundary")}
        self.assertEqual(a, b)

    def test_validation(self):
        bad = only(V77, terrain_local__thin_box_fill="dilate_all")
        with self.assertRaises(config.ConfigError):
            config.validate(bad)
        for ob in ({"method": "box_segment_translation", "margin_m": 0}, {"method": "x", "margin_m": 0.71},
                   {"method": "box_segment_translation", "margin_m": None}, "on"):
            with self.assertRaises(config.ConfigError):
                config.validate(only(V77, zones__obstacle_boundary=ob))
        config.validate(only(V77, terrain_local__thin_box_fill=None, zones__obstacle_boundary=None))   # 키 없음 = 옛 동작


class DefaultVersion(unittest.TestCase):
    """기본 버전 검사: 새 기본값(v0.7.7)과 기존 버전 재현(v0.7.6 파일)을 나눠 본다."""

    def test_default_is_v077(self):
        self.assertEqual(os.path.basename(config.DEFAULT_PATH), "risk_engine_v0.7.7.json")
        d = config.load()
        self.assertEqual(d["param_version"], "0.7.7")
        self.assertEqual(d["zones"]["l2_horizon_s"], 1.5)

    def test_v076_reproduces_without_new_keys(self):
        self.assertNotIn("obstacle_boundary", V76["zones"])
        self.assertNotIn("thin_box_fill", V76["terrain_local"])
        self.assertEqual(V76["zones"]["l2_horizon_s"], 2.0)
        a = run(V76, local([THIN, GRAZE]))
        self.assertEqual(a.flags["sectors"]["E"]["l2_half_deg"], 80.0)
        self.assertEqual(a.counts()["J_HOLD"], 0)


class ThinFill(unittest.TestCase):
    def test_legacy_zero_cells_and_fill_keeps_length(self):
        old = np.asarray(local([THIN]).blocked)
        self.assertEqual(int(old.sum()), 0)                              # v0.7.6 결함 재현
        g = local([THIN], "axis_min_one_cell")
        b = np.asarray(g.blocked)
        self.assertEqual(int(b.sum()), 20)
        rows, cols = np.nonzero(b)
        self.assertEqual(set(rows.tolist()), {80})                       # 구간 중점 80.9 → 칸 80
        self.assertEqual(cols.tolist(), list(range(140, 160)))           # 길이 방향 연속 20칸 (한 점만 살리지 않음)
        self.assertEqual(g.fill_info["boxes_supplemented"], 1)
        self.assertEqual(g.fill_info["axis_supplemented"], {"x": 0, "z": 1})
        self.assertEqual(g.fill_info["net_cells_added"], 20)
        self.assertIsNone(local([THIN]).fill_info)

    def test_normal_boxes_unchanged(self):
        boxes = [(10.2, 13.7, 20.1, 26.9), (50.0, 51.0, 60.0, 61.0), (100.4, 120.6, 30.3, 31.4)]
        a, b = local(boxes), local(boxes, "axis_min_one_cell")
        self.assertTrue((np.asarray(a.blocked) == np.asarray(b.blocked)).all())
        self.assertEqual(b.fill_info["boxes_supplemented"], 0)
        self.assertTrue((np.asarray(a.heights) == np.asarray(b.heights)).all())
        self.assertEqual(a.boxes, b.boxes)                               # 원본 상자 (맵 식별 입력) 그대로

    def test_tie_contact_edges_outside(self):
        tie = local([(40.0, 50.0, 80.6, 81.4)], "axis_min_one_cell")     # 중점 81.0 = 칸 경계 → floor → 칸 81
        self.assertEqual(set(np.nonzero(np.asarray(tie.blocked))[0].tolist()), {81})
        zero = local([(40.0, 50.0, 80.7, 80.7)], "axis_min_one_cell")    # 두께 0
        self.assertEqual(int(np.asarray(zero.blocked).sum()), 0)
        self.assertEqual(zero.fill_info["skipped"], {"zero_extent": 1})
        edge = local([(-0.3, 0.2, 10.0, 20.0)], "axis_min_one_cell")     # 맵 경계에서 잘림 → 맵 안 [0, 0.2]
        self.assertEqual(set(np.nonzero(np.asarray(edge.blocked))[1].tolist()), {0})
        out = local([(-5.0, -1.0, 10.0, 20.0), (310.0, 311.0, 5.0, 5.6)], "axis_min_one_cell")
        self.assertEqual(int(np.asarray(out.blocked).sum()), 0)
        self.assertEqual(out.fill_info["skipped"], {"outside": 2})
        touch = local([(40.0, 50.0, 300.0, 301.0)], "axis_min_one_cell")  # 맵 끝 경계에만 닿음
        self.assertEqual(int(np.asarray(touch.blocked).sum()), 0)

    def test_overlap_empty_and_once(self):
        two = local([THIN, (145.0, 146.0, 80.0, 83.0)], "axis_min_one_cell")
        self.assertEqual(two.fill_info["standalone_cells_added"], 20)
        self.assertEqual(int(np.asarray(two.blocked).sum()), 20 + 3 - 1)  # 겹친 1칸은 한 번
        self.assertEqual(two.fill_info["net_cells_added"], 19)
        e = local([], "axis_min_one_cell")
        self.assertEqual(int(np.asarray(e.blocked).sum()), 0)
        self.assertEqual(e.fill_info["boxes_supplemented"], 0)
        with self.assertRaises(ValueError):
            local([THIN], "dilate")

    def test_receiver_passes_config_rule(self):
        for cfg, rule in ((V77, "axis_min_one_cell"), (V76, None)):
            rx = InputReceiver(cfg)
            rx._hm = FLAT_RAW                 # 저장소에는 높이맵 파일이 없어 평지를 넣는다
            rx.process(Msg("obstacles", {"obstacles": [{"x_min": THIN[0], "x_max": THIN[1], "z_min": THIN[2], "z_max": THIN[3]}]}, 1.0))
            fi = rx.terrain.fill_info
            self.assertEqual(None if fi is None else fi["rule"], rule)
            self.assertEqual(int(np.asarray(rx.terrain.blocked).sum()), 20 if rule else 0)


class SignedClearance(unittest.TestCase):
    def test_cases(self):
        s = lambda tx, tz, b: float(B.signed_clearance(SX, SZ, np.array([tx]), np.array([tz]), b)[0])
        self.assertAlmostEqual(s(150.0, 120.0, THIN), -10.0, places=6)          # 가운데 관통: 벽 끝까지 평행이동 10 m
        self.assertAlmostEqual(s(150.0, 80.35, THIN), 0.2, places=6)            # 끝점이 벽 0.2 m 앞
        self.assertAlmostEqual(s(150.0, 120.0, GRAZE), 0.3, places=6)           # 바깥 통과
        self.assertAlmostEqual(s(150.3, 120.0, GRAZE), 0.15, delta=0.01)         # 기울어진 선: 모서리 (150.3, 80)에서 약 0.15 m
        self.assertLess(s(152.0, 120.0, GRAZE), 0.0)
        self.assertLess(float(B.signed_clearance(155.0, 75.0, np.array([200.0]), np.array([75.0]), GRAZE)[0]), 0)  # 시작점이 상자 안

    def test_exact_contact_is_zero(self):
        v = float(B.signed_clearance(150.3, 40.0, np.array([150.3]), np.array([120.0]), GRAZE)[0])   # 면을 따라 스침
        self.assertEqual(v, 0.0)
        sb, sc, amb = B.classify(np.array([v]), 0.71)
        self.assertTrue(amb[0] and not sb[0] and not sc[0])

    def test_against_sampling(self):
        rng = np.random.default_rng(7)
        box = (40.0, 52.0, 30.0, 30.7)
        for _ in range(300):
            sx, sz = rng.uniform(0, 100, 2)
            tx, tz = rng.uniform(0, 100, 2)
            s = float(B.signed_clearance(sx, sz, np.array([tx]), np.array([tz]), box)[0])
            u = np.linspace(0, 1, 4001)
            px, pz = sx + (tx - sx) * u, sz + (tz - sz) * u
            dx = np.maximum.reduce([box[0] - px, np.zeros_like(px), px - box[1]])
            dz = np.maximum.reduce([box[2] - pz, np.zeros_like(pz), pz - box[3]])
            dmin = float(np.hypot(dx, dz).min())
            if s > 0:
                self.assertAlmostEqual(s, dmin, delta=0.02)
            else:                                    # 겹침: |s|보다 조금 덜 옮기면 여전히 겹친다 (분리축 3개 방향 모두)
                self.assertLessEqual(dmin, 1e-9)
                k = max(0.0, -s - 0.02)
                for vx, vz in ((k, 0), (-k, 0), (0, k), (0, -k)):
                    sh = (box[0] + vx, box[1] + vx, box[2] + vz, box[3] + vz)
                    self.assertLessEqual(float(B.signed_clearance(sx, sz, np.array([tx]), np.array([tz]), sh)[0]), 1e-9)

    def test_filter_does_not_change_classes(self):
        rng = np.random.default_rng(3)
        boxes = [tuple(sorted(rng.uniform(0, 300, 2))) + tuple(sorted(rng.uniform(0, 300, 2))) for _ in range(5)]
        boxes += [THIN, GRAZE, (10.0, 10.5, 10.0, 30.0)]
        boxes = [(b[0], b[0] + min(b[1] - b[0], 20), b[2], b[2] + min(b[3] - b[2], 3)) for b in boxes]
        tx, tz = rng.uniform(0, 300, 5000), rng.uniform(0, 300, 5000)
        for sx, sz in ((150.0, 40.0), (10.2, 20.0), (290.0, 290.0)):
            full = np.full(tx.shape, np.inf)
            for b in boxes:
                full = np.minimum(full, B.signed_clearance(sx, sz, tx, tz, b))
            fast = B.min_signed_clearance(sx, sz, tx, tz, boxes, 1e9, 0.71)
            for a, b in zip(B.classify(full, 0.71), B.classify(fast, 0.71)):
                self.assertTrue((a == b).all())
            self.assertTrue(((full < 0) == (fast < 0)).all() and ((full == 0) == (fast == 0)).all())


class Boundary(unittest.TestCase):
    def test_thin_wall_conditions(self):
        a = run(V76, local([THIN]))                                     # A: 벽이 사라져 뒤가 보임
        b = run(V76_FILL, local([THIN], "axis_min_one_cell"))           # B: 격자만 고침
        c = run(V76_BND, local([THIN], "axis_min_one_cell"))            # C: 격자 + 경계
        self.assertNotEqual(lv(a, 150.0, 120.0), "NONE")
        self.assertEqual(lv(b, 151.0, 121.0), "NONE")
        self.assertEqual(lv(c, 151.0, 121.0), "NONE")                   # 벽 가운데 뒤: 확실한 차폐, 보류하지 않음
        self.assertEqual(c.flags["obstacle_boundary"]["per_enemy"]["E"]["box_sure_blocked"] > 0, True)

    def test_graze_is_held_both_bounds(self):
        g = local([GRAZE], "axis_min_one_cell")
        c = run(V76_BND, g)
        r = c.level_at(151.0, 121.0)
        self.assertEqual(r["level"], "J_HOLD")
        self.assertEqual((r["lower"], r["upper"]), ("NONE", "L1"))      # 보임이면 L1, 안 보임이면 NONE
        self.assertGreater(c.flags["obstacle_boundary"]["held_cells"], 0)
        self.assertEqual(c.flags["obstacle_boundary"]["held_cells"], c.flags["obstacle_boundary"]["held_boundary_only_cells"])
        self.assertTrue(any("장애물 경계" in x for x in c.reasons))
        self.assertIn(lv(run(V76, g), 151.0, 121.0), ("NONE", "L1"))      # v0.7.6은 격자대로 확정

    def test_terrain_block_and_range_not_held(self):
        h = np.zeros((300, 300)); h[60:62, :] = 30.0                      # z 60~62 높은 둑 → 그 뒤는 지형 차폐
        c = run(V76_BND, local([GRAZE], "axis_min_one_cell", heights=h))
        self.assertEqual(lv(c, 151.0, 121.0), "NONE")
        c2 = run(V76_BND, local([GRAZE], "axis_min_one_cell"))
        self.assertEqual(lv(c2, 151.0, 239.0), "NONE")                    # 사거리(190 m) 밖: 경계여도 보류 안 함
        self.assertEqual(lv(c2, 151.0, 121.0), "J_HOLD")

    def test_other_enemy_settles(self):
        g = local([GRAZE], "axis_min_one_cell")
        c = run(V76_BND, g, [trk(x=SX, z=SZ, az=0.0), trk(tid="F", x=151.0, z=100.0, az=0.0)])
        self.assertEqual(lv(c, 151.0, 121.0), "L1")                       # 다른 적이 확실히 L1 → 보류 안 함

    def test_physics_null_hold_priority(self):
        g = local([GRAZE], "axis_min_one_cell")
        c = run(V76_BND, g, tur=False)
        self.assertEqual(lv(c, 151.0, 121.0), "J_HOLD")                   # 경계 보류(J_HOLD)가 설정 미정보다 우선
        self.assertGreater(c.flags["undecided_both"], 0)
        n = run(V76_FILL, g, tur=False)
        self.assertNotEqual(n.counts()["J_NOT_CONFIGURED"], 0)
        self.assertEqual(n.counts()["L1"] + n.counts()["L2"], 0)           # R-01 유지

    def test_occupied_is_separate_from_level(self):
        g = local([(150.6, 170.0, 120.6, 150.0)], "axis_min_one_cell")
        c = run(V76_BND, g)
        occ = c.occupied
        self.assertTrue(occ.any())
        self.assertTrue((occ & (c.level != CODE["NONE"])).any())          # 장애물 칸이라고 NONE을 강제하지 않음
        self.assertTrue((~occ & (c.level == CODE["NONE"])).any())

    def test_offset_coordinates_match_grid(self):
        g = local([GRAZE], "axis_min_one_cell")
        c = run(V76_BND, g, off=2.5)
        ob = c.flags["obstacle_boundary"]
        self.assertEqual(ob["offset_cells"], 3)
        self.assertEqual(ob["offset_applied_m"], 3.0)                    # 격자에 실제 적용한 이동량과 같게 상자를 옮김
        c0 = run(V76_BND, g, off=0.0)
        self.assertEqual(lv(c0, 151.0, 121.0), "J_HOLD")
        self.assertNotEqual(lv(c, 151.0, 121.0), "J_HOLD")               # 3 m 옮기면 선에서 3.3 m → 확실 통과

    def test_interface_grid_not_applicable(self):
        base = only(V77, zones__obstacle_boundary=None, terrain_local__thin_box_fill=None)
        a = compute_threat(frm([trk(az=0.0)]), V77)
        b = compute_threat(frm([trk(az=0.0)]), base)
        self.assertFalse(a.flags["obstacle_boundary"]["applied"])
        self.assertTrue(any("원본 상자 없음" in r for r in a.reasons))
        self.assertTrue((a.level == b.level).all())

    def test_legacy_without_keys_identical(self):
        g = local([THIN, GRAZE])
        a = run(V76, g)
        self.assertNotIn("obstacle_boundary", a.flags)
        self.assertNotIn("obstacle_grid", a.flags)
        self.assertEqual(a.counts()["J_HOLD"], 0)

    def test_compat_outputs(self):
        c = run(V76_BND, local([GRAZE], "axis_min_one_cell"))
        d = c.to_dict(with_cells=True)
        for k in ("episode", "t", "param_version", "mode", "cell_m", "origin", "nx", "nz", "enemy_ids", "reasons",
                  "input_quality", "flags", "counts", "level", "lower", "upper", "cause", "occupied"):
            self.assertIn(k, d)
        self.assertEqual(set(c.level_at(151.0, 121.0)), {"level", "lower", "upper", "cause", "occupied"})
        L = c.layers["E"]
        self.assertIn("visible_boundary_uncertain", L)
        self.assertTrue((L["visible_boundary_uncertain"] <= (L["range_circle"] | ~L["range_circle"])).all())

    def test_mismatch_reason(self):
        c = run(V77, local([THIN]))                                      # 설정은 보완인데 격자는 옛 규칙
        self.assertTrue(any("설정 규칙" in r for r in c.reasons))
        self.assertEqual(c.flags["obstacle_grid"]["grid_rule"], None)

    def test_module_separation(self):
        with open(os.path.join(ROOT, "tank_autonomy", "decide", "threat", "zones", "boundary.py"), encoding="utf-8") as f:
            src = f.read()
        for node in ast.walk(ast.parse(src)):
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                names = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module or ""]
                for n in names:
                    self.assertTrue(n in ("__future__", "numpy"), n)


class L2Horizon(unittest.TestCase):
    D = only(V76, zones__l2_horizon_s=1.5)                              # 조건 D (시간만)

    def test_half_angle_from_config(self):
        a = compute_threat(frm([trk(az=0.0)]), self.D)
        sec = a.flags["sectors"]["E"]
        self.assertEqual(sec["l2_half_deg"], 40.0 * 1.0 * 1.5)           # 선회율 × 가중치 × 시간
        self.assertEqual(sec["l2_horizon_s_fixed"], 1.5)
        b = compute_threat(frm([trk(az=0.0)]), V76)
        self.assertEqual(b.flags["sectors"]["E"]["l2_half_deg"], 80.0)

    def test_exact_boundary_inclusive(self):
        b = compute_threat(frm([trk(az=0.0)]), self.D)
        X, Z = b.centers()
        dth = angdiff(np.degrees(np.arctan2(X - EX, Z - EZ)) % 360.0, 0.0)
        L = b.layers["E"]
        cand = L["visible"] & L["hittable"] & L["range_circle"] & ~L["l1_sector"]
        ii, jj = np.nonzero(cand & (dth > 30) & (dth < 70))
        for i, j in zip(ii, jj):
            h = float(dth[i, j]) / 40.0
            if h * 40.0 * 1.0 == float(dth[i, j]):
                break
        else:
            self.skipTest("정확한 경계 칸 없음")
        c = only(V76, zones__l2_horizon_s=h)
        x, z = float(X[i, j]), float(Z[i, j])
        self.assertEqual(lv(compute_threat(frm([trk(az=0.0)]), c), x, z), "L2")           # 정확히 경계 = 포함
        c2 = only(V76, zones__l2_horizon_s=float(np.nextafter(h, 0)))
        self.assertEqual(lv(compute_threat(frm([trk(az=0.0)]), c2), x, z), "L3")          # 직전 시간 → 밖

    def test_just_inside_outside_and_l1_priority(self):
        b = compute_threat(frm([trk(az=0.0)]), self.D)
        a = compute_threat(frm([trk(az=0.0)]), V76)
        X, Z = b.centers()
        dth = angdiff(np.degrees(np.arctan2(X - EX, Z - EZ)) % 360.0, 0.0)
        L = b.layers["E"]
        cand = L["visible"] & L["hittable"] & L["range_circle"]
        inside = cand & (dth > 58) & (dth <= 60)
        outside = cand & (dth > 60) & (dth <= 62)
        self.assertTrue(inside.any() and outside.any())
        self.assertTrue((b.level[inside] == CODE["L2"]).all())
        self.assertTrue((b.level[outside] == CODE["L3"]).all())
        self.assertTrue((a.level[outside] == CODE["L2"]).all())          # v0.7.6에서는 L2
        l1 = cand & L["l1_sector"]
        self.assertTrue(l1.any() and (b.level[l1] == CODE["L1"]).all())

    def test_only_l2_changes(self):
        a = compute_threat(frm([trk(az=0.0)]), V76)
        b = compute_threat(frm([trk(az=0.0)]), self.D)
        for k in ("visible", "hittable", "range_circle", "l1_sector", "turn_time_s"):
            self.assertTrue((np.asarray(a.layers["E"][k]) == np.asarray(b.layers["E"][k])).all(), k)
        self.assertEqual(a.flags["turn_time_to_own_s"], b.flags["turn_time_to_own_s"])
        self.assertEqual(a.flags["range_circle"], b.flags["range_circle"])
        self.assertFalse((np.asarray(a.layers["E"]["l2_sector"]) == np.asarray(b.layers["E"]["l2_sector"])).all())
        ch = a.level != b.level
        self.assertTrue(((a.level[ch] == CODE["L2"]) & (b.level[ch] == CODE["L3"])).all())   # L2 → L3만

    def test_bidirectional_and_missing_muzzle(self):
        own = (EX, EZ + 160.0)                                           # 포구 축 위 160 m → 모래시계
        b = compute_threat(frm([trk(az=0.0)], own=own), self.D)
        self.assertIsNotNone(b.flags["sectors"]["E"]["back_center_deg"])
        self.assertEqual(b.flags["sectors"]["E"]["l2_half_deg"], 60.0)
        from dataclasses import replace
        t = replace(trk(az=0.0), muzzle_az_deg=None)
        c = compute_threat(frm([t]), self.D)
        self.assertEqual(c.counts()["L2"] + c.counts()["L1"], 0)
        self.assertGreater(c.counts()["J_HOLD"], 0)

    def test_escape_warning_kept(self):
        fr = frm([trk(az=0.0)])
        w77 = compute_escape(fr, compute_threat(fr, V77), V77).warnings
        w76 = compute_escape(fr, compute_threat(fr, V76), V76).warnings
        self.assertTrue(any("L2 horizon 1.5 s < safe_hold_s 2.0 s" in w for w in w77))
        self.assertFalse(any("L2 horizon" in w for w in w76))


class TiltFailureStillHold(unittest.TestCase):
    def test_failure_is_hold_v077(self):
        n = 130
        h = np.zeros((n, n)); h[9:12, 64:67] = np.nan; h[10, 65] = 0.0
        b = compute_threat(frm([trk(az=0.0)], g=grid(heights=h)), V77)
        self.assertEqual(b.flags["tilt_slope"]["E"]["failure"], "non_finite")
        self.assertEqual(b.counts()["L1"] + b.counts()["L2"], 0)
        self.assertGreater(b.counts()["J_HOLD"], 0)

    def test_hold_track_v077(self):
        b = compute_threat(frm([trk(az=0.0, q=Q.LOST)]), V77)
        self.assertEqual(b.counts()["J_HOLD"], b.nx * b.nz)


if __name__ == "__main__":
    unittest.main()
