"""위협 구역 판단 모델 시험 (저장소 단독 실행용). v0.7.6까지의 규칙을 확인한다.

- 지형 높이맵·맵 파일 없이 돈다: 지형은 시험 안에서 만든 평지 격자(가상 값)를 쓴다.
- 등급 개수 같은 결과 수치를 고정하지 않고, 규칙상 반드시 성립해야 하는 성질만 확인한다.
  실행: 저장소 루트에서 `uv run python -m unittest discover -s tests -t .` (또는 python -m unittest)
"""
import ast
import dataclasses
import glob
import hashlib
import math
import os
import sys
import unittest

import numpy as np

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, ROOT)

from tank_autonomy.decide.threat import config  # noqa: E402
from tank_autonomy.decide.threat.inputs import InputReceiver, Msg  # noqa: E402
from tank_autonomy.decide.threat.inputs.model import (EnemyTrack, InputFrame, InputQuality,  # noqa: E402
                                                       OwnState, TerrainGrid, TurretSpec)
from tank_autonomy.decide.threat.quality import Q  # noqa: E402
from tank_autonomy.decide.threat.zones import CODE, compute_threat  # noqa: E402

PKG = os.path.join(ROOT, "tank_autonomy", "decide", "threat")
CFG = config.load()
N = 300                                   # 300 × 300 m 평지, 1 m 칸 (가상 지형)
ENEMY = (150.0, 100.0)                    # 적 위치 (가상)


def own(x, z):
    return OwnState(10.0, x, 5.0, z, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, None)


def track(az=0.0, q=Q.OK, x=ENEMY[0], z=ENEMY[1], muzzle=True):
    return EnemyTrack(track_id="T1", t_gen=10.0, state="PREDICTED" if q == Q.PREDICTED else "OBSERVED",
                      t_last_obs=10.0, t_first_det=1.0, x=x, z=z, pos_cov=(1.0, 0.0, 1.0), speed=0.0,
                      heading_deg=0.0, muzzle_az_deg=az if muzzle else None,
                      muzzle_sigma_deg=3.0 if muzzle else None, body_az_deg=0.0, cls="tank",
                      confidence=0.9, quality=q)


def frame(tracks, own_xz=(150.0, 140.0), terrain_q=Q.OK):
    h = np.full((N, N), 5.0)
    g = TerrainGrid(0.0, 0.0, 1.0, N, N, h, np.zeros((N, N), bool), "local")
    qual = InputQuality(own=Q.OK, own_pose=Q.OK, mode="simulation",
                        own_fields={"position": Q.OK, "turret_az": Q.OK, "gun_pitch": Q.OK},
                        tracks={t.track_id: t.quality for t in tracks}, terrain=terrain_q, turret=Q.OK)
    return InputFrame(1, 10.0, own(*own_xz), list(tracks), g, TurretSpec(40.0, 5.0, -5.0, 10.0, "local"), [], qual)


def lv(g, x, z):
    return g.level_at(x, z)["level"]


class TestConfig(unittest.TestCase):
    def test_v076_file_kept(self):
        path = os.path.join(os.path.dirname(config.DEFAULT_PATH), "risk_engine_v0.7.6.json")
        cfg = config.load(path)
        self.assertEqual(cfg["param_version"], "0.7.6")
        self.assertEqual(cfg["zones"]["tilt_slope_method"], "plane_fit")
        self.assertTrue(cfg["zones"]["physics_unknown_keeps_lower_bound"])
        # 원본(CRLF) sha256 71b5ee24…와 같은 내용. 저장소는 줄바꿈을 LF로 바꾸므로 줄바꿈을 LF로 맞춘 뒤의 해시로 비교한다.
        with open(path, "rb") as fh:
            body = fh.read().replace(b"\r\n", b"\n")
        self.assertTrue(hashlib.sha256(body).hexdigest().startswith("0f6367d298adce491262"))


class TestLevels(unittest.TestCase):
    def test_no_tracks_all_none(self):
        g = compute_threat(frame([]), CFG)
        self.assertEqual(int((np.asarray(g.level) == CODE["NONE"]).sum()), g.nx * g.nz)

    def test_observed_muzzle_at_own_is_l1(self):
        g = compute_threat(frame([track(az=0.0)]), CFG)            # 포구 0° = +z, 아군은 +z로 40 m
        self.assertEqual(lv(g, 150.0, 140.0), "L1")
        self.assertEqual(g.level_at(150.0, 140.0)["cause"], "T1")
        self.assertNotEqual(lv(g, 150.0, 60.0), "L1")              # 포구 반대쪽 40 m (150 m 미만 → 한 방향)
        self.assertEqual(g.level_at(-10.0, 50.0)["level"], None)   # 격자 밖

    def test_l2_wider_than_l1(self):
        g = compute_threat(frame([track(az=0.0)]), CFG)
        x = ENEMY[0] + 40 * math.sin(math.radians(45)); z = ENEMY[1] + 40 * math.cos(math.radians(45))
        self.assertEqual(lv(g, x, z), "L2")                        # 45°: L1 반각(6°) 밖, L2 반각(80°) 안

    def test_predicted_without_muzzle_holds(self):
        g = compute_threat(frame([track(q=Q.PREDICTED, muzzle=False)]), CFG)
        lev = np.asarray(g.level)
        self.assertEqual(int((lev == CODE["L1"]).sum()), 0)        # 포구를 모르면 L1을 확정하지 않는다
        self.assertGreater(int((lev == CODE["J_HOLD"]).sum()), 0)

    def test_lost_track_holds_everywhere(self):
        g = compute_threat(frame([track(q=Q.LOST)]), CFG)
        self.assertEqual(int((np.asarray(g.level) == CODE["J_HOLD"]).sum()), g.nx * g.nz)
        c = g.level_at(10.0, 10.0)
        self.assertEqual((c["lower"], c["upper"]), ("NONE", "L1"))

    def test_terrain_not_ok_holds(self):
        g = compute_threat(frame([track()], terrain_q=Q.MISSING), CFG)
        self.assertEqual(int((np.asarray(g.level) == CODE["J_HOLD"]).sum()), g.nx * g.nz)


class TestFarHourglass(unittest.TestCase):
    """150 m 이상 + 아군이 포신 축 연장선(포탑 원 접선 안)에 있을 때만 앞뒤 양방향."""

    def test_front_far_is_bidirectional(self):
        g = compute_threat(frame([track(az=0.0, z=50.0)], own_xz=(150.0, 230.0)), CFG)   # 180 m, 정면
        self.assertIn("T1", g.flags.get("muzzle_bidirectional") or {})

    def test_side_far_is_one_direction(self):
        g = compute_threat(frame([track(az=90.0, z=50.0)], own_xz=(150.0, 230.0)), CFG)  # 180 m, 측면
        self.assertNotIn("T1", g.flags.get("muzzle_bidirectional") or {})

    def test_near_is_one_direction(self):
        g = compute_threat(frame([track(az=0.0, z=100.0)], own_xz=(150.0, 200.0)), CFG)  # 100 m
        self.assertNotIn("T1", g.flags.get("muzzle_bidirectional") or {})


class TestReceiver(unittest.TestCase):
    def test_before_obstacles_terrain_not_ok(self):
        rx = InputReceiver(CFG)                                     # 로컬 높이맵 없이
        rx.process(Msg("init", {"blStartX": 150.0, "blStartY": 10.0, "blStartZ": 115.0}, 0.0))
        fr = rx.frame(now_recv=0.1)
        self.assertNotEqual(fr.quality.terrain, Q.OK)
        g = compute_threat(fr, CFG)
        self.assertEqual(int((np.asarray(g.level) == CODE["J_HOLD"]).sum()), g.nx * g.nz)


class TestObserverPrinciple(unittest.TestCase):
    """팀 규칙 5장: 운용 코드는 적의 실제 값(GT)을 쓰지 않는다."""

    def test_no_eval_imports(self):
        banned = ("evaluation", "replay", "mock_provider", "scenario")
        for p in glob.glob(os.path.join(PKG, "**", "*.py"), recursive=True):
            with open(p, encoding="utf-8") as fh:
                tree = ast.parse(fh.read())
            for node in ast.walk(tree):
                mods = []
                if isinstance(node, ast.Import):
                    mods = [a.name for a in node.names]
                elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                    mods = [node.module]
                for m in mods:
                    self.assertNotIn(m.split(".")[0], banned, p)

    def test_track_fields_have_no_truth(self):
        for f in dataclasses.fields(EnemyTrack):
            for w in ("gt", "truth", "enemy", "distance"):
                self.assertNotIn(w, f.name.lower())


if __name__ == "__main__":
    unittest.main()
