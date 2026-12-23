"""실시간 연동 기능 시험: 시야에 있을 때만 관측 전달, 가려지면 실제 E18, 재시작·Versus·중계. 시뮬레이터 없이 돈다."""
import csv
import json
import math
import os
import sys
import time
import unittest

import numpy as np

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.join(ROOT, "scripts"))

from risk_live import relay  # noqa: E402
from risk_live.drive import HullEstimator, OwnPatrol, Pilot, wrap  # noqa: E402
from risk_live.e18_source import E18Source  # noqa: E402
from risk_live.session import LiveSession  # noqa: E402
from risk_map import config, export  # noqa: E402
from risk_map.engine import RiskMapEngine  # noqa: E402
from play_fake_versus import Tank  # noqa: E402
from play_recorded_sim import REC, call, info  # noqa: E402

_ENG = None


def session(**k):
    global _ENG
    if _ENG is None:
        _ENG = RiskMapEngine(config.load())
    _ENG.reset()
    return LiveSession(config.load(), engine=_ENG, **dict({"warmup": 0}, **k))


def rows(n=12):
    with open(REC, encoding="utf-8") as f:
        return [r for _, r in zip(range(n), csv.DictReader(f))]


def body(r, t=None, look=0.0, **over):
    """look = 적 방향에서 벗어난 포탑 각도."""
    az = math.degrees(math.atan2(float(r["enemy_x"]) - float(r["player_x"]), float(r["enemy_z"]) - float(r["player_z"])))
    b = info(r, (az + look) % 360.0)
    if t is not None:
        b["time"] = t
    b.update(over)
    return b


class TestSession(unittest.TestCase):
    def test_seen_then_hidden_uses_real_e18(self):
        s, r = session(), rows(1)[0]
        s.on_info(body(r, 1.0, look=180.0))
        a = s.compute_once()
        self.assertEqual((a["status"], a["visible"], a["obs"], a["e18_status"]), ("NO_KNOWN_THREAT", False, None, "NO_TRACK"))
        for t in (2.0, 2.5):
            s.on_info(body(r, t))
        b = s.compute_once()
        self.assertEqual((b["status"], b["visible"], b["muzzle_mode"], b["e18_status"]), ("OK", True, "observed", "OK"))
        self.assertNotEqual((b["obs"]["x"], b["obs"]["z"]), (float(r["enemy_x"]), float(r["enemy_z"])))    # 잡음 섞인 값
        far = body(r, 6.0, look=180.0, enemyPos={"x": 12.0, "y": 9.0, "z": 12.0})
        s.on_info(far)
        c = s.compute_once()
        self.assertEqual((c["status"], c["obs"], c["muzzle_mode"], c["t_last_obs"]), ("OK", None, "toward_own", 2.5))
        self.assertEqual((c["e18_mode"], len(c["e18_points"])), ("particle_cells", 10))
        self.assertGreater(max(np.frombuffer(__import__("base64").b64decode(c["risk"]), np.uint8)), 0)
        s.on_info(body(r, 40.0, look=180.0))
        self.assertEqual(s.compute_once()["status"], "LOST_PRIOR")
        s.on_info(body(r, 41.0))
        self.assertEqual(s.compute_once()["status"], "OK")

    def test_hidden_truth_never_changes_map(self):
        """안 보이는 동안 적 정답이 어디에 있든 지도·메시지는 같아야 한다 (정답 누출 검사)."""
        out = []
        for pos in ({"x": 10.0, "y": 9.0, "z": 10.0}, {"x": 60.0, "y": 9.0, "z": 130.0}):
            s, r = session(), rows(1)[0]
            s.on_info(body(r, 1.0)); s.compute_once()
            b = body(r, 4.0, look=180.0)
            b.update(enemyPos=pos, enemyTurretX=pos["x"], enemyBodyX=pos["z"])
            b["playerTurretX"] = 90.0                       # 적은 서쪽, 카메라는 동쪽
            s.on_info(b); s.compute_once()
            m = json.loads(s.latest_msg); m["seq"] = 0
            out.append(m)
        self.assertEqual(out[0], out[1])

    def test_occluded_by_terrain_even_if_camera_points_at_enemy(self):
        s = session(hfov_deg=360.0)
        seen = set()
        with open(REC, encoding="utf-8") as f:
            for r in csv.DictReader(f):
                s.on_info(body(r))
                seen.add((s.frame["vis"], s.frame["why"]))
        self.assertIn(("VISIBLE", "가시선 트임"), seen)
        self.assertIn(("OCCLUDED", "지형 또는 장애물에 가림"), seen)

    def test_restart_and_out_of_order(self):
        s, r = session(), rows(1)[0]
        s.on_info(body(r, 50.0)); s.compute_once()
        self.assertFalse(s.on_info(body(r, 49.5)))
        ep = s.e18.episode_id
        self.assertTrue(s.on_info(body(r, 0.5, look=180.0)))
        self.assertNotEqual(s.e18.episode_id, ep)
        self.assertIsNone(s.latest_msg)
        self.assertIsNone(s.state()["map"])
        self.assertEqual(s.compute_once()["status"], "NO_KNOWN_THREAT")
        s.on_info(body(r, 3.0)); s.on_init()
        self.assertTrue(s.on_info(body(r, 0.3)))            # 5초 안에 다시 시작해도 /init으로 구분

    def test_versus_frozen_info_uses_get_action(self):
        s, r = session(hfov_deg=360.0), rows(1)[0]
        act = lambda x, z, az: {"position": {"x": x, "y": 10.0, "z": z}, "turret": {"x": az, "y": 0.0}}  # noqa: E731
        ex, ez = float(r["enemy_x"]), float(r["enemy_z"])
        for i in range(4):
            s.on_action("enemy", act(ex + 3 * i, ez, 40.0))
            s.on_info(body(r, 1.0 + i))
        self.assertEqual(s.frame["source"], "get_action")
        self.assertAlmostEqual(s.frame["truth"]["x"], ex + 9)

    def test_map_check_and_enemy_server_warning(self):
        s, r = session(), rows(1)[0]
        ob = lambda bs: {"obstacles": [dict(zip(("x_min", "x_max", "z_min", "z_max"), b)) for b in bs]}  # noqa: E731
        s.on_obstacles(ob(s.boxes))
        self.assertNotIn("map", s.warn)
        with open(os.path.join(ROOT, "verification", "v5_terrain_range", "logs", "pf_run1", "player.jsonl"), encoding="utf-8") as f:
            other = [json.loads(x)["body"] for x in f if '"/update_obstacle"' in x]
        s.on_obstacles(next(b for b in other if b and b.get("obstacles")))        # 같은 맵, 집 위치만 다른 실제 기록
        self.assertNotIn("map", s.warn)
        self.assertIn("longdist2 확인", s.events[-1]["text"])
        s.on_obstacles(ob([(b[0] + 20, b[1] + 20, b[2], b[3]) for b in s.boxes]))
        self.assertIn("map", s.warn)
        for i in range(12):
            s.on_info(body(r, 1.0 + i))
        self.assertIn("enemy", s.warn)
        s.on_action("enemy", {"position": {"x": 1.0, "y": 9.0, "z": 1.0}, "turret": {"x": 0.0, "y": 0.0}})
        self.assertNotIn("enemy", s.warn)

    def test_versus_stationary_own_uses_get_action(self):
        """2026-12-22 실제 실행에서 난 오류: 아군이 서 있으면 멈춘 /info 위치 (59, 27)를 그대로 썼다."""
        act = lambda x, z, az: {"position": {"x": x, "y": 10.0, "z": z}, "turret": {"x": az, "y": 0.0}}  # noqa: E731
        s, r = session(warmup=4), rows(1)[0]
        stuck = dict(playerPos={"x": 59.35, "y": 9.0, "z": 27.23}, playerTurretX=0.0,
                     enemyPos={"x": 135.46, "y": 9.0, "z": 276.87}, enemyTurretX=180.0)
        self.assertFalse(s.on_info(body(r, 1.0, **stuck)))              # /get_action이 오기 전 멈춘 값은 쓰지 않음
        s.on_action("player", act(160.0, 80.0, 270.0))
        s.on_action("enemy", act(80.0, 77.0, 120.0))
        for t in (1.5, 2.0):
            self.assertTrue(s.on_info(body(r, t, **stuck)))
            self.assertEqual((s.frame["own"], s.frame["cam_az"]), ((160.0, 80.0), 270.0))
            self.assertEqual((s.frame["truth"]["x"], s.frame["truth"]["muzzle"]), (80.0, 120.0))
        self.assertEqual(s.compute_once()["own"], [160.0, 80.0])

    def test_small_offset_and_simulation_lag(self):
        act = lambda x, z, az: {"position": {"x": x, "y": 10.0, "z": z}, "turret": {"x": az, "y": 0.0}}  # noqa: E731
        s, r = session(), rows(1)[0]
        px, pz = float(r["player_x"]), float(r["player_z"])
        for i in range(4):                                              # 제자리에서 포탑만 돌려도 알아챔
            s.on_action("player", act(px, pz, 200.0))
            s.on_info(body(r, 1.0 + i, playerTurretX=0.0))
        self.assertEqual(s.frame["cam_az"], 200.0)
        s = session()
        for i in range(5):                                              # Simulation: 달리는 중 시차 6 m는 멈춤이 아님
            s.on_action("player", act(px + 6 * i + 6, pz, 0.0))
            s.on_info(body(r, 1.0 + i, playerPos={"x": px + 6 * i, "y": 9.0, "z": pz}, playerTurretX=0.0))
            self.assertEqual(s.frame["own"], (px + 6 * i, pz))

    def test_bad_info(self):
        s = session()
        for b in (None, {}, {"time": "x"}, {"time": 1.0, "playerPos": {}}):
            self.assertFalse(s.on_info(b))
        self.assertIsNone(s.compute_once())


class TestDrive(unittest.TestCase):
    def test_patrol_loop_without_hull_input(self):
        """차체 방위를 받지 못해도 한 바퀴를 돌고, 방위 추정 오차가 작고, 장애물에 막히지 않아야 한다."""
        for dt in (0.2, 0.5):
            for fresh in (True, False):
                k, est, pat, t = Tank(160.0, 80.0, 0.0, session().boxes), HullEstimator(), OwnPatrol(), 0.0
                seen, err = set(), []
                for i in range(int(120 / dt)):
                    pos, tur = (round(k.x, 2), round(k.z, 2)), round(k.tur, 2)
                    est.update(t, pos, tur, fresh=fresh and i == 0)
                    if est.sure and t > 5:
                        err.append(abs(wrap(est.h - k.h)))
                    k.cmd = pat.command(t, pos, tur, est.known, {"obs": None, "pred": None})
                    self.assertFalse(k.cmd["fire"])
                    est.sent(t, pos, tur, k.cmd)
                    seen.add(pat.i)
                    for _ in range(int(dt / 0.02)):
                        k.step(0.02)
                    t += dt
                with self.subTest(dt=dt, fresh=fresh):
                    self.assertEqual(seen, set(range(len(pat.ROUTE))))
                    self.assertLess(float(np.percentile(err, 95)), 12.0)
                    self.assertGreater(min(x for x, _ in k.trail), 104.0)      # 적 구역으로 들어가지 않음
                    self.assertGreater(k.path_m, 300.0)

    def test_turret_uses_observation_then_e18(self):
        pat = OwnPatrol()
        self.assertAlmostEqual(pat._look(0.0, (160.0, 80.0), {"obs": (60.0, 80.0), "pred": (0.0, 0.0)}), 270.0)
        self.assertAlmostEqual(pat._look(0.5, (160.0, 80.0), {"obs": None, "pred": (160.0, 0.0)}), 270.0)      # 잠깐은 유지
        self.assertAlmostEqual(pat._look(10.0, (160.0, 80.0), {"obs": None, "pred": (160.0, 0.0)}), 180.0)     # E18 쪽 (훑기 중심)

    def test_mid_session_calibration_sign(self):
        """2026-12-22 18:23 실제 실행 오류: 멈춘 180도가 먼저 전달돼 D 키 회전이 -16도로 보였다 (실제 +58도)."""
        s, r = session(warmup=4), rows(1)[0]
        p = Pilot(s, own_auto=False)
        stuck = json.dumps(body(r, 1464.0, enemyPos={"x": 135.5, "y": 9.0, "z": 276.9}, enemyBodyX=180.0, enemyTurretX=180.0)).encode()
        s.on_info(json.loads(stuck))
        seen = [json.loads(p.edit_info(stuck))["enemyBodyX"]]
        turn = json.dumps(dict(relay.STOP, moveWS={"command": "", "weight": 0.0}, moveAD={"command": "D", "weight": 1.0})).encode()
        import unittest.mock as um
        for i in range(8):
            a = {"position": {"x": 66.6, "y": 8.8, "z": 98.56}, "turret": {"x": 106.32 + 8.0 * i, "y": 0.0}}
            with um.patch("risk_live.drive.time.monotonic", return_value=100.0 + 0.2 * i):
                p.on_response("enemy", json.dumps(a).encode(), turn)
            s.on_action("enemy", a)
            s.on_info(dict(json.loads(stuck), time=1464.2 + 0.2 * i))
            seen.append(json.loads(p.edit_info(stuck))["enemyBodyX"])
        self.assertIsNone(seen[0])
        self.assertAlmostEqual(seen[-1] - seen[1], 56.0, places=3)
        self.assertIsNone(s.hull["enemy"])                                  # 기준 확인 전이라 가상 인식에는 넣지 않음

    def test_info_rewritten_only_when_frozen(self):
        s, r = session(), rows(1)[0]
        p, stop = Pilot(s, own_auto=False), json.dumps(relay.STOP).encode()
        raw = json.dumps(body(r, 1.0)).encode()
        s.on_info(json.loads(raw))
        self.assertIsNone(json.loads(p.edit_info(raw))["enemyBodyX"])       # 적 /get_action 전에는 차체를 알리지 않음
        a = {"position": {"x": 80.0, "y": 9.0, "z": 20.0}, "turret": {"x": 33.0, "y": 0.0}}
        self.assertIs(p.on_response("enemy", json.dumps(a).encode(), stop), stop)
        s.on_info(body(r, 1.2))
        self.assertIs(p.edit_info(raw), raw)                                # 멈추지 않았으면 원본 그대로
        s.on_action("enemy", a)
        s.on_info(body(r, 1.5))
        d = json.loads(p.edit_info(raw))
        self.assertEqual((d["enemyPos"], d["enemyTurretX"], d["enemyBodyX"]), (a["position"], 33.0, 33.0))
        self.assertEqual(d["playerPos"], json.loads(raw)["playerPos"])


class TestE18Source(unittest.TestCase):
    def test_cells_match_original_e18(self):
        e = E18Source()
        self.assertEqual(e.message(0.0)["status"], "NO_TRACK")
        for t, x in ((1.0, 50.0), (1.5, 55.0), (2.0, 60.0)):
            tr = {"position": {"x": x, "z": 70.0}, "pos_cov": [1.0, 0.0, 1.0], "body_az_deg": 90.0, "body_sigma_deg": 5.0,
                  "velocity": {"speed": 10.0}, "confidence": 0.9}
            self.assertTrue(e.observe(tr, t)["accepted"])
        for t in (2.0, 2.7, 9.0):
            m, orig = e.message(t), e.trk.e18(t)
            for p, q in zip(m["points"], orig["points"]):
                c = p.pop("cells")
                self.assertEqual(p, q)
                mean = np.average(np.array(c["ij"]) * 2.0 + 1.0, axis=0, weights=c["n"])
                self.assertLess(np.hypot(mean[0] - q["x"], mean[1] - q["z"]), 1.0)


class TestRelay(unittest.TestCase):
    def test_passthrough_dashboard_and_upstream_down(self):
        got = []

        class Up(relay._Base):
            def _do(self):
                n = int(self.headers.get("Content-Length") or 0)
                got.append((self.command, self.path, self.rfile.read(n)))
                self.reply(200, b'{"echo": 1}')
            do_GET = do_POST = _do

        up = relay._serve(relay._Server(("127.0.0.1", 0), Up))
        s = session().start()
        ports = []
        servers = []
        import socket
        for _ in range(3):
            k = socket.socket(); k.bind(("127.0.0.1", 0)); ports.append(k.getsockname()[1]); k.close()
        try:
            servers = relay.attach(s, ports[0], ports[1], up.server_address[1], up.server_address[1]) + [relay.make_dash(ports[2], s)]
            self.assertEqual(call(ports[2], "GET", "/risk_map")[0], 503)
            r = rows(1)[0]
            code, data, _ = call(ports[0], "POST", "/info", body(r, 1.0))
            self.assertEqual((code, data), (200, b'{"echo": 1}'))
            self.assertEqual(json.loads(got[0][2]), body(r, 1.0))
            for _ in range(2400):           # 캐시가 없는 첫 실행은 계산이 오래 걸린다 (최대 120초)
                if s.latest_msg:
                    break
                time.sleep(0.05)
            m = json.loads(call(ports[2], "GET", "/risk_map")[1])
            self.assertEqual(export.decode(m)["risk"].shape, (300, 300))
            st = json.loads(call(ports[2], "GET", "/state?seq=-1")[1])
            self.assertIn("risk", st["map"])
            self.assertNotIn("risk", json.loads(call(ports[2], "GET", f"/state?seq={st['map']['seq']}")[1])["map"])
            up.shutdown(); up.server_close()
            code, data, _ = call(ports[1], "POST", "/get_action", {})
            self.assertEqual((code, json.loads(data)["moveWS"]["command"]), (200, "STOP"))
            self.assertEqual(call(ports[0], "GET", "/init")[0], 502)
        finally:
            for v in servers:
                v.shutdown(); v.server_close()
            s.stop()


if __name__ == "__main__":
    unittest.main(verbosity=2)
