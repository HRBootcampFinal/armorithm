"""입력 어댑터·품질 판정·설정·가정 목록 시험."""
import copy
import os
import re
import sys
import unittest

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, ROOT)

from tank_autonomy.decide.threat import assumptions, config  # noqa: E402
from tank_autonomy.decide.threat.inputs import perception_adapter as pa  # noqa: E402
from tank_autonomy.decide.threat.inputs import sim_adapter as sa  # noqa: E402
from tank_autonomy.decide.threat.inputs import terrain_adapter as ta  # noqa: E402
from tank_autonomy.decide.threat.inputs import turret_adapter as tu  # noqa: E402
from tank_autonomy.decide.threat.quality import Q  # noqa: E402

CFG = config.load()
B = CFG["bounds"]
TR = {"track_id": "T1", "state": "OBSERVED", "t_last_obs": 5.0, "t_first_det": 1.0,
      "position": {"x": 60.0, "z": 280.0}, "pos_cov": [1.0, 0.1, 1.0], "velocity": {"speed": 2.0, "heading_deg": 450.0},
      "muzzle_az_deg": -90.0, "muzzle_sigma_deg": 3.0, "body_az_deg": 180.0, "cls": "tank", "confidence": 0.8}


def msg(*trs, schema=pa.SCHEMA):
    return {"schema": schema, "t_gen": 5.0, "tracks": [copy.deepcopy(t) for t in trs]}


def tr(**kw):
    d = copy.deepcopy(TR)
    d.update(kw)
    return d


class TestPerception(unittest.TestCase):
    def q(self, d, min_conf=None):
        _, ts, _ = pa.parse_tracks(msg(d), B, min_conf)
        return ts[0].quality

    def test_valid_and_normalized(self):
        t_gen, ts, issues = pa.parse_tracks(msg(TR), B)
        t = ts[0]
        self.assertEqual((t_gen, t.quality, issues), (5.0, Q.OK, []))
        self.assertEqual((t.heading_deg, t.muzzle_az_deg), (90.0, 270.0))

    def test_states(self):
        self.assertEqual(self.q(tr(state="PREDICTED")), Q.PREDICTED)
        self.assertEqual(self.q(tr(state="LOST", position=None)), Q.LOST)
        self.assertEqual(self.q(tr(state="GONE")), Q.INVALID)

    def test_missing_and_invalid(self):
        self.assertEqual(self.q(tr(position=None)), Q.MISSING)
        self.assertEqual(self.q(tr(position={"x": 1.0})), Q.INVALID)
        self.assertEqual(self.q(tr(position={"x": 400.0, "z": 1.0})), Q.INVALID)
        self.assertEqual(self.q(tr(pos_cov=[1.0, 2.0, 1.0])), Q.INVALID)        # 양의 정부호 아님
        self.assertEqual(self.q(tr(velocity={"speed": -1.0})), Q.INVALID)
        self.assertEqual(self.q(tr(confidence=1.5)), Q.INVALID)
        self.assertEqual(self.q(tr(muzzle_az_deg=True)), Q.INVALID)            # bool은 숫자가 아님
        self.assertEqual(self.q(tr(muzzle_sigma_deg=-1.0)), Q.INVALID)

    def test_optional_null_is_not_zero(self):
        _, ts, _ = pa.parse_tracks(msg(tr(muzzle_az_deg=None, velocity=None)), B)
        self.assertEqual((ts[0].quality, ts[0].muzzle_az_deg, ts[0].speed), (Q.OK, None, None))

    def test_low_conf_only_when_configured(self):
        self.assertEqual(self.q(tr(confidence=0.3)), Q.OK)
        self.assertEqual(self.q(tr(confidence=0.3), min_conf=0.5), Q.LOW_CONF)

    def test_message_level(self):
        self.assertEqual(pa.parse_tracks({"tracks": []}, B)[0], None)
        _, ts, issues = pa.parse_tracks(msg(TR, TR, schema="other"), B)
        self.assertEqual(len(ts), 2)
        self.assertTrue(any("중복" in i for i in issues) and any("schema" in i for i in issues))
        _, ts, issues = pa.parse_tracks({"t_gen": 1.0, "tracks": [None, {"state": "OBSERVED"}]}, B)
        self.assertEqual((ts, len(issues)), ([], 3))     # schema 없음 + 항목 2개


class TestSim(unittest.TestCase):
    BODY = {"time": 1.0, "playerPos": {"x": 60, "y": 8, "z": 27}, "playerSpeed": 0, "playerHealth": 100,
            "playerTurretX": 10, "playerTurretY": 2, "playerBodyX": 0, "playerBodyY": 0, "playerBodyZ": 0}

    def test_ok(self):
        own, q, _, _ = sa.parse_info(dict(self.BODY), B)
        self.assertEqual((q, own.turret_az_deg, own.gun_pitch_deg), (Q.OK, 10.0, 2.0))

    def test_missing_null_bool_range(self):
        for k, v, want in (("playerHealth", None, Q.MISSING), ("playerSpeed", True, Q.INVALID),
                           ("playerPos", {"x": 1, "y": 1}, Q.INVALID), ("playerPos", {"x": -5, "y": 1, "z": 1}, Q.INVALID)):
            b = dict(self.BODY)
            b[k] = v
            self.assertEqual(sa.parse_info(b, B)[1], want, k)
        b = dict(self.BODY)
        del b["time"]
        self.assertEqual(sa.parse_info(b, B)[1], Q.MISSING)

    def test_bullet_and_obstacles(self):
        self.assertEqual(sa.parse_bullet({"x": 1, "y": 2, "z": 3, "hit": "terrain"}, 0.0)[0].hit, "terrain")
        self.assertIsNone(sa.parse_bullet({"x": 1, "y": 2, "hit": "terrain"}, 0.0)[0])
        self.assertEqual(sa.parse_obstacles({"obstacles": []})[0], [])
        self.assertIsNone(sa.parse_obstacles({"obstacles": [{"x_min": 2, "x_max": 1, "z_min": 0, "z_max": 1}]})[0])


class TestTerrainTurret(unittest.TestCase):
    def test_grid(self):
        g, _ = ta.parse_grid({"schema": ta.SCHEMA, "origin": {"x": 0, "z": 0}, "cell_m": 2.0, "nx": 2, "nz": 3,
                              "height_m": [[1, 2], [3, 4], [5, 6]], "blocked": [[0, 1], [0, 0], [0, 0]]})
        self.assertEqual((g.index_of(3.0, 1.0), bool(g.blocked[0, 1]), g.index_of(5.0, 1.0)), ((0, 1), True, None))
        self.assertIsNone(ta.parse_grid({"origin": {"x": 0, "z": 0}, "cell_m": 1, "nx": 2, "nz": 2,
                                         "height_m": [[1, 2]], "blocked": [[0, 0]]})[0])

    def test_local_grid_matches_peak(self):
        import numpy as np
        p = config.project_path(CFG["terrain_local"]["heightmap"])
        if not os.path.exists(p):
            self.skipTest("높이맵 없음")
        g = ta.grid_from_local(np.load(p), 300.0, 600.0, 1.0, [])
        i, j = g.index_of(68.55, 183.98)
        self.assertAlmostEqual(float(g.heights[i, j]), 21.39, delta=0.3)      # v5 실측 최고점

    def test_turret(self):
        s, _ = tu.spec_from_config(CFG)
        self.assertEqual((s.source, s.pitch_max_deg), ("local", 10.0))
        self.assertIsNone(tu.parse_spec({"yaw_rate_deg_s_per_weight": 40, "pitch_rate_deg_s": 5,
                                         "pitch_min_deg": 10, "pitch_max_deg": -5})[0])


class TestConfigAndAssumptions(unittest.TestCase):
    def test_config_fail_closed(self):
        bad = copy.deepcopy(CFG)
        del bad["perception"]["min_confidence"]
        with self.assertRaises(config.ConfigError):
            config.validate(bad)
        with self.assertRaises(config.ConfigError):
            config.load(os.path.join(ROOT, "config", "없는파일.json"))

    def test_assumption_ids_documented(self):
        with open(os.path.join(ROOT, "tank_autonomy", "decide", "threat", "ASSUMED_FORMATS.md"), encoding="utf-8") as fh:
            doc = fh.read()
        self.assertEqual(sorted(set(re.findall(r"\bA-\d\d\b", doc))), sorted(assumptions.IDS))
        self.assertEqual(len(assumptions.IDS), len(set(assumptions.IDS)))


if __name__ == "__main__":
    unittest.main()
