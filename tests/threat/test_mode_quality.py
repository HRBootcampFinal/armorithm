"""[모드 호환성] 품질 코드 의미 구분: Q_MISSING / Q_NOT_AVAILABLE / Q_FROZEN, 모드별 가용표, 값 노출 규칙."""
import copy
import os
import sys
import unittest

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, ROOT)

from tank_autonomy.decide.threat import config  # noqa: E402
from tank_autonomy.decide.threat.inputs import InputReceiver, Msg  # noqa: E402
from tank_autonomy.decide.threat.inputs import availability as av  # noqa: E402
from tank_autonomy.decide.threat.quality import FAULTS, STRUCTURAL, USABLE, Q  # noqa: E402

BASE = config.load()


def cfg_mode(mode):
    c = copy.deepcopy(BASE)
    c["input"]["mode"] = mode
    return c


def info(t, x=60.0, z=30.0, **kw):
    b = {"time": t, "playerPos": {"x": x, "y": 8.0, "z": z}, "playerSpeed": 1.0, "playerHealth": 100.0,
         "playerTurretX": 10.0, "playerTurretY": 1.0, "playerBodyX": 0.0, "playerBodyY": 0.0, "playerBodyZ": 0.0}
    b.update(kw)
    return b


def action(x=60.0, z=30.0, az=10.0, pitch=1.0, y=8.0):
    return {"position": {"x": x, "y": y, "z": z}, "turret": {"x": az, "y": pitch}}


def run(mode, msgs):
    rx = InputReceiver(cfg_mode(mode), use_local_terrain=False)
    log = [rx.process(m) for m in msgs]
    return rx, log


def moving_sim(n=4, t0=1.0, recv0=100.0):
    """simulation: 매 프레임 위치가 바뀌는 정상 흐름 (/info + /get_action)."""
    out = [Msg("init", None, recv0 - 0.1)]
    for i in range(n):
        out.append(Msg("info", info(t0 + 0.5 * i, x=60.0 + i), recv0 + 0.5 * i))
        out.append(Msg("action", action(x=60.0 + i), recv0 + 0.5 * i + 0.05))
    return out


def moving_versus(n=4, t0=1.0, recv0=100.0):
    """versus: /info 위치는 첫 값에서 멈춤(값은 옴), /get_action은 정상."""
    out = [Msg("init", None, recv0 - 0.1)]
    for i in range(n):
        out.append(Msg("info", info(t0 + 0.5 * i, x=60.0), recv0 + 0.5 * i))
        out.append(Msg("action", action(x=60.0 + 2 * i, az=10.0 + i), recv0 + 0.5 * i + 0.05))
    return out


class TestCodeDefinitions(unittest.TestCase):
    def test_three_codes_distinct_and_unusable(self):
        self.assertEqual(len({Q.MISSING, Q.NOT_AVAILABLE, Q.FROZEN}), 3)
        for q in (Q.MISSING, Q.NOT_AVAILABLE, Q.FROZEN):
            self.assertNotIn(q, USABLE)
        self.assertIn(Q.MISSING, FAULTS)
        self.assertIn(Q.FROZEN, FAULTS)
        self.assertIn(Q.NOT_AVAILABLE, STRUCTURAL)
        self.assertNotIn(Q.NOT_AVAILABLE, FAULTS)          # 구조적 불가는 고장이 아님
        self.assertFalse(FAULTS & STRUCTURAL)

    def test_doc_defines_codes(self):
        with open(os.path.join(ROOT, "tank_autonomy", "decide", "threat", "README.md"), encoding="utf-8") as f:
            doc = f.read()
        for q in (Q.MISSING, Q.NOT_AVAILABLE, Q.FROZEN):
            self.assertIn(q.value, doc)


class TestAvailabilityTable(unittest.TestCase):
    def test_complete_and_valid(self):
        for mode in av.MODES:
            self.assertEqual(set(av.AVAILABILITY[mode]), set(av.OWN_FIELDS), mode)
            for fld, (src, note) in av.AVAILABILITY[mode].items():
                self.assertIn(src, ("info", "action", "derived", None), (mode, fld))
                if src is None:
                    self.assertTrue(note, f"{mode}.{fld}: 쓰지 않는 필드는 사유가 있어야 함")

    def test_versus_never_reads_info_pose(self):
        for fld in av.POSE_FIELDS:
            self.assertNotEqual(av.source("versus", fld)[0], "info", fld)

    def test_mode_null_everything_not_available(self):
        for fld in av.OWN_FIELDS:
            self.assertEqual(av.structural_quality(None, fld), Q.NOT_AVAILABLE)

    def test_config_rejects_unknown_mode_and_missing_section(self):
        c = copy.deepcopy(BASE)
        c["input"]["mode"] = "versos"
        with self.assertRaises(config.ConfigError):
            config.validate(c)
        c = copy.deepcopy(BASE)
        del c["input"]
        with self.assertRaises(config.ConfigError):
            config.validate(c)
        c = copy.deepcopy(BASE)
        del c["input"]["freeze"]["action_identical_max_s"]
        with self.assertRaises(config.ConfigError):
            config.validate(c)


class TestNotAvailableVsMissing(unittest.TestCase):
    def test_health_present_but_not_available(self):
        # 체력 값이 메시지에 있어도(100) 두 모드 모두 읽지 않는다
        for mode, msgs in (("simulation", moving_sim()), ("versus", moving_versus())):
            rx, _ = run(mode, msgs)
            f = rx.frame(now_recv=101.6)
            self.assertEqual(f.quality.own_fields["health"], Q.NOT_AVAILABLE, mode)
            self.assertIsNone(f.own.health, mode)
            self.assertTrue(f.quality.own_reasons["health"])

    def test_health_absent_is_not_missing(self):
        # 쓰지 않는 필드가 빠진 것은 고장이 아니다 → 메시지 수용
        msgs = moving_sim()
        for m in msgs:
            if m.kind == "info":
                m.body.pop("playerHealth")
        rx, log = run("simulation", msgs)
        self.assertTrue(all(r["action"] == "ACCEPT" for r in log if r["kind"] == "info"))
        self.assertEqual(rx.frame(now_recv=101.6).quality.own_fields["health"], Q.NOT_AVAILABLE)

    def test_contract_field_absent_is_missing(self):
        # 이 모드에서 와야 하는 필드(위치)가 빠지면 Q_MISSING, 값은 None
        msgs = moving_sim(3)
        msgs.append(Msg("info", {k: v for k, v in info(3.0, x=70.0).items() if k != "playerPos"}, 101.5))
        rx, log = run("simulation", msgs)
        self.assertEqual(log[-1]["action"], "REJECT")
        self.assertEqual(log[-1]["quality"], Q.MISSING.value)
        f = rx.frame(now_recv=101.6)
        self.assertEqual(f.quality.own_fields["position"], Q.MISSING)
        self.assertIsNone(f.own.x)
        self.assertNotEqual(f.quality.own_pose, Q.OK)

    def test_missing_clears_when_field_returns(self):
        msgs = moving_sim(3)
        msgs.append(Msg("info", {k: v for k, v in info(3.0, x=70.0).items() if k != "playerPos"}, 101.5))
        msgs.append(Msg("info", info(3.5, x=71.0), 102.0))
        rx, _ = run("simulation", msgs)
        self.assertEqual(rx.frame(now_recv=102.1).quality.own_fields["position"], Q.OK)

    def test_versus_action_missing_position_is_missing(self):
        msgs = moving_versus(3)
        msgs.append(Msg("action", {"turret": {"x": 1, "y": 1}}, 101.6))
        rx, log = run("versus", msgs)
        self.assertEqual(log[-1]["quality"], Q.MISSING.value)
        f = rx.frame(now_recv=101.7)
        self.assertEqual(f.quality.own_fields["position"], Q.MISSING)
        self.assertIsNone(f.own.x)

    def test_versus_body_fields_not_available_even_if_present(self):
        rx, _ = run("versus", moving_versus())
        f = rx.frame(now_recv=101.6)
        for fld in ("body_az", "body_pitch_roll", "health"):
            self.assertEqual(f.quality.own_fields[fld], Q.NOT_AVAILABLE, fld)
        self.assertIsNone(f.own.body_az_deg)
        self.assertIsNone(f.own.body_pitch_deg)

    def test_mode_null_holds_everything(self):
        rx, _ = run(None, moving_sim())
        f = rx.frame(now_recv=101.6)
        self.assertEqual(f.quality.own_pose, Q.NOT_AVAILABLE)
        self.assertTrue(all(q == Q.NOT_AVAILABLE for q in f.quality.own_fields.values()))
        self.assertIsNone(f.own.x)


class TestValueExposureRule(unittest.TestCase):
    """품질이 Q_OK가 아닌 필드는 값이 None이어야 한다 (갱신 안 되는 값을 정상처럼 쓸 수 없게)."""
    FIELD_ATTR = {"position": ("x", "y", "z"), "speed": ("speed",), "turret_az": ("turret_az_deg",),
                  "gun_pitch": ("gun_pitch_deg",), "body_az": ("body_az_deg",),
                  "body_pitch_roll": ("body_pitch_deg", "body_roll_deg"), "health": ("health",)}

    def check(self, f):
        if f.own is None:
            return
        for fld, attrs in self.FIELD_ATTR.items():
            q = f.quality.own_fields[fld]
            for a in attrs:
                v = getattr(f.own, a)
                if q == Q.OK:
                    self.assertIsNotNone(v, (fld, a))
                else:
                    self.assertIsNone(v, (fld, a, q))
        pose_ok = all(f.quality.own_fields[k] == Q.OK for k in av.POSE_FIELDS)
        self.assertEqual(f.quality.own_pose == Q.OK, pose_ok)

    def test_rule_over_scenarios(self):
        scen = {
            "sim_normal": ("simulation", moving_sim(6)),
            "sim_frozen_info": ("simulation", [Msg("info", info(1.0 + 0.5 * i), 100 + 0.5 * i) for i in range(6)]),
            "versus_normal": ("versus", moving_versus(6)),
            "versus_no_action": ("versus", [Msg("info", info(1.0 + 0.5 * i), 100 + 0.5 * i) for i in range(6)]),
            "null_mode": (None, moving_sim(4)),
        }
        for name, (mode, msgs) in scen.items():
            with self.subTest(name):
                rx = InputReceiver(cfg_mode(mode), use_local_terrain=False)
                for m in msgs:
                    rx.process(m)
                    self.check(rx.frame(now_recv=m.t_recv))
                self.check(rx.frame(now_recv=msgs[-1].t_recv + 5.0))   # STALE까지


if __name__ == "__main__":
    unittest.main()
