import unittest
import tempfile
from pathlib import Path
import json
import zone
import zone_adapter


class FakePositionLog:
    def __init__(self, own, enemy, meta=None):
        self._own = own
        self._enemy = enemy
        self._meta = meta or {"own_source": "info", "enemy_source": "info"}

    def snapshot(self):
        return self._own, self._enemy, self._meta


class FakeState:
    def __init__(self, own, enemy, p_az=0.0, p_el=0.0, e_az=180.0, e_pitch=0.0):
        self.positions = FakePositionLog(own, enemy)
        self.player_turret_az = p_az
        self.player_turret_elev = p_el
        self.enemy_turret_raw = e_az
        self.enemy_body_pitch = e_pitch


class TestZoneAdapter(unittest.TestCase):
    def setUp(self):
        self.a = [20.0, 5.0, 20.0, 0.0, 0.0]
        self.b = [20.0, 5.0, 120.0, 180.0, 0.0]
        self.rows = [
            zone.event(i, f"r{i}", 1, "MARK", self.a, self.b, [20.0 + i, 5.0, 118.0], "terrain")
            for i in range(10)
        ]
        self.pools = {"near": [], "mid": zone.model(self.rows)}

    def test_predict_from_state_mid(self):
        st = FakeState((20.0, 5.0, 20.0), (20.0, 5.0, 120.0), 0.0, 0.0, 180.0, 0.0)
        pred = zone_adapter.predict_from_state(self.pools, st, include_red=True)
        self.assertEqual(pred["zone_band"], "mid")
        self.assertEqual(pred["blue"]["center"], [24.5, 118.0])
        summary = zone_adapter.summarize_prediction(pred)
        self.assertEqual(summary["blue_status"], "ESTIMATE")

    def test_out_of_range(self):
        st = FakeState((0.0, 5.0, 0.0), (200.0, 5.0, 0.0))
        pred = zone_adapter.predict_from_state(self.pools, st)
        self.assertEqual(pred["zone_band"], "far_or_out")
        self.assertEqual(pred["blue"]["reason"], "OUT_OF_ZONE_RANGE")

    def test_load_zone_pools(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "mid.json"
            p.write_text(json.dumps(self.rows), encoding="utf-8")
            pools = zone_adapter.load_zone_pools(tmp)
            self.assertEqual(len(pools["mid"]), 10)
            self.assertEqual(pools["near"], [])


if __name__ == "__main__":
    unittest.main()
