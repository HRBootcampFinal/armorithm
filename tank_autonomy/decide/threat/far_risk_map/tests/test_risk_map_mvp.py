"""C1.04 원거리 위험도 지도 MVP v0.1 기능 시험 (2026-12-22).

기능 검증만 한다 (계산·연동·출력 형식). 실제 명중률 검증이 아니다 — 명중 가능성은 검증 전 상대 점수.
합성 데이터 + 실제 LONGDIST2 지형·장애물(v5 pf_run3 기록 상자) + 실제 위협구역 엔진 v0.7.7.
기존 시험·기준선·엔진 파일은 바꾸지 않는다.
"""
import copy
import os
import sys
import unittest

import numpy as np

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "src"))

from risk_map import config as RC  # noqa: E402
from risk_map import e18 as E18  # noqa: E402
from risk_map import export as EX  # noqa: E402
from risk_map.engine import RiskMapEngine  # noqa: E402
from risk_map.hit_model import ConstantHitModel, PhysicsHitModelV1, make_hit_model  # noqa: E402
from risk_map.score import integrate, time_weights, zone_score  # noqa: E402
from risk_map.synthetic import SyntheticScenario  # noqa: E402
from risk_engine.zones.threat import L1, L2, L3, NONE, compute_threat  # noqa: E402

_ENG = None


def eng():
    global _ENG
    if _ENG is None:
        _ENG = RiskMapEngine(RC.load())
    return _ENG


def e18_single(x, z, t=0.0, r95=1.0, dts=(1.0,)):
    return {"t_gen": t, "episode_id": "T", "status": "OK", "horizon_s": 10.0, "step_s": 1.0,
            "points": [{"dt": d, "x": x, "z": z, "cov": [0.1, 0.0, 0.1], "radius95": r95} for d in dts]}


class TestCacheEqualsEngine(unittest.TestCase):
    """가정 A14: 캐시 위 포구 각도 판정 = 엔진 compute_threat 직접 호출 (앵커 위치에서 칸 단위 일치)."""

    CASES = [((81.0, 77.0), 0.0, 2.0, (200.0, 40.0)),
             ((81.0, 77.0), 95.0, 2.0, (200.0, 120.0)),
             ((89.0, 21.0), 30.0, 5.0, (200.0, 40.0)),
             ((41.0, 129.0), 150.0, 1.0, (60.0, 60.0)),
             ((9.0, 61.0), 270.0, 2.0, (200.0, 200.0)),
             ((81.0, 77.0), 300.0, None, (150.0, 150.0)),
             ((81.0, 77.0), "toward_own", 2.0, (200.0, 40.0)),       # 포신 축이 아군을 향함 → 모래시계
             ((49.0, 109.0), "toward_own", 2.0, (250.0, 250.0))]

    @staticmethod
    def az_of(ad, az, own):
        if az == "toward_own":
            import math
            return math.degrees(math.atan2(own[0] - ad.x, own[1] - ad.z)) % 360.0
        return az

    def test_equal(self):
        e = eng()
        c = e.cache
        for (x, z), az, sig, own in self.CASES:
            a = c.snap(x, z)
            ad = c.get(*a)
            az = self.az_of(ad, az, own)
            lo, hi, _, bidir = c.levels(ad, az, sig, *own)
            LO = np.zeros(c.n, np.int8); HI = np.zeros(c.n, np.int8)
            LO[ad.idx] = lo; HI[ad.idx] = hi
            g = compute_threat(e.ctx.frame([e.ctx.track(ad.x, ad.z, az, sig)], e.ctx.own(*own)), e.ctx.cfg)
            with self.subTest(anchor=(ad.x, ad.z), az=az, sig=sig, own=own, bidir=bidir):
                self.assertEqual(int((LO != g.lower.ravel()).sum()), 0)
                self.assertEqual(int((HI != g.upper.ravel()).sum()), 0)
                self.assertGreater(int((HI == L1).sum()) + int((HI == L2).sum()), 0)

    def test_hourglass_case_present(self):
        """시험 사례 중 모래시계(양방향)가 실제로 켜지는 경우가 하나 이상 있어야 동일성 시험이 의미 있다."""
        e = eng()
        c = e.cache
        flags = []
        for (x, z), az, sig, own in self.CASES:
            ad = c.get(*c.snap(x, z))
            flags.append(c.levels(ad, self.az_of(ad, az, own), sig, *own)[3])
        self.assertIn(True, flags)
        self.assertIn(False, flags)


class TestScore(unittest.TestCase):
    def test_zone_score(self):
        z = zone_score(np.array([NONE, L3, L2, L1]), np.array([0.0, 0.0, 1.5, 5.0]), 0.2, 1.5)
        self.assertEqual(z[0], 0.0)
        self.assertAlmostEqual(float(z[1]), 1.0, places=6)
        self.assertAlmostEqual(float(z[2]), 0.2 + 0.8 * np.exp(-1.0), places=5)
        self.assertEqual(z[3], 1.0)

    def test_integrate_bounds(self):
        rng = np.random.default_rng(0)
        r0, rf = rng.random(1000), rng.random(1000)
        r = integrate(r0, rf, 0.5)
        self.assertTrue(np.all(r >= r0 - 1e-6) and np.all(r <= 1.0))
        self.assertTrue(np.all(integrate(np.zeros(10), np.ones(10), 0.5) <= 0.5 + 1e-6))

    def test_time_weights(self):
        w = time_weights([1, 2, 3], 4.5)
        self.assertAlmostEqual(float(w.sum()), 1.0)
        self.assertTrue(w[0] > w[1] > w[2])


class TestHitModel(unittest.TestCase):
    def test_physics_monotone_and_range(self):
        m = make_hit_model(RC.load(), eng().ctx.cfg)
        self.assertIsInstance(m, PhysicsHitModelV1)
        d = np.arange(10, 191, 10, dtype=float)
        s = m.score(d, np.full_like(d, -2.0))
        self.assertTrue(np.all((s >= 0) & (s <= 1)))
        self.assertTrue(np.all(np.diff(s) <= 1e-6), "평지에서 멀수록 점수가 커지면 안 됨")
        self.assertEqual(m.output_semantics, "relative_score")

    def test_constant_equivalence(self):
        """상수 1 모델이면 r = Z (명중 가능성 결합이 Z를 바꾸지 않음) → R0는 0 아니면 Z값."""
        e = eng()
        rm = RC.load()
        e1 = RiskMapEngine(rm, ctx=e.ctx, hit_model=ConstantHitModel(1.0))
        e1.cache = e.cache
        r = e1.update(0.0, {"t": 0.0, "x": 81.0, "z": 77.0, "muzzle_az": 0.0, "muzzle_sigma": 2.0}, None, (200.0, 40.0))
        ad = e.cache.get(*e.cache.snap(81.0, 77.0))
        lo, hi, tt, _ = e.cache.levels(ad, 0.0, 2.0, 200.0, 40.0)
        Z = np.zeros(e.cache.n, np.float32)
        Z[ad.idx] = zone_score(hi, tt, 0.2, 1.5)
        np.testing.assert_allclose(r.r0.ravel(), Z, atol=1e-6)

    def test_external_swap(self):
        rm = copy.deepcopy(RC.load())
        rm["hit"]["impl"] = "risk_map.hit_model:ConstantHitModel"
        rm["hit"]["ConstantHitModel"] = 0.5
        m = make_hit_model(rm, eng().ctx.cfg)
        self.assertEqual(float(m.score(np.array([10.0]), np.array([0.0]))[0]), 0.5)


class TestEngineBehaviour(unittest.TestCase):
    def test_range_none_and_occupied(self):
        e = eng()
        r = e.update(0.0, {"t": 0.0, "x": 81.0, "z": 77.0, "muzzle_az": 0.0, "muzzle_sigma": 2.0},
                     e18_single(85.0, 77.0), (200.0, 40.0))
        self.assertEqual(r.status, "OK")
        self.assertEqual(r.risk.shape, (300, 300))
        self.assertTrue(np.all((r.risk >= 0) & (r.risk <= 1)))
        self.assertTrue(np.all(r.risk >= r.r0 - 1e-6))
        ad = e.cache.get(*e.cache.snap(81.0, 77.0))
        none = np.ones(e.cache.n, bool); none[ad.idx] = False
        ad2 = e.cache.get(*e.cache.snap(85.0, 77.0))
        none[ad2.idx] = False
        self.assertEqual(float(r.risk.ravel()[none].max()), 0.0, "어느 시점에서도 NONE인 칸은 0")

    def test_lost_direction_and_reacquisition(self):
        from unittest.mock import patch
        e = eng()
        e.reset("T")
        x, z = e.cache.anchor_pos(*e.cache.snap(81., 77.))
        obs = dict(t=0., x=x, z=z, muzzle_az=40., muzzle_sigma=2.)
        e.update(0., obs, None)
        with patch.object(e.cache, "levels", wraps=e.cache.levels) as levels:
            for t, own, az in [(1., (x + 30, z), 90.), (2., (x, z - 30), 180.)]:
                levels.reset_mock()
                r = e.update(t, None, e18_single(x, z, t=t), own)
                self.assertEqual(r.basis["muzzle_mode"], "toward_own")
                self.assertIsNone(r.basis["muzzle_az_deg"])
                self.assertEqual(levels.call_count, 1)
                self.assertEqual(levels.call_args.args[1], az)
                self.assertTrue(levels.call_args.kwargs["assumed"])
            r = e.update(3., dict(obs, t=3., muzzle_az=75.), None, (x, z - 30))
            self.assertEqual(r.basis["muzzle_mode"], "observed")
            self.assertEqual(levels.call_args.args[1], 75.)
            r = e.update(4., None, e18_single(x, z, t=4.))
            self.assertEqual(r.basis["muzzle_mode"], "unknown")
            self.assertIsNone(levels.call_args.args[1])

    def test_aligned_observation_and_own_state(self):
        e = eng()
        e.reset("aligned")
        x, z = e.cache.anchor_pos(*e.cache.snap(81., 77.))
        own = e.ctx.own(x + 40., z)
        obs = dict(t=0., x=x, z=z, muzzle_az=90., muzzle_sigma=2.)
        initial = e.update(0., obs, None, own_state=own)
        missed = e.update(1., None, None, own_state=own)
        self.assertEqual(missed.basis["own_xz"], [x + 40., z])
        self.assertEqual(missed.basis["muzzle_mode"], "toward_own")
        np.testing.assert_array_equal(initial.risk, missed.risk)
        bad = e.update(1.1, None, None, own_xz=(np.nan, z))
        self.assertIsNone(bad.basis["own_xz"])
        self.assertEqual(bad.basis["muzzle_mode"], "unknown")

    def test_lost_prior_tracks_own(self):
        from unittest.mock import patch
        import math
        e = eng()
        e.reset("T")
        lost = dict(status="LOST", episode_id="T", points=None)
        for ox, oz in [(200., 40.), (220., 55.)]:
            with patch.object(e.cache, "levels", wraps=e.cache.levels) as levels:
                r = e.update(40., None, lost, (ox, oz))
                self.assertEqual(r.status, "LOST_PRIOR")
                self.assertGreater(levels.call_count, 0)
                for call in levels.call_args_list:
                    ad, angle = call.args[:2]
                    self.assertAlmostEqual(angle, math.degrees(math.atan2(ox-ad.x, oz-ad.z)) % 360)
                self.assertTrue(np.isfinite(r.risk).all())

    def test_no_track_and_lost(self):
        e = eng()
        e.reset()
        r = e.update(0.0, None, {"t_gen": 0.0, "status": "NO_TRACK", "points": None})
        self.assertEqual(r.status, "NO_KNOWN_THREAT")
        self.assertEqual(float(r.risk.max()), 0.0)

    def test_observation_beats_no_track(self):
        """E18이 NO_TRACK/LOST여도 관측이 있으면 관측만으로 계산한 지도와 같아야 한다."""
        e = eng()
        obs = dict(t=0., x=81., z=77., muzzle_az=40., muzzle_sigma=2.)
        e.reset("NT")
        want = e.update(0., obs, None, (200., 40.))
        self.assertGreater(float(want.risk.max()), 0.0)
        for st in ("NO_TRACK", "LOST"):
            e.reset("NT")
            msg = {"t_gen": 0., "episode_id": "NT", "status": st, "points": None}
            r = e.update(0., obs, msg, (200., 40.))
            self.assertEqual((r.status, r.degraded), ("OK", ["E18_" + st]))
            np.testing.assert_array_equal(r.risk, want.risk)
        e.reset("NT")
        e.update(0., obs, None, (200., 40.))
        nt = lambda t: {"t_gen": t, "episode_id": "NT", "status": "NO_TRACK", "points": None}  # noqa: E731
        self.assertEqual(e.update(1., None, nt(1.), (200., 40.)).status, "OK")            # 직전 관측 유지
        self.assertEqual(e.update(5., None, nt(5.), (200., 40.)).status, "LOST_PRIOR")    # 본 적 있으므로 0으로 되돌리지 않음
        self.assertEqual(e.update(6., None, dict(nt(6.), episode_id="NEW"), (200., 40.)).status, "NO_KNOWN_THREAT")

    def test_particle_branches_kept(self):
        """두 갈래 파티클 → 대표 표본이 두 갈래에 남는다 (평균 한 점으로 줄이지 않음)."""
        rng = np.random.default_rng(1)
        a = np.c_[rng.normal(30, 1.5, 300), rng.normal(60, 1.5, 300)]
        b = np.c_[rng.normal(70, 1.5, 300), rng.normal(60, 1.5, 300)]
        pt = {"dt": 3.0, "x": 50.0, "z": 60.0, "radius95": 21.0, "cells": E18.cells_from_particles(np.r_[a, b], 2.0)}
        s, mode = E18.point_samples(pt, RC.load()["e18"], 4.0)
        self.assertEqual(mode, "particle_cells")
        xs = np.array([p[0] for p in s])
        self.assertTrue((xs < 40).any() and (xs > 60).any())
        self.assertFalse(((xs > 45) & (xs < 55)).any(), "갈래 사이 평균 위치에 표본이 생기면 안 됨")
        self.assertAlmostEqual(sum(p[2] for p in s), 1.0)


class TestExport(unittest.TestCase):
    def test_roundtrip(self):
        e = eng()
        r = e.update(0.0, {"t": 0.0, "x": 81.0, "z": 77.0, "muzzle_az": 0.0, "muzzle_sigma": 2.0}, None, (200.0, 40.0))
        msg = EX.encode(r, RC.load(), e.ctx.map_sha256)
        for k in ("schema", "seq", "t", "valid_until", "status", "map", "risk", "masks", "basis"):
            self.assertIn(k, msg)
        self.assertAlmostEqual(msg["valid_until"] - msg["t"], 1.5)
        d = EX.decode(EX.__dict__["json"].loads(EX.dumps(msg)))
        self.assertTrue(np.max(np.abs(d["risk"] - r.risk)) <= 0.5 / 255 + 1e-6)
        np.testing.assert_array_equal(d["occupied"], r.occupied)
        np.testing.assert_array_equal(d["hold"], r.hold)
        self.assertTrue(msg["map"]["sha256"].startswith("8c27d347"))


class TestSyntheticScenario(unittest.TestCase):
    def test_truth_avoids_obstacles_and_area(self):
        sc = SyntheticScenario(eng().ctx.occupied, duration_s=90.0)
        for tr in sc.truth:
            self.assertTrue(0 <= tr["x"] <= 100 and 0 <= tr["z"] <= 150)
            self.assertFalse(eng().ctx.occupied[int(tr["z"]), int(tr["x"])])


if __name__ == "__main__":
    unittest.main(verbosity=2)
