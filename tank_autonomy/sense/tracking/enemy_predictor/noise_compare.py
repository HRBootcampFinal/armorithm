"""
인식 오차를 넣었을 때 정지 가정 / 칼만 필터 / 파티클 필터 비교

  python noise_compare.py logs/run_YYYYmmdd_HHMMSS     # 수집 로그 (truth.csv)
  python noise_compare.py --synthetic                  # 가상 주행 30분
  python noise_compare.py logs/run_... --pos 5 --head 15 --flip 0.1   # 오차 조건 하나만

평가 방식은 common_eval.py 와 같음 (앞 1/3 보정용, 뒤 2/3 평가용, 10초마다 목격, 첫 목격 시각을 밀어 반복)
다른 점: 목격 위치·방향에 인위적인 인식 오차를 더해서 넣고, 정답은 오차 없는 실제 위치로 잼
  '기존'      = 모델에 인식 오차를 알려 주지 않음 (칼만 sigma_pos 0.5 m·방향 5°, 파티클 오차 0)
  '오차 반영' = 넣은 오차 크기를 모델에 알려 줌 (칼만: 관측 잡음 R, 파티클: sigma_pos·sigma_heading·heading_flip)
  정지 가정은 스스로 반경을 못 내므로 보정 구간 오차 95% 분위를 반경으로 씀
결과: <run>/noise_compare.csv
"""

import argparse
import csv
import math
import os

import numpy as np

from tank_autonomy.sense.tracking.enemy_predictor.area import AREA
from tank_autonomy.sense.tracking.enemy_predictor.common_eval import (
    load_truth,
    split_calib_test,
    truth_at,
)
from tank_autonomy.sense.tracking.enemy_predictor.eval_particle import fit_speed
from tank_autonomy.sense.tracking.enemy_predictor.kalman_predictor import EnemyKF
from tank_autonomy.sense.tracking.enemy_predictor.particle_predictor import ParticlePredictor
from tank_autonomy.sense.tracking.enemy_predictor.static_predictor import StaticPredictor

INTERVAL = 10.0
HORIZONS = [1, 5, 10]
CASES = [
    ("오차 없음", 0, 0, 0),
    ("위치 2m·방향 5°", 2, 5, 0),
    ("위치 5m·방향 15°", 5, 15, 0),
    ("위치 10m·방향 30°", 10, 30, 0),
    ("위치 5m·방향 15°·뒤집힘 10%", 5, 15, 0.1),
]


def noisy_obs(seg, i, sp, sh, fl, rng):
    x = float(seg["enemy_x"][i]) + (rng.normal(0, sp) if sp else 0.0)
    z = float(seg["enemy_z"][i]) + (rng.normal(0, sp) if sp else 0.0)
    h = seg["enemy_heading"][i]
    if np.isnan(h):
        return x, z, None
    h = float(h) + (rng.normal(0, sh) if sh else 0.0)
    if fl and rng.random() < fl:
        h += 180.0
    return x, z, h % 360.0


def replay(segs, make, feed, sp, sh, fl, offsets, seed=7):
    rng = np.random.default_rng(seed)  # 모든 모델이 같은 오차를 받도록 seed 고정
    rec = []
    for seg in segs.values():
        ts = seg["sim_time"]
        for off in offsets:
            m = make()
            tq = ts[0] + INTERVAL + off
            while tq <= ts[-1]:
                i = min(int(np.searchsorted(ts, tq)), len(ts) - 1)
                t = float(ts[i])
                x, z, h = noisy_obs(seg, i, sp, sh, fl, rng)
                feed(m, t, x, z, h)
                for p in m.predict(HORIZONS):
                    tr = truth_at(seg, p["t"])
                    if tr is not None:
                        rec.append(
                            (p["dt"], math.hypot(p["x"] - tr[0], p["z"] - tr[1]), p["radius95"])
                        )
                tq += INTERVAL
    return np.array(rec)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="?")
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--offsets", type=int, default=5, help="첫 목격 시각을 몇 가지로 밀어 볼지")
    ap.add_argument("--pos", type=float, help="위치 오차 (m) - 주면 이 조건 하나만")
    ap.add_argument("--head", type=float, default=0.0, help="방향 오차 (도)")
    ap.add_argument("--flip", type=float, default=0.0, help="방향 뒤집힘 비율 (0~1)")
    a = ap.parse_args()
    if a.synthetic:
        from tank_autonomy.sense.tracking.enemy_predictor import synth_enemy

        run = a.run or os.path.join("logs", "synthetic_test")
        synth_enemy.save_truth(synth_enemy.make_segments(1, 30.0, AREA, seed=2), run)
    elif a.run:
        run = a.run
    else:
        ap.error("run 폴더 또는 --synthetic 을 주세요")
    cases = (
        CASES
        if a.pos is None
        else [(f"위치 {a.pos:g}m·방향 {a.head:g}°·뒤집힘 {a.flip:g}", a.pos, a.head, a.flip)]
    )
    segs = load_truth(run)
    calib, test = split_calib_test(segs)
    prm = fit_speed(calib)
    offsets = np.linspace(0, INTERVAL, a.offsets, endpoint=False)

    def models(sp, sh, fl):
        out = []
        # 정지 가정: 같은 오차 조건의 보정 구간에서 반경표를 만듦
        rc = replay(
            calib,
            StaticPredictor,
            lambda m, t, x, z, h: m.update(t, x, z, h),
            sp,
            sh,
            fl,
            [0.0, 5.0],
        )
        table = {float(d): float(np.quantile(rc[rc[:, 0] == d, 1], 0.95)) for d in HORIZONS}
        out.append(
            (
                "정지 가정",
                lambda: StaticPredictor(radius_table=table),
                lambda m, t, x, z, h: m.update(t, x, z, h),
            )
        )
        out.append(("칼만 기존", EnemyKF, lambda m, t, x, z, h: m.update(t, x, z, h)))
        if sp or sh or fl:
            kp = {"sigma_pos": max(sp, 0.5), "sigma_heading": max(sh, 5.0)}
            out.append(
                (
                    "칼만 오차 반영",
                    lambda: EnemyKF(**kp),
                    lambda m, t, x, z, h: m.update(t, x, z, h),
                )
            )
        out.append(
            (
                "파티클 기존",
                lambda: ParticlePredictor(**prm),
                lambda m, t, x, z, h: m.update(t, x, z, h),
            )
        )
        if sp or sh or fl:
            out.append(
                (
                    "파티클 오차 반영",
                    lambda: ParticlePredictor(**prm),
                    lambda m, t, x, z, h: m.update(
                        t, x, z, h, sigma_pos=sp, sigma_heading=sh, heading_flip=fl
                    ),
                )
            )
        return out

    rows = []
    print(
        "형식: 평균 오차(m) / 95% 적중률 / 평균 95% 반경(m)  (반경 보정 없음, 정지 가정만 보정 반경)"
    )
    print(f"{'조건':<24}{'모델':<14}" + "".join(f"{f'{d}초 뒤':>22}" for d in HORIZONS))
    for name, sp, sh, fl in cases:
        for label, make, feed in models(sp, sh, fl):
            rec = replay(test, make, feed, sp, sh, fl, offsets)
            line = f"{name:<24}{label:<14}"
            for d in HORIZONS:
                r = rec[rec[:, 0] == d]
                me, cov, rad = r[:, 1].mean(), np.mean(r[:, 1] <= r[:, 2]), r[:, 2].mean()
                line += f"{me:10.1f} /{cov:5.2f} /{rad:5.1f}"
                rows.append(
                    {
                        "조건": name,
                        "위치오차_m": sp,
                        "방향오차_deg": sh,
                        "뒤집힘": fl,
                        "모델": label,
                        "dt": d,
                        "n": len(r),
                        "평균오차": round(me, 2),
                        "95%적중률": round(cov, 3),
                        "평균95%반경": round(rad, 2),
                    }
                )
            print(line)
    out = os.path.join(run, "noise_compare.csv")
    with open(out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("저장:", out)


if __name__ == "__main__":
    main()
