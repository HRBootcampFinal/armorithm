"""
인식 오차 시험: 정답 경로에 인위적인 인식 오차를 넣어, 오차를 '모르는' 파티클 필터(기존)와
'아는' 파티클 필터(sigma_pos 등을 넘김)를 비교.

  python noise_test.py logs/run_...         # 수집 로그
  python noise_test.py --synthetic           # 가상 주행 데이터 (30분)
결과: <run>/noise_test.csv, 화면 표

보는 것: 오차가 커져도 '아는' 모델의 95% 적중률이 0.95 근처로 유지되는지 (반경 보정 없이 모델 반경 그대로)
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
from tank_autonomy.sense.tracking.enemy_predictor.particle_predictor import ParticlePredictor

INTERVAL = 10.0
HORIZONS = [1, 5, 10]
# (이름, 위치 오차 m, 방향 오차 °, 뒤집힘 비율)
CASES = [
    ("오차 없음", 0, 0, 0),
    ("위치 2m·방향 5°", 2, 5, 0),
    ("위치 5m·방향 15°", 5, 15, 0),
    ("위치 10m·방향 30°", 10, 30, 0),
    ("위치 5m·방향 15°·뒤집힘 10%", 5, 15, 0.1),
]


def run_case(segs, prm, sp, sh, fl, aware, offsets, seed=7):
    rng = np.random.default_rng(seed)
    rec = []
    for seg in segs.values():
        ts = seg["sim_time"]
        for off in offsets:
            m = ParticlePredictor(**prm)
            tq = ts[0] + INTERVAL + off
            while tq <= ts[-1]:
                i = min(int(np.searchsorted(ts, tq)), len(ts) - 1)
                t = float(ts[i])
                x = float(seg["enemy_x"][i]) + (rng.normal(0, sp) if sp else 0.0)
                z = float(seg["enemy_z"][i]) + (rng.normal(0, sp) if sp else 0.0)
                h = float(seg["enemy_heading"][i])
                if math.isnan(h):  # 실제 로그에는 방향이 빈 행이 있음 → 방향 없이 위치만으로 갱신
                    h = None
                else:
                    h += rng.normal(0, sh) if sh else 0.0
                    if fl and rng.random() < fl:
                        h += 180.0
                    h %= 360.0
                if aware:
                    m.update(t, x, z, h, sigma_pos=sp, sigma_heading=sh, heading_flip=fl)
                else:
                    m.update(t, x, z, h)
                for p in m.predict(HORIZONS):
                    tr = truth_at(seg, p["t"])
                    if tr is not None:
                        rec.append(
                            (p["dt"], math.hypot(p["x"] - tr[0], p["z"] - tr[1]), p["radius95"])
                        )
                tq += INTERVAL
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="?")
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument(
        "--offsets", type=int, default=5, help="첫 목격 시각을 몇 가지로 밀어 볼지 (0~9초 중)"
    )
    a = ap.parse_args()
    if a.synthetic:
        from tank_autonomy.sense.tracking.enemy_predictor import synth_enemy

        run = a.run or os.path.join("logs", "synthetic_test")
        synth_enemy.save_truth(synth_enemy.make_segments(1, 30.0, AREA, seed=2), run)
    else:
        run = a.run
    segs = load_truth(run)
    calib, test = split_calib_test(segs)
    prm = fit_speed(calib)
    offsets = np.linspace(0, INTERVAL, a.offsets, endpoint=False)
    rows = []
    print(f"{'조건':<26}{'모델':<10}" + "".join(f"{f'{d}초 오차/적중/반경':>22}" for d in HORIZONS))
    for name, sp, sh, fl in CASES:
        for aware in [False, True] if (sp or sh or fl) else [True]:
            rec = np.array(run_case(test, prm, sp, sh, fl, aware, offsets))
            label = "오차 반영" if aware else "기존"
            line = f"{name:<26}{label:<10}"
            for d in HORIZONS:
                r = rec[rec[:, 0] == d]
                me, cov, rad = r[:, 1].mean(), np.mean(r[:, 1] <= r[:, 2]), r[:, 2].mean()
                line += f"{me:10.1f}{cov:6.2f}{rad:6.1f}"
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
    out = os.path.join(run, "noise_test.csv")
    with open(out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("저장:", out)


if __name__ == "__main__":
    main()
