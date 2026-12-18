"""
E18 예측 반경(95%) 보정표 만들기 → calibration.json

EnemyTracker 가 내보내는 E18 의 radius95 가 실제로 95% 를 덮는지 dt(1~PATH_H 초)마다 확인하고,
덮지 못하면 그만큼 키우는 배율을 구함. EnemyTracker 는 이 파일이 있으면 공분산에 배율² 를 곱함
(→ radius95 가 배율만큼 커짐). 파일이 없으면 보정 없이 동작.

  python -m tank_autonomy.sense.tracking.enemy_predictor.calibrate --synthetic        # 가상 주행 데이터
  python -m tank_autonomy.sense.tracking.enemy_predictor.calibrate logs/run_...       # 수집 로그 (truth.csv)

순서
  1. 데이터를 앞 1/3 (보정용) / 뒤 2/3 (확인용) 으로 나눔
  2. 보정용 구간에서 INTERVAL 초마다 목격 → 목격 시각에 e18() 호출 → dt 초 뒤 실제 위치와 비교
  3. dt 별 배율 = (오차 / radius95) 의 95% 분위
  4. 확인용 구간에서 보정 전·후 95% 적중률을 출력 (보정 후 0.95 근처면 정상)
"""

from __future__ import annotations

import argparse
import json
import math
import os

import numpy as np

from tank_autonomy.sense.tracking.enemy_predictor.area import AREA
from tank_autonomy.sense.tracking.enemy_predictor.common_eval import (
    load_truth,
    split_calib_test,
    truth_at,
)
from tank_autonomy.sense.tracking.enemy_predictor.enemy_track import CALIB_FILE, EnemyTracker

INTERVAL_S = 10.0  # 목격 간격 (초). 장거리 시나리오 서버와 같음
N_OFFSETS = 5  # 첫 목격 시각을 0~INTERVAL_S 사이에서 몇 가지로 밀어 볼지
QUANTILE = 0.95


def collect(
    segs: dict, model: str, scale: dict | None, offsets: np.ndarray
) -> list[tuple[float, float, float]]:
    """(dt_s, 오차_m, radius95_m) 목록. scale 이 None 이면 보정 없이."""
    rec = []
    for seg in segs.values():
        ts = seg["sim_time"]
        for off in offsets:
            trk = EnemyTracker(model=model, calib_file=None, allow_truth=True)
            trk.cov_scale = dict(scale or {})
            tq = ts[0] + off
            while tq <= ts[-1]:
                i = min(int(np.searchsorted(ts, tq)), len(ts) - 1)
                t = float(ts[i])
                h = float(seg["enemy_heading"][i])
                trk.observe(
                    t,
                    float(seg["enemy_x"][i]),
                    float(seg["enemy_z"][i]),
                    None if math.isnan(h) else h,
                    source="truth",
                )
                msg = trk.e18(t_now=t)
                for p in msg["points"] or []:
                    tr = truth_at(seg, p["t"])
                    if tr is not None:
                        err_m = math.hypot(p["x"] - tr[0], p["z"] - tr[1])
                        rec.append((float(p["dt"]), err_m, float(p["radius95"])))
                tq += INTERVAL_S
    return rec


def fit_scale(rec: list[tuple[float, float, float]]) -> dict[float, float]:
    a = np.array(rec)
    out = {}
    for dt in sorted(set(a[:, 0])):
        r = a[a[:, 0] == dt]
        out[float(dt)] = round(float(np.quantile(r[:, 1] / np.maximum(r[:, 2], 1e-6), QUANTILE)), 4)
    return out


def coverage(rec: list[tuple[float, float, float]]) -> dict[float, tuple[float, float]]:
    """dt 별 (95% 적중률, 평균 반경)."""
    a = np.array(rec)
    return {
        float(dt): (
            float(np.mean(a[a[:, 0] == dt, 1] <= a[a[:, 0] == dt, 2])),
            float(a[a[:, 0] == dt, 2].mean()),
        )
        for dt in sorted(set(a[:, 0]))
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="?")
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--models", default="particle,kalman")
    ap.add_argument(
        "--out", default=None, help="저장 경로 (기본: enemy_track.py 옆 calibration.json)"
    )
    a = ap.parse_args()
    if a.synthetic:
        from tank_autonomy.sense.tracking.enemy_predictor import synth_enemy

        run = a.run or os.path.join("logs", "synthetic_calib")
        synth_enemy.save_truth(synth_enemy.make_segments(2, 30.0, AREA, seed=2), run)
    else:
        run = a.run
    calib, test = split_calib_test(load_truth(run))
    offsets = np.linspace(0, INTERVAL_S, N_OFFSETS, endpoint=False)

    out_path = a.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), CALIB_FILE)
    table = {}
    for model in a.models.split(","):
        scale = fit_scale(collect(calib, model, None, offsets))
        before = coverage(collect(test, model, None, offsets))
        after = coverage(collect(test, model, scale, offsets))
        table[model] = {f"{k:g}": v for k, v in scale.items()}
        print(f"[{model}] dt(초): 배율 | 확인용 적중률 보정 전 → 후 | 평균 반경(m) 전 → 후")
        for dt, k in scale.items():
            print(
                f"  {dt:4.0f}: {k:5.2f} | {before[dt][0]:.2f} → {after[dt][0]:.2f}"
                f" | {before[dt][1]:6.1f} → {after[dt][1]:6.1f}"
            )
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(table, f, ensure_ascii=False, indent=2)
    print("저장:", out_path)


if __name__ == "__main__":
    main()
