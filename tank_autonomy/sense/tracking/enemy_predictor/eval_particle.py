"""
파티클 필터 예측 평가

  python eval_particle.py logs/run_YYYYmmdd_HHMMSS
  python eval_particle.py logs/run_... --no-fit     # 속력 v_mean, v_sd 를 기본값 그대로
속력 평균·표준편차는 보정용 구간(각 구간 앞 1/3)의 실제 이동 속력으로 맞춤 (평가 구간은 안 봄)
결과: run 폴더에 eval_particle_summary.csv, eval_particle_records.csv
"""

import argparse

import numpy as np

from tank_autonomy.sense.tracking.enemy_predictor.common_eval import evaluate_model
from tank_autonomy.sense.tracking.enemy_predictor.particle_predictor import ParticlePredictor

KEY, LABEL = "particle", "파티클 필터"


def fit_speed(calib):
    """보정 구간에서 1초 간격 이동 속력 → 움직이는 구간(> 2 m/s)의 중앙값, 표준편차."""
    vs = []
    for s in calib.values():
        t, x, z = s["sim_time"], s["enemy_x"], s["enemy_z"]
        tg = np.arange(t[0], t[-1] - 1, 1.0)
        if len(tg) < 3:
            continue
        xg, zg = np.interp(tg, t, x), np.interp(tg, t, z)
        vs.append(np.hypot(np.diff(xg), np.diff(zg)) / 1.0)
    v = np.concatenate(vs) if vs else np.array([])
    v = v[v > 2.0]
    if len(v) < 20:
        return {}
    return {"v_mean": float(np.median(v)), "v_sd": float(max(np.std(v), 0.5))}


def run(run_dir, fit=True, quiet=False):
    def make_for_test(calib, rec_c):
        prm = fit_speed(calib) if fit else {}
        if prm and not quiet:
            print(
                f"보정 구간에서 맞춘 속력: v_mean={prm['v_mean']:.1f} m/s, v_sd={prm['v_sd']:.1f}"
            )
        return lambda: ParticlePredictor(**prm)

    return evaluate_model(
        run_dir,
        KEY,
        LABEL,
        lambda: ParticlePredictor(),
        make_for_test if fit else None,
        quiet=quiet,
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("run", help="logs/run_... 폴더 (truth.csv)")
    ap.add_argument("--no-fit", action="store_true")
    a = ap.parse_args()
    run(a.run, fit=not a.no_fit)
