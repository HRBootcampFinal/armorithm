"""
세 예측 모델(정지 가정 / 감쇠속도 KF / 파티클 필터) 공통 평가 도구

평가 방식 (tank_v2/evaluate.py 의 replay 와 같음)
  1) truth.csv (0.5초마다 적 실제 위치) 를 읽음
  2) 각 구간의 앞 1/3 시간 = 보정용, 뒤 2/3 = 평가용 (세 모델 모두 같은 구간에서 평가)
  3) 정답 경로에서 10초마다 목격을 뽑아 모델에 넣고, 목격마다 dt 초 뒤 예측을 실제 위치와 비교
     첫 목격 시각을 0~9초 밀어 가며 반복해 표본 수를 늘림
  4) 보정용 구간 결과로 dt 별 반경 배율을 정해 '95% 적중'이 되도록 맞춘 반경도 함께 계산

지표
  mean_err / median_err / p90_err : 예측 위치 ~ 실제 위치 거리 (m)
  coverage95, mean_radius95       : 모델이 낸 95% 반경 안에 실제 위치가 든 비율, 그 반경 평균
  cal_coverage95, cal_radius95    : 보정한 반경으로 다시 잰 적중률·반경 평균
                                    (적중률을 맞춘 뒤 반경이 좁을수록 좋은 모델)
"""

import csv
import math
import os
import time

import numpy as np

HORIZONS = [1, 2, 3, 5, 7, 10, 15, 20, 30]
SHOW = [1, 5, 10]
INTERVAL = 10.0
FALL_Y = 3.0  # 적 높이가 이보다 낮으면 맵 밖으로 떨어진 것 (평지 y ≈ 8.6)


# ----------------------------------------------------------------------------- 데이터
def load_truth(run):
    path = os.path.join(run, "truth.csv")
    with open(path, encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    cols = ["sim_time", "enemy_x", "enemy_z", "enemy_heading", "enemy_speed"]
    data, fallen = {}, set()
    for r in rows:
        try:  # 적이 맵 밖으로 떨어진 뒤(높이 y < FALL_Y)는 그 구간 끝까지 버림
            seg0 = int(float(r.get("segment") or 1))
            if seg0 in fallen or (
                r.get("enemy_y") not in (None, "") and float(r["enemy_y"]) < FALL_Y
            ):
                if seg0 not in fallen:
                    print(
                        f"[주의] 구간 {seg0}: t={r['sim_time']}s 부터 적 높이가 비정상 (y={r['enemy_y']}) → 이후 데이터 제외"
                    )
                fallen.add(seg0)
                continue
        except ValueError:
            pass
        try:
            seg = int(float(r.get("segment") or 1))
            vals = [float(r[c]) if r.get(c) not in (None, "") else np.nan for c in cols]
        except ValueError:
            continue
        if np.isnan(vals[0]) or np.isnan(vals[1]) or np.isnan(vals[2]):
            continue
        data.setdefault(seg, []).append(vals)
    from tank_autonomy.sense.tracking.enemy_predictor.area import AREA

    segs = {}
    for s, v in data.items():
        a = np.array(v)
        a = a[np.argsort(a[:, 0])]
        # 시작 직후 적이 범위 밖에서 들어오는 동안은 제외 (처음으로 범위 안에 들어온 시점부터)
        inside = (
            (a[:, 1] >= AREA[0])
            & (a[:, 1] <= AREA[1])
            & (a[:, 2] >= AREA[2])
            & (a[:, 2] <= AREA[3])
        )
        if inside.any() and not inside[0]:
            k = int(np.argmax(inside))
            print(f"[주의] 구간 {s}: 시작 후 {a[k, 0] - a[0, 0]:.0f}초 동안 적이 범위 밖 → 제외")
            a = a[k:]
        segs[s] = {c: a[:, i] for i, c in enumerate(cols)}
    return segs


def split_calib_test(segs, calib_frac=1 / 3):
    calib, test = {}, {}
    for k, s in segs.items():
        ts = s["sim_time"]
        if len(ts) < 20:
            continue
        cut = ts[0] + (ts[-1] - ts[0]) * calib_frac
        m = ts <= cut
        calib[k] = {c: v[m] for c, v in s.items()}
        test[k] = {c: v[~m] for c, v in s.items()}
    return calib, test


def truth_at(seg, tq):
    ts = seg["sim_time"]
    if tq < ts[0] or tq > ts[-1]:
        return None
    return float(np.interp(tq, ts, seg["enemy_x"])), float(np.interp(tq, ts, seg["enemy_z"]))


# ----------------------------------------------------------------------------- 재현
def replay(make_model, segs, interval=INTERVAL, offsets=None, horizons=HORIZONS, keep_trace=False):
    """반환: records (dict 목록), 목격당 계산시간 ms, traces {seg: [(obs, preds)]} (offset 0 만)"""
    offsets = np.arange(0.0, interval, 1.0) if offsets is None else offsets
    records, traces, n_obs, cpu = [], {}, 0, 0.0
    for sk, seg in segs.items():
        ts = seg["sim_time"]
        for off in offsets:
            m = make_model()
            tq = ts[0] + interval + off
            while tq <= ts[-1]:
                i = min(int(np.searchsorted(ts, tq)), len(ts) - 1)
                t, x, z = float(ts[i]), float(seg["enemy_x"][i]), float(seg["enemy_z"][i])
                h = seg["enemy_heading"][i]
                c0 = time.perf_counter()
                m.update(t, x, z, None if np.isnan(h) else float(h))
                preds = m.predict(horizons)
                cpu += time.perf_counter() - c0
                n_obs += 1
                for p in preds:
                    tr = truth_at(seg, p["t"])
                    if tr is None:
                        continue
                    records.append(
                        {
                            "segment": sk,
                            "offset": float(off),
                            "obs_t": t,
                            "obs_x": x,
                            "obs_z": z,
                            "dt": p["dt"],
                            "pred_x": p["x"],
                            "pred_z": p["z"],
                            "true_x": tr[0],
                            "true_z": tr[1],
                            "err": math.hypot(p["x"] - tr[0], p["z"] - tr[1]),
                            "radius95": p["radius95"],
                            "static_err": math.hypot(x - tr[0], z - tr[1]),
                        }
                    )
                if keep_trace and off == offsets[0]:
                    traces.setdefault(sk, []).append(
                        ((t, x, z), [{k: v for k, v in p.items() if k != "samples"} for p in preds])
                    )
                tq += interval
    return records, 1000 * cpu / max(n_obs, 1), traces


# ----------------------------------------------------------------------------- 반경 보정
def fit_radius_scale(records, q=0.95):
    """dt 별 반경 보정: 반경이 있으면 배율(오차/반경 의 95% 분위), 반경이 0 이면 오차 95% 분위 자체."""
    out = {}
    for dt in sorted({r["dt"] for r in records}):
        e = np.array([r["err"] for r in records if r["dt"] == dt])
        rad = np.array([r["radius95"] for r in records if r["dt"] == dt])
        if np.all(rad <= 1e-9):
            out[dt] = ("abs", float(np.quantile(e, q)))
        else:
            out[dt] = ("mul", float(np.quantile(e / np.maximum(rad, 1e-6), q)))
    return out


def apply_scale(radius, dt, scale):
    mode, v = scale[dt]
    return v if mode == "abs" else radius * v


# ----------------------------------------------------------------------------- 요약·저장
def summarize(model, records, scale, ms):
    rows = []
    for dt in sorted({r["dt"] for r in records}):
        rr = [r for r in records if r["dt"] == dt]
        e = np.array([r["err"] for r in rr])
        rad = np.array([r["radius95"] for r in rr])
        radc = np.array([apply_scale(r["radius95"], dt, scale) for r in rr])
        rows.append(
            {
                "model": model,
                "dt": dt,
                "n": len(rr),
                "mean_err": e.mean(),
                "median_err": float(np.median(e)),
                "p90_err": float(np.percentile(e, 90)),
                "coverage95": float(np.mean(e <= rad)),
                "mean_radius95": rad.mean(),
                "cal_coverage95": float(np.mean(e <= radc)),
                "cal_radius95": radc.mean(),
                "static_mean_err": float(np.mean([r["static_err"] for r in rr])),
                "ms_per_obs": ms,
            }
        )
    return rows


def print_table(rows, show=None):
    print(f"\n== {rows[0]['model']} (목격 1회당 {rows[0]['ms_per_obs']:.1f} ms) ==")
    print(
        f"{'dt':>4} {'표본':>5} {'평균오차':>7} {'중앙':>6} {'90%':>6} {'95%적중':>7} {'평균반경':>7} | {'보정적중':>7} {'보정반경':>7}"
    )
    for r in rows:
        if show and r["dt"] not in show:
            continue
        print(
            f"{r['dt']:4.0f} {r['n']:5d} {r['mean_err']:7.1f} {r['median_err']:6.1f} {r['p90_err']:6.1f}"
            f" {r['coverage95']:7.2f} {r['mean_radius95']:7.1f} | {r['cal_coverage95']:7.2f} {r['cal_radius95']:7.1f}"
        )


def write_csv(path, rows):
    if not rows:
        return
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})


def evaluate_model(run, key, label, make_for_calib, make_for_test=None, quiet=False):
    """한 모델 평가 전체 흐름. 결과: run/eval_<key>_summary.csv, run/eval_<key>_records.csv
    make_for_calib : 보정 구간용 모델 생성 함수
    make_for_test  : (선택) 보정 결과를 받아 평가용 생성 함수를 돌려주는 함수 f(calib_segs, calib_records)
    """
    segs = load_truth(run)
    calib, test = split_calib_test(segs)
    rec_c, _, _ = replay(make_for_calib, calib, offsets=[0.0, 5.0])
    make = make_for_test(calib, rec_c) if make_for_test else make_for_calib
    if make_for_test:  # 모델이 보정 데이터를 써서 바뀌었으면 보정 결과도 다시
        rec_c, _, _ = replay(make, calib, offsets=[0.0, 5.0])
    scale = fit_radius_scale(rec_c)
    rec, ms, traces = replay(make, test, keep_trace=True)
    rows = summarize(label, rec, scale, ms)
    write_csv(os.path.join(run, f"eval_{key}_summary.csv"), rows)
    write_csv(os.path.join(run, f"eval_{key}_records.csv"), rec)
    if not quiet:
        n_min = sum((s["sim_time"][-1] - s["sim_time"][0]) for s in test.values()) / 60
        print(f"평가 구간 {len(test)}개, 총 {n_min:.1f}분 (보정용 앞 1/3 제외)")
        print_table(rows, SHOW)
        print(f"저장: {os.path.join(run, f'eval_{key}_summary.csv')}")
    return {
        "key": key,
        "label": label,
        "rows": rows,
        "records": rec,
        "traces": traces,
        "scale": scale,
        "test": test,
    }
