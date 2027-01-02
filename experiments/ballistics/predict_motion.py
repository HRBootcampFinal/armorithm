"""적 기동 예측 오차 (오프라인). drive_maneuvers.py로 기록한 실제 전차 주행을 적의 참값으로 쓴다.

관측: /info 주기(약 0.5 s) 위치. 관측 잡음 σ (m)를 더해 탐지 오차를 흉내 낼 수 있다.
모델
  hold   : 마지막 위치 그대로 (예측 안 함)
  cv2    : 등속, 마지막 두 점 차분
  cvN    : 등속, 마지막 N점 직선 회귀 (N=4: 1.5 s 창)
  ctrv   : 등속 선회, 속도·방위각·선회율을 마지막 3점에서 (방위는 이동 방향)
  hs     : 등속 직진, /info의 속도(enemySpeed)·차체 방위(enemyBodyX) 한 번으로
  hsw    : 등속 선회, hs + 마지막 두 관측의 차체 방위 차로 선회율
  hswa   : hsw + 마지막 두 관측의 속도 차로 가감속 (속도 0–VMAX로 자름)
예측 시간 H: 0.5, 1.0, 1.5, 2.0, 2.3 s. 오차 = 수평 거리 (m).

실행: python -m experiments.ballistics.predict_motion [drive_csv ...] [--noise 0,0.3,1.0]
"""

import argparse
import csv
import glob
import math
import random
from pathlib import Path

import numpy as np

DATA = Path(__file__).parent / "data"
HS = (0.5, 1.0, 1.5, 2.0, 2.3)


VMAX = 19.6  # m/s, weight 1 최고 속도 (E3)


def load(path):
    """시각순 관측. 반환: t, xz (n×2), sp (속도 m/s, 부호 없음), hd (차체 방위 °), seg"""
    with open(path, encoding="utf-8") as fh:
        rows = [r for r in csv.DictReader(fh) if r["x"]]
    rows.sort(key=lambda r: float(r["time"]))
    t, xz, sp, hd, seg = [], [], [], [], []
    for r in rows:
        tt = float(r["time"])
        if t and tt <= t[-1] + 1e-6:
            continue
        t.append(tt)
        xz.append((float(r["x"]), float(r["z"])))
        sp.append(float(r["speed"]))
        hd.append(float(r["body_x"]))
        seg.append(r["seg"])
    return np.array(t), np.array(xz), np.array(sp), np.array(hd), seg


def arc(p, speed, th, w, acc, h):
    """p에서 방위 th(rad, 0=+z 시계), 속도 speed, 선회율 w(rad/s), 가속 acc로 h초 적분 (0.05 s 단계)"""
    n = max(1, math.ceil(h / 0.05))
    dt = h / n
    x, z = p
    for _ in range(n):
        x += speed * math.sin(th) * dt
        z += speed * math.cos(th) * dt
        th += w * dt
        speed = min(VMAX, max(0.0, speed + acc * dt)) if acc else speed
    return np.array([x, z])


def truth(t, xz, tq):
    return np.array([np.interp(tq, t, xz[:, 0]), np.interp(tq, t, xz[:, 1])])


def predict(model, to, po, tq, so=None, ho=None):
    """to, po: 관측 시각·위치 (오래된 것부터, 마지막이 지금). so, ho: 관측 속도·차체 방위. tq: 예측할 시각"""
    h = tq - to[-1]
    if model in ("hs", "hsw", "hswa"):
        th = math.radians(ho[-1])
        d = po[-1] - po[-2]
        sign = -1.0 if d[0] * math.sin(th) + d[1] * math.cos(th) < 0 else 1.0  # 후진
        dt = to[-1] - to[-2]
        w = ((ho[-1] - ho[-2] + 180.0) % 360.0 - 180.0) / dt if model != "hs" else 0.0
        acc = (so[-1] - so[-2]) / dt if model == "hswa" else 0.0
        if sign < 0:  # 후진: 차체 방위 반대쪽으로 움직인다
            th += math.pi
        return arc(po[-1], so[-1], th, math.radians(w), acc, h)
    if model == "hold":
        return po[-1]
    if model == "cv2":
        v = (po[-1] - po[-2]) / (to[-1] - to[-2])
        return po[-1] + v * h
    if model.startswith("cv"):
        n = int(model[2:])
        tt, pp = to[-n:] - to[-1], po[-n:]
        A = np.c_[np.ones(n), tt]
        coef, *_ = np.linalg.lstsq(A, pp, rcond=None)
        return coef[0] + coef[1] * h
    if model == "ctrv":
        d1, d2 = po[-2] - po[-3], po[-1] - po[-2]
        dt1, dt2 = to[-2] - to[-3], to[-1] - to[-2]
        sp = np.linalg.norm(d2) / dt2
        th1, th2 = math.atan2(d1[0], d1[1]), math.atan2(d2[0], d2[1])
        w = ((th2 - th1 + math.pi) % (2 * math.pi) - math.pi) / (0.5 * (dt1 + dt2))
        if sp < 0.5 or abs(w) < 1e-3:
            return po[-1] + d2 / dt2 * h
        # 마지막 구간 가운데에서의 방위로 시작해 h + dt2/2 동안 원호
        th0, tt = th2, h + dt2 / 2
        p_mid = (po[-1] + po[-2]) / 2
        dx = sp / w * (-math.cos(th0 + w * tt) + math.cos(th0))
        dz = sp / w * (math.sin(th0 + w * tt) - math.sin(th0))
        return p_mid + np.array([dx, dz])
    raise ValueError(model)


def evaluate(files, models, noise, seed=0):
    rnd = random.Random(seed)
    err = {(m, s, h): [] for m in models for s in noise for h in HS}
    cls = {}
    for f in files:
        t, xz, sp, hd, seg = load(f)
        for s in noise:
            po_all = xz + np.array([[rnd.gauss(0, s), rnd.gauss(0, s)] for _ in range(len(t))])
            for i in range(4, len(t)):
                for h in HS:
                    tq = t[i] + h
                    if tq > t[-1]:
                        continue
                    tr = truth(t, xz, tq)
                    moving = np.linalg.norm(xz[i] - xz[i - 1]) / (t[i] - t[i - 1]) > 1.0
                    for m in models:
                        e = float(
                            np.linalg.norm(
                                predict(
                                    m, t[: i + 1], po_all[: i + 1], tq, sp[: i + 1], hd[: i + 1]
                                )
                                - tr
                            )
                        )
                        err[(m, s, h)].append(e)
                        if s == noise[0] and moving:
                            err.setdefault((m, "moving", h), []).append(e)
                        if s == noise[0]:
                            cls.setdefault((m, h, seg[i], moving), []).append(e)
    return err, cls


def q(v, p):
    return float(np.percentile(v, p)) if v else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="*")
    ap.add_argument("--noise", default="0,0.3,1.0")
    a = ap.parse_args()
    files = a.files or sorted(glob.glob(str(DATA / "drive_2*.csv")))
    noise = [float(v) for v in a.noise.split(",")]
    models = ["hold", "cv2", "cv3", "cv4", "ctrv", "hs", "hsw", "hswa"]
    obs = [load(f) for f in files]
    dt = np.concatenate([np.diff(o[0]) for o in obs])
    sp = np.concatenate(
        [np.linalg.norm(np.diff(o[1], axis=0), axis=1) / np.diff(o[0]) for o in obs]
    )  # 위치 차분 (첫 /info의 속도 값이 튈 때가 있음)
    print(
        f"# 적 기동 예측 오차\n\n파일 {len(files)}개, 관측 {sum(len(o[0]) for o in obs)}개 ({dt.sum() / 60:.1f}분), "
        f"관측 간격 중앙 {np.median(dt):.3f} s, 속도 최대 {sp.max():.1f} m/s\n"
    )
    err, cls = evaluate(files, models, noise)
    n_mv = len(err[(models[0], "moving", HS[0])])
    print(f"## 움직이는 표적만 (잡음 {noise[0]} m, 지금 속도 > 1 m/s, {n_mv}개 시점)\n")
    print(
        "수평 오차 m, 평균 / 90%, 괄호는 오차 < 0.6 m / < 1.8 m 비율. 0.6 m는 탄도 합격 기준(정면 반폭의 1/3), 1.8 m는 정면 차체 반폭이다.\n"
    )
    print("| 모델 | " + " | ".join(f"{h} s" for h in HS) + " |")
    print("|---|" + "---|" * len(HS))
    for m in models:
        cells = []
        for h in HS:
            v = np.array(err[(m, "moving", h)])
            cells.append(
                f"{v.mean():.2f} / {q(list(v), 90):.2f} ({np.mean(v < 0.6):.0%} / {np.mean(v < 1.8):.0%})"
            )
        print(f"| {m} | " + " | ".join(cells) + " |")
    print()
    for s in noise:
        print(f"## 정지 포함 전체, 관측 잡음 σ = {s} m (수평 오차 m, 평균 / 90% / 최대)\n")
        print("| 모델 | " + " | ".join(f"{h} s" for h in HS) + " |")
        print("|---|" + "---|" * len(HS))
        for m in models:
            cells = [
                f"{np.mean(err[(m, s, h)]):.2f} / {q(err[(m, s, h)], 90):.2f} / {max(err[(m, s, h)]):.2f}"
                for h in HS
            ]
            print(f"| {m} | " + " | ".join(cells) + " |")
        print()
    s0 = noise[0]
    print(f"## 명중 기준 안 비율, 정지 포함 전체 (잡음 {s0} m, 오차 < 0.6 m / < 1.8 m)\n")
    print("| 모델 | " + " | ".join(f"{h} s" for h in HS) + " |")
    print("|---|" + "---|" * len(HS))
    for m in models:
        cells = [
            f"{np.mean(np.array(err[(m, s0, h)]) < 0.6):.0%} / {np.mean(np.array(err[(m, s0, h)]) < 1.8):.0%}"
            for h in HS
        ]
        print(f"| {m} | " + " | ".join(cells) + " |")
    print()
    print("## 기동 종류별 (잡음 0, 움직이는 중, 평균 / 90%)\n")
    segs = sorted({k[2] for k in cls})
    for h in (1.0, 2.0):
        print(f"### H = {h} s\n\n| 모델 | " + " | ".join(segs) + " |\n|---|" + "---|" * len(segs))
        for m in models:
            cells = [
                f"{np.mean(cls.get((m, h, g, True), [np.nan])):.2f} / {q(cls.get((m, h, g, True), []), 90):.2f}"
                for g in segs
            ]
            print(f"| {m} | " + " | ".join(cells) + " |")
        print()


if __name__ == "__main__":
    main()
