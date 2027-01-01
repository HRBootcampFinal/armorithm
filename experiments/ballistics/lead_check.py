"""리드 계산 오프라인 검증 (사격 세션 후속 요청 3번).

1) 수렴 스윕: 등속·선회 표적에서 거리·속도·방향(접근·이탈·횡단·비스듬)별로
   고정점 반복이 수렴하는지, 몇 번 만에 수렴하는지, |T'|(반복 사상의 기울기)가 얼마인지 본다.
   선회시간을 반복에 넣을 때(처음 겨냥)와 안 넣을 때(이미 따라감)를 나눈다.
2) 교전 시뮬레이션: drive_maneuvers.py로 기록한 실제 주행을 적으로 두고,
   0.534 s 틱마다 리드를 다시 계산해 포탑을 돌리고(방위 40°/s, 고각 5°/s), 허용각 안이면 쏜다.
   포탄이 히트박스(가로 반폭 1.85 m, 세로 반길이 2.07 m, 높이 0–1.2 m)를 지나는지로 명중을 판정한다.
   적 예측은 참값(oracle), hswa(/info 두 번), cv2(위치 두 점 차분)를 비교한다.

실행: uv run --with numpy python -m experiments.ballistics.lead_check > experiments/ballistics/data/lead_report.md
"""

import argparse
import glob
import math
import random
from pathlib import Path

import numpy as np

from experiments.ballistics.ballistics import CONST as C
from experiments.ballistics.ballistics import aim_at, barrel_direction, hull_rotation
from experiments.ballistics.lead import (
    AIM_HEIGHT,
    PITCH_RATE,
    TICK,
    YAW_RATE,
    Own,
    adiff,
    constant_velocity,
    hswa,
    plan_shot,
    predicted_miss,
    solve_lead,
)  # fmt: skip
from experiments.ballistics.predict_motion import load

DATA = Path(__file__).parent / "data"
GROUND = 8.0  # Simple Flat 지면 근처 아군·적 위치 높이 (m)
HALF_W, HALF_L, TOP = 1.85, 2.07, 1.2  # 히트박스 (results.md 히트박스 표)
RELOAD = 6.0


# ---------------- 1) 수렴 스윕 ----------------


def heading_for(aspect, los_deg):
    """표적 진행 방위. los_deg = 아군 -> 표적 방위"""
    return {
        "approach": los_deg + 180.0,
        "retreat": los_deg,
        "cross": los_deg + 90.0,
        "oblique": los_deg + 135.0,
    }[aspect]


def slope(own, tgt, L, include_slew, eps=0.01):
    """고정점에서 반복 사상 T(t)의 기울기 (수치 미분)"""
    from experiments.ballistics.lead import _step

    a = _step(L.t_hit - eps, own, tgt, 0.0, include_slew, C)
    b = _step(L.t_hit + eps, own, tgt, 0.0, include_slew, C)
    if a is None or b is None:
        return float("nan")
    return (b[0] - a[0]) / (2 * eps)


def sweep():
    print("## 1. 수렴 스윕 (등속·선회 표적)\n")
    print(
        "아군은 (0, 8, 0)에 서 있고 표적은 +z 방향(방위 0°) 거리 R에 있다. 겨냥점은 적 위치 위 0.6 m."
    )
    print(
        "- **추적 중**: 포탑이 이미 해를 따라가고 있다고 보고 선회시간을 반복에 넣지 않는다(발사 지연 0)."
    )
    print(
        "- **처음 겨냥**: 포탑이 지금 표적 위치(리드 없음)를 보고 있고, 선회시간(이상 선회시간 + 1.07 s)을 반복에 넣는다."
    )
    print(
        "- 칸: 반복 횟수(수렴 방식), |T'|. `B`는 고정점 반복이 30번 안에 안 돼 이분법으로 푼 것, `—`는 해 없음, `*`는 고각 한계 밖.\n"
    )
    Rs = (20, 30, 50, 80, 110, 130)
    rows = []
    for include_slew in (False, True):
        label = "처음 겨냥" if include_slew else "추적 중"
        for turn in (0.0, 20.0, 40.0):
            for sp in (5.0, 10.0, 19.5):
                for aspect in ("approach", "retreat", "cross", "oblique"):
                    cells = []
                    for R in Rs:
                        pos = (0.0, GROUND, float(R))
                        hd = heading_for(aspect, 0.0)
                        if turn == 0.0:
                            th = math.radians(hd)
                            tgt = constant_velocity(
                                pos, (sp * math.sin(th), 0.0, sp * math.cos(th))
                            )
                        else:
                            tgt = hswa(pos, sp, hd, turn)
                        p_now = tgt(0.0)
                        own = Own((0.0, GROUND, 0.0), 0.0, 0.0)
                        a0 = aim_at(p_now, own.pos)
                        if a0 is not None:
                            own.turret_az, own.turret_el = a0
                        L = solve_lead(own, tgt, include_slew=include_slew)
                        k = slope(own, tgt, L, include_slew) if L.method != "fail" else float("nan")
                        rows.append((label, turn, sp, aspect, R, L.method, L.iters, L.reason, k))
                        if L.method == "fail":
                            cells.append("—")
                        else:
                            tag = "B" if L.method == "bisect" else str(L.iters)
                            cells.append(
                                f"{tag}{'*' if L.reason == 'el_limit' else ''}, {abs(k):.2f}"
                            )
                    if sp == 5.0 and aspect == "approach":
                        print(f"### {label}, 선회율 {turn:.0f}°/s\n")
                        print("| 속도 | 방향 | " + " | ".join(f"{R} m" for R in Rs) + " |")
                        print("|---|---|" + "---|" * len(Rs))
                    print(f"| {sp} | {aspect} | " + " | ".join(cells) + " |")
                    if sp == 19.5 and aspect == "oblique":
                        print()
    # 요약
    print("### 요약\n")
    print(
        "| 경우 | 조건 수 | 고정점 수렴 | 이분법 | 해 없음 | 고각 한계 밖 | 반복 횟수 중앙 / 최대 | |T'| 최대 |"
    )
    print("|---|---|---|---|---|---|---|---|")
    for label in ("추적 중", "처음 겨냥"):
        r = [x for x in rows if x[0] == label]
        fx = [x for x in r if x[5] == "fixed"]
        it = [x[6] for x in fx]
        ks = [abs(x[8]) for x in r if x[5] != "fail" and not math.isnan(x[8])]
        print(f"| {label} | {len(r)} | {len(fx)} | {sum(x[5] == 'bisect' for x in r)} | {sum(x[5] == 'fail' for x in r)} | "
              f"{sum(x[7] == 'el_limit' for x in r)} | {int(np.median(it))} / {max(it)} | {max(ks):.2f} |")  # fmt: skip
    print()
    return rows


# ---------------- 2) 교전 시뮬레이션 ----------------


class Track:
    """기록된 주행 (참값). 시각은 기록의 time (s)"""

    def __init__(self, path):
        self.t, self.xz, self.sp, self.hd, _ = load(path)
        self.hd_un = np.degrees(np.unwrap(np.radians(self.hd)))

    def pos(self, t):
        return np.array(
            [np.interp(t, self.t, self.xz[:, 0]), GROUND, np.interp(t, self.t, self.xz[:, 1])]
        )

    def heading(self, t):
        return float(np.interp(t, self.t, self.hd_un)) % 360.0

    def obs_before(self, t):
        """시각 t까지 받은 /info 관측 번호 (마지막)"""
        return int(np.searchsorted(self.t, t, side="right")) - 1


def predictor(kind, tr: Track, now):
    """지금(now) 기준 t초 뒤 겨냥점 함수"""
    if kind == "oracle":
        return lambda t: tr.pos(now + t) + np.array([0.0, AIM_HEIGHT, 0.0])
    i = tr.obs_before(now)
    t1, t0 = tr.t[i], tr.t[i - 1]
    p1, p0 = tr.xz[i], tr.xz[i - 1]
    age = now - t1
    if kind == "cv2":
        v = (p1 - p0) / (t1 - t0)
        return lambda t: np.array(
            [p1[0] + v[0] * (age + t), GROUND + AIM_HEIGHT, p1[1] + v[1] * (age + t)]
        )
    if kind == "hswa":
        th = math.radians(tr.hd[i])
        d = p1 - p0
        rev = d[0] * math.sin(th) + d[1] * math.cos(th) < 0
        w = adiff(tr.hd[i], tr.hd[i - 1]) / (t1 - t0)
        acc = (tr.sp[i] - tr.sp[i - 1]) / (t1 - t0)
        f = hswa((p1[0], GROUND, p1[1]), min(tr.sp[i], 19.6), tr.hd[i], w, acc, rev)
        return lambda t: f(age + t)
    raise ValueError(kind)


def shell_hits(own_pos, az, el, tr: Track, now):
    """지금(now) 쏜 포탄이 히트박스를 지나는지. 반환: (명중, 겨냥점까지 최근접 거리 m, 그때 비행 시간)"""
    u = barrel_direction(az, el)
    m = np.asarray(own_pos) + hull_rotation(0.0) @ np.array([C.px, C.h, C.pz]) + C.d * u
    v = C.v0 * u
    hit, best, best_s = False, 1e9, None
    for s in np.arange(0.0, 4.0, 0.004):
        p = m + v * s + np.array([0.0, -0.5 * C.g * s * s, 0.0])
        ta = now + s + C.tau
        if ta > tr.t[-1] or p[1] < GROUND - 1.0:  # 기록 끝 또는 땅 아래
            break
        e = tr.pos(ta)
        rel = p - e
        h = math.radians(tr.heading(ta))
        lon = rel[0] * math.sin(h) + rel[2] * math.cos(h)
        lat = rel[0] * math.cos(h) - rel[2] * math.sin(h)
        if not hit and p[1] >= GROUND - 0.2:  # 땅에 닿기 전만 명중으로 침
            hit = abs(lat) <= HALF_W and abs(lon) <= HALF_L and 0.0 <= rel[1] <= TOP
        d = float(np.linalg.norm(rel - np.array([0.0, AIM_HEIGHT, 0.0])))
        if d < best:
            best, best_s = d, s
    return hit, best, best_s


def engage(
    tr: Track,
    t0,
    R,
    bearing,
    kind,
    fire_tol=0.5,
    t_limit=8.0,
    phase=0.0,
    trace=None,
    strategy="track",
):
    """t0에 아군을 적에서 거리 R, 방위 bearing 쪽에 두고, 포탑은 지금 적 위치를 보는 상태에서 교전.

    strategy "track": 매 틱 다음 틱에 쏠 해로 포탑을 돌린다 (선회시간을 반복에 안 넣음).
    strategy "intercept": 매 틱 lead.plan_shot으로 포탑이 제때 도착할 수 있는 가장 이른 틱의 해를 골라 그쪽으로 돌린다.
        시뮬레이션 포탑은 지연이 없으므로 제어 지연 0.

    반환 dict: fired, t_to_fire, hit, miss (포탄과 실제 겨냥점의 최근접 거리 m), flight, range
    """
    e0 = tr.pos(t0)
    b = math.radians(bearing)
    own_pos = e0 + np.array([R * math.sin(b), 0.0, R * math.cos(b)])
    own_pos[1] = GROUND
    a0 = aim_at(e0 + np.array([0, AIM_HEIGHT, 0]), own_pos)
    if a0 is None:
        return None
    own = Own(tuple(own_pos), *a0)
    now = t0 + phase
    while now < t0 + t_limit:
        tgt = predictor(kind, tr, now)
        L = solve_lead(own, tgt, latency=0.0, include_slew=False)
        last_reason = L.reason or ("fail" if L.method == "fail" else "")
        if trace is not None:
            trace.append(
                (round(now - t0, 2), L.method, L.reason, L.az, L.el, own.turret_az, own.turret_el)
            )
        if (
            L.ok and predicted_miss(own, tgt)[0] <= fire_tol
        ):  # 사격 판단: 지금 쏘면 예측 겨냥점을 fire_tol 안으로 지남
            rng = float(np.linalg.norm(L.point[[0, 2]] - own_pos[[0, 2]]))
            hit, miss, flight = shell_hits(own_pos, own.turret_az, own.turret_el, tr, now)
            return {
                "fired": True,
                "t_to_fire": now - t0,
                "hit": hit,
                "miss": miss,
                "flight": flight,
                "range": rng,
            }
        # 다음 틱의 해를 겨냥해 한 틱 동안 돌린다 (weight = 남은 각 / (속도 × 틱), 1로 자름)
        if strategy == "intercept":
            _, Ln = plan_shot(own, tgt)
            if Ln is None:
                Ln = solve_lead(own, tgt, latency=TICK, include_slew=False)
        else:
            Ln = solve_lead(own, tgt, latency=TICK, include_slew=False)
        cand = [x for x in (Ln, L) if x.az is not None]
        if not cand:  # 사정거리 밖: 지금 적 위치를 본다
            a = aim_at(tgt(0.0), own_pos)
            if a is None:
                now += TICK
                continue
            goal_az, goal_el = a
        else:
            goal_az, goal_el = cand[0].az, cand[0].el
        goal_el = min(max(goal_el, -5.0), 10.0)  # 평지: 보고 고각 = 차체 기준 고각
        daz = adiff(goal_az, own.turret_az)
        dl = goal_el - own.turret_el
        own.turret_az = (own.turret_az + math.copysign(min(abs(daz), YAW_RATE * TICK), daz)) % 360.0
        own.turret_el += math.copysign(min(abs(dl), PITCH_RATE * TICK), dl)
        now += TICK
        if now > tr.t[-1] - 5.0:
            return None
    return {"fired": False, "reason": f"timeout({last_reason})" if last_reason else "timeout"}


def campaign(files, kinds=("oracle", "hswa", "cv2"), Rs=(30, 60, 90, 120), step=6.0, seed=1):
    rnd = random.Random(seed)
    tracks = [Track(f) for f in files]
    starts = []
    for ti, tr in enumerate(tracks):
        for t0 in np.arange(tr.t[0] + 5.0, tr.t[-1] - 15.0, step):
            if tr.sp[tr.obs_before(t0)] > 1.0:  # 움직이는 적만
                starts.append((ti, float(t0), rnd.uniform(0, 360), rnd.uniform(0, TICK)))
    res = {}
    for kind in kinds:
        for R in Rs:
            out = []
            for ti, t0, bearing, phase in starts:
                pk, _, strat = kind.partition("+")
                r = engage(tracks[ti], t0, R, bearing, pk, phase=phase, strategy=strat or "track")
                if r is not None:
                    out.append(r)
            res[(kind, R)] = out
    return res, len(starts)


def report_campaign(res, n_starts, kinds, Rs):
    print("## 2. 교전 시뮬레이션 (기록된 주행을 적으로)\n")
    print(
        f"움직이는 적 {n_starts}개 시점마다 아군을 거리 R, 무작위 방향에 두고 교전을 시작한다. 포탑은 처음에 적의 지금 위치를 본다."
    )
    print(
        "0.534 s 틱마다 리드를 다시 풀고 다음 틱의 해로 포탑을 돌린다(방위 40°/s, 고각 5°/s, 포탑 각도는 정확히 안다고 둠)."
    )
    print(
        "`hswa+intercept`는 매 틱 `lead.plan_shot`으로 포탑이 제때 닿는 가장 이른 틱의 해를 골라 돌린다(나머지는 다음 틱의 해를 따라감)."
    )
    print(
        "지금 포신각으로 쏘면 예측 겨냥점을 0.5 m 안으로 지날 때 쏜다(`lead.predicted_miss`). 8 s 안에 못 쏘면 '못 쏨'이다."
    )
    print(
        "명중은 실제 주행(참값)에 대해 포탄이 히트박스를 지나는지로 판정한다. 못 쏜 이유의 괄호는 마지막 틱에 해가 막힌 사유다.\n"
    )
    print(
        "| 예측 | R | 교전 수 | 쏨 | 발사까지 중앙 (s) | 명중률 (쏜 것 중) | 명중률 (전체) | 겨냥점 최근접 중앙 / 90% (m) | 못 쏜 이유 |"
    )
    print("|---|---|---|---|---|---|---|---|---|")
    for kind in kinds:
        for R in Rs:
            out = res[(kind, R)]
            fired = [r for r in out if r["fired"]]
            hits = [r for r in fired if r["hit"]]
            miss = [r["miss"] for r in fired]
            why = {}
            for r in out:
                if not r["fired"]:
                    why[r["reason"]] = why.get(r["reason"], 0) + 1
            tf = np.median([r["t_to_fire"] for r in fired]) if fired else float("nan")
            mm = f"{np.median(miss):.2f} / {np.percentile(miss, 90):.2f}" if miss else "—"
            print(f"| {kind} | {R} m | {len(out)} | {len(fired)} | {tf:.2f} | {len(hits) / max(1, len(fired)):.0%} | {len(hits) / max(1, len(out)):.0%} | {mm} | "
                  f"{', '.join(f'{k} {v}' for k, v in why.items()) or '—'} |")  # fmt: skip
    print()


# ---------------- 3) 근거리 횡단 ----------------


class SynthTrack(Track):
    """등속 직선 주행 (x = x0 + v t, z = d). 관측은 0.5 s마다"""

    def __init__(self, d, v, x0=-60.0, T=30.0):
        self.t = np.arange(0.0, T, 0.5)
        self.xz = np.c_[x0 + v * self.t, np.full_like(self.t, d)]
        self.sp = np.full_like(self.t, v)
        self.hd = np.full_like(self.t, 90.0)
        self.hd_un = self.hd.copy()


def crossing(ds=(10, 15, 20, 30, 50), vs=(10.0, 19.5), kinds=("oracle", "hswa")):
    print("## 3. 근거리 횡단 (등속 직선 표적)\n")
    print(
        "아군은 원점, 적은 z = d 선을 +x로 지나간다. 적이 아군보다 15 m 앞(x = -15)일 때 교전을 시작하고, 포탑은 그때 적 위치를 본다."
    )
    print(
        "최대 시선 각속도는 가장 가까울 때 v/d다. 포탑 방위 선회는 40°/s다. 칸: 발사까지 시간(s) / 명중 여부 / 발사 때 적의 x (m, 음수면 다가오는 중).\n"
    )
    print("| 예측 | v (m/s) | " + " | ".join(f"d = {d} m" for d in ds) + " |")
    print("|---|---|" + "---|" * len(ds))
    for v in vs:
        print(
            f"| 최대 시선 각속도 | {v} | "
            + " | ".join(f"{math.degrees(v / d):.0f}°/s" for d in ds)
            + " |"
        )
    for kind in kinds:
        for v in vs:
            cells = []
            for d in ds:
                tr = SynthTrack(d, v)
                t0 = (45.0) / v  # x = -60 + v t0 = -15
                # 아군을 원점에 두려면 적 기준 방위·거리를 준다
                e0 = tr.pos(t0)
                R = float(math.hypot(e0[0], e0[2]))
                bearing = math.degrees(math.atan2(-e0[0], -e0[2]))
                r = engage(tr, t0, R, bearing, kind, t_limit=6.0)
                if r is None:
                    cells.append("—")
                elif not r["fired"]:
                    cells.append(f"못 쏨 ({r['reason']})")
                else:
                    x_fire = tr.pos(t0 + r["t_to_fire"])[0]
                    cells.append(
                        f"{r['t_to_fire']:.2f} / {'명중' if r['hit'] else '빗나감'} / {x_fire:+.0f}"
                    )
            print(f"| {kind} | {v} | " + " | ".join(cells) + " |")
    print()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-sweep", action="store_true")
    ap.add_argument("--step", type=float, default=6.0, help="교전 시작 시점 간격 (s)")
    a = ap.parse_args()
    files = sorted(glob.glob(str(DATA / "drive_2*.csv")))
    print("# 리드 계산 오프라인 검증\n")
    if not a.no_sweep:
        sweep()
    kinds, Rs = ("oracle", "hswa", "hswa+intercept", "cv2"), (30, 60, 90, 120)
    res, n = campaign(files, kinds, Rs, step=a.step)
    report_campaign(res, n, kinds, Rs)
    crossing()


if __name__ == "__main__":
    main()
