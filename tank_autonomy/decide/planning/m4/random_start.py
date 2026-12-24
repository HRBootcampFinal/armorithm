# ============================================================
# 셀45-1: tank_autonomy/decide/planning/m4/random_start.py  (M4-6: 두 전차의 시작 자리를 무작위로)
#  - 실행: python -m tank_autonomy.decide.planning.m4.random_start [번호] [첫 이름] [개수]     예: 4 16 5 -> R16 ~ R20
#    data/maps/m4_random.json 에 더함 (같은 이름은 바뀜), 그림은 logs/M4/m4_6_random_R11.png. 번호(seed)를 바꾸면 다른 배치
#  - 셀45-2: R1 ~ R10 은 적이 먼저 도착해 서 있을 때 만남 (실제 R1). 사용자 요구는 '적도 움직이다가 나타남'
#    -> 적이 출발하는 때도 무작위(trigger_m)로 하고, 만날 때 아직 달리는 중인 배치만 씀 (moving)
#  - 셀45-3: R11 은 실제로는 불리하지 않았음 (적 포신이 148° 반대쪽. 예상 자리에서만 '우리가 경사 때문에 못 겨눔' 이라 불리로 분류)
#    -> R16 부터는 A, B 처럼 적 포신을 우리가 나타날 쪽에 미리 두고(aim_at_us), 만나는 자리가 달라져도 불리한지 검사 (surely)
#  - 사용자 요구: 두 전차는 200 m 넘게 떨어져 시작하고, 150 m 안에서 만남
#  - 무작위: 우리 시작 자리, 적 시작 자리, 적이 달려갈 곳. 우리 목적지는 Finish 그대로, 둘이 동시에 출발
#  - 거르는 것은 '시험이 되는가' 만
#      두 자리가 물·경사·장애물이 아님 / 적이 달리는 직선에 장애물·물·급경사가 없음
#      달리다가 실제로 만남: 150 m 안, 앞쪽(화면 안) / 만난 순간 불리함 (유리한 상황은 아직 안 만듦)
#    '잘 피할 수 있는가' 는 보지 않음: 성공할 배치만 고르지 않으려고
# ============================================================
import json
import math
import sys
from collections import Counter

import numpy as np

from tank_autonomy.decide.planning.common.water import is_water
from tank_autonomy.decide.planning.m4 import aim
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import obstacles as ob
from tank_autonomy.decide.planning.m4 import scenario as sn
from tank_autonomy.decide.planning.m4 import sight as si

APART = 200.0  # 시작할 때 두 전차 사이 (m, 사용자 요구)
EDGE = 15.0  # 맵 가장자리에서 (m)
TO_FINISH = 120.0  # 우리 시작 자리 ~ Finish (m): 너무 가까우면 만나기 전에 도착
RUN = (40.0, 200.0)  # 적이 달리는 거리 (m)
TRIES = 4000  # 우리 시작 자리 하나마다 적을 뽑아 보는 횟수
LAGS = (0.2, 0.6, 1.0, 1.6, 2.4)  # 적 출발이 이만큼 늦거나 빨라도 모두 조건을 지켜야 함 (초)
MOVING = 5.0  # 만날 때 적의 남은 거리 (m): 이보다 짧으면 거의 선 것
PLAYS = 150  # 그중 실제로 돌려 보는 횟수


def flat(p, S, boxes):
    """전차를 놓을 수 있는 자리인가"""
    return (
        not is_water(*p)
        and d.clearance(p, boxes) >= sn.SPOT_ROOM
        and max(S.T.slope_along(*p, a) for a in range(0, 360, 15)) <= sn.TILT
    )


def meet(sc, tl, S):
    """모든 지연(LAGS)에서 만나고 불리하면 (만난 정보, ''), 아니면 (None, 이유)"""
    mid = None
    lags = sn.LAGS if sc.get("moving") else LAGS
    for lag in sorted(lags, key=lambda v: abs(v - 1.0)):  # 가운데부터: 안 되는 배치를 빨리 거름
        r = sn.play(sc, tl, S, lag)
        if r is None:
            return None, "못 만남"
        if sc.get("moving") and (r["moved"] < 3.0 or math.dist(r["enemy"], sc["goal"]) < MOVING):
            return None, "적이 서 있을 때 만남"
        if r["dist"] < sn.MIN_DIST:
            return None, "너무 가까이서 만남"
        if r["off"] > sn.MAX_OFF or not r["keep"]:
            return None, "화면 밖이거나 바로 가려짐"
        h = float(tl.heading[int(np.argmin(np.abs(tl.t - r["t"])))])
        j = aim.judge(S.T, r["us"], (h, 0.0), r["enemy"], sc["gun"])
        if not j["unfavorable"] and (
            sc.get("aimed") or not sc.get("moving")
        ):  # moving 인데 aimed 가 아니면 아직 포신을 안 정한 것
            return None, "불리하지 않음"
        if lag == 1.0:
            mid = dict(r, t_enemy=j["t_best"], t_ours=j["t_ours"])
    return mid, ""


SHIFT = 0.6  # 만나는 때가 이만큼(초) 빨라지거나 늦어져도 (우리 자리로 약 ±11 m)
SURE = 0.05  # 불리 판정(aim.TIE)까지 남길 여유 (초)


def surely(sc, tl, S, R):
    """만나는 자리가 조금 달라져도 불리한가: 적은 늘 우리를 겨눌 수 있고, 좌우만 봐도 우리가 TIE 넘게 빠르지 않음
    (우리가 경사 때문에 못 겨누는 것은 안 믿음: 몇 m 만 달라져도 바뀜)"""
    yaw, _ = sc["gun"]
    for r in R:
        for s in (-SHIFT, 0.0, SHIFT):
            k = min(len(tl.t) - 1, max(0, int(np.argmin(np.abs(tl.t - r["t"] - s)))))
            us, en = tuple(tl.xy[k]), r["enemy"]
            az = aim.bearing(en, us)
            lo, hi = S.T.pitch_limits(*en, az)
            if not lo + 0.5 <= S.T.need_pitch(en, us) <= hi - 0.5:
                return False
            ours = abs(d.adiff(aim.bearing(us, en), float(tl.heading[k]))) / aim.YAW_RATE
            if abs(d.adiff(az, yaw)) / aim.YAW_RATE >= ours + aim.TIE - SURE:
                return False
    return True


def aim_at_us(sc, tl, S):
    """적 포신을 우리가 나타날 자리 근처에 미리 둔 배치 (남은 시간 LEADS 중 큰 것부터) / 확실히 불리하게 안 되면 None"""
    R = [sn.play(sc, tl, S, lag) for lag in sn.LAGS]
    us, en = R[1]["us"], R[1]["enemy"]
    az, want = aim.bearing(en, us), S.T.need_pitch(en, us)
    side = 1 if d.adiff(aim.bearing(sc["spot"], sc["goal"]), az) >= 0 else -1
    for lead in sn.LEADS:
        yaw = round((az + side * lead * aim.YAW_RATE) % 360, 1)
        lo, hi = S.T.pitch_limits(
            *sc["spot"], yaw
        )  # 준비할 때 시작 자리에서 그 각도로 서 있어야 함
        out = dict(
            sc,
            aimed=True,
            gun=[yaw, round(min(hi - sn.PITCH_ROOM, max(lo + sn.PITCH_ROOM, want)), 1)],
        )
        if surely(out, tl, S, R):
            return out
    return None


def one(seed):
    """번호 하나 -> 배치 하나 (못 찾으면 None), 걸러진 이유"""
    rng, S, boxes, why = np.random.default_rng(seed), si.Sight(), ob.load_boxes()[0], Counter()
    P = d.load_places()["finish"]

    def spot():
        return tuple(round(float(v), 1) for v in rng.uniform(EDGE, 300 - EDGE, 2))

    while True:
        us = spot()
        if math.dist(us, (P["x"], P["z"])) >= TO_FINISH and flat(us, S, boxes):
            break
    try:
        tl = sn.Timeline(
            route=d.make_route("short", start=us, boxes=boxes), heading=0.0
        )  # 시뮬레이터는 북쪽을 보고 시작
    except (ValueError, AssertionError):
        return seed, None, Counter({"우리 경로 없음": 1})
    plays = 0
    for _ in range(TRIES):
        en, a, run = spot(), rng.uniform(0, 2 * math.pi), rng.uniform(*RUN)
        goal = (round(en[0] + run * math.sin(a), 1), round(en[1] + run * math.cos(a), 1))
        if math.dist(us, en) < APART or not (
            EDGE <= goal[0] <= 300 - EDGE and EDGE <= goal[1] <= 300 - EDGE
        ):
            continue
        if not flat(en, S, boxes) or not sn.path_ok(en, goal, boxes, S.T):
            continue
        yaw = aim.bearing(en, goal)
        lo, hi = (
            f(v)
            for f, v in zip(
                (lambda v: v + sn.PITCH_ROOM, lambda v: v - sn.PITCH_ROOM),
                S.T.pitch_limits(*en, yaw),
            )
        )
        sc = {
            "kind": "R",
            "start": list(us),
            "spot": list(en),
            "goal": list(goal),
            "moving": True,
            "trigger_m": round(float(rng.uniform(0, 0.6 * tl.length)), 1),
            "gun": [round(yaw, 1), round(min(hi, max(lo, 0.0)), 1)],
        }
        if not sn.steady(sc, S.T, boxes):
            why["적 길이 가파름"] += 1
            continue
        plays += 1
        r, no = meet(sc, tl, S)
        if r is not None:
            sc = aim_at_us(sc, tl, S)
            r, no = (None, "확실히 불리하지 않음") if sc is None else meet(sc, tl, S)
        if r is not None:
            sc["expect"] = {
                "apart": round(math.dist(us, en)),
                "t": round(r["t"], 1),
                "dist": round(r["dist"]),
                "off": round(r["off"]),
                "hidden_by": r["why"] or "없음 (150 m 밖)",
                "t_enemy": round(r["t_enemy"], 2),
                "t_ours": None if math.isinf(r["t_ours"]) else round(r["t_ours"], 2),
                "us": [round(v, 1) for v in r["us"]],
                "enemy": [round(v, 1) for v in r["enemy"]],
            }
            return seed, sc, why
        why[no] += 1
        if plays >= PLAYS:
            break
    return seed, None, why


def make(seeds, workers=4):
    from concurrent.futures import ProcessPoolExecutor

    with ProcessPoolExecutor(workers) as ex:
        return list(ex.map(one, seeds))


def plot(scs, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Ellipse, Rectangle

    plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False})
    n = math.ceil(len(scs) / 5)
    fig, axes = plt.subplots(n, 5, figsize=(22, 4.7 * n), dpi=90, squeeze=False)
    g = np.arange(0.5, 300, 2.0)
    W = np.array([[bool(is_water(x, z)) for x in g] for z in g])
    P, boxes = d.load_places(), ob.load_boxes()[0]
    for ax in axes.flat[len(scs) :]:
        ax.axis("off")
    for ax, (name, sc) in zip(axes.flat, scs.items()):
        ax.imshow(
            np.ma.masked_where(~W, W),
            origin="lower",
            extent=(0, 300, 0, 300),
            cmap="Blues",
            vmin=0,
            vmax=2.5,
        )
        for o in boxes:
            ax.add_patch(
                Rectangle((o.x_min, o.z_min), o.x_max - o.x_min, o.z_max - o.z_min, color="#4b5563")
            )
        for c in P["checkpoints"]:
            ax.add_patch(
                Ellipse((c["x"], c["z"]), c["w"], c["h"], fill=False, ec="#ea580c", lw=1.3)
            )
            ax.text(
                c["x"],
                c["z"],
                str(c["id"]),
                color="#ea580c",
                ha="center",
                va="center",
                fontsize=9,
                weight="bold",
            )
        ax.plot(
            *d.make_route("short", start=tuple(sc["start"]), boxes=boxes).pts.T,
            color="#1d4ed8",
            lw=1,
            ls="--",
        )
        ax.plot(*zip(sc["spot"], sc["goal"]), color="#dc2626", lw=1, ls="--")
        e = sc["expect"]
        ax.plot(*sc["start"], "s", color="#1d4ed8", ms=8)
        ax.plot(*sc["spot"], "o", color="#dc2626", ms=8)
        ax.plot(*zip(e["us"], e["enemy"]), color="black", lw=1.2, ls=":")
        ax.plot(*e["us"], "s", mfc="white", mec="#1d4ed8", ms=7)
        ax.plot(*e["enemy"], "o", mfc="white", mec="#dc2626", ms=7)
        ax.text(
            P["finish"]["x"], P["finish"]["z"], "Finish", color="#1d4ed8", ha="center", fontsize=9
        )
        ax.set(
            xlim=(0, 300),
            ylim=(0, 300),
            aspect="equal",
            title=f"{name}: 시작 {e['apart']} m → {e['t']:.0f}초 뒤 {e['dist']} m 에서 만남",
        )
    fig.suptitle(
        "M4-6 무작위 시작  (파란 네모 = 우리 시작, 빨간 동그라미 = 적 시작, 속이 빈 것 = 예상으로 만나는 자리)",
        fontsize=15,
    )
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path)
    plt.close(fig)


if __name__ == "__main__":
    base, first, want = (int(v) for v in (sys.argv[1:] + ["1", "11", "5"][len(sys.argv) - 1 :]))
    out, seeds, why = {}, iter(range(base * 1000, base * 1000 + 1000)), Counter()
    while len(out) < want:
        for s, sc, w in make([next(seeds) for _ in range(12)]):
            why += w
            if sc is not None and len(out) < want:
                name = f"R{first + len(out)}"
                out[name] = dict(sc, seed=s)
                e = sc["expect"]
                print(
                    f"{name:3s} 우리 {sc['start']} / 적 {sc['spot']} -> {sc['goal']} / 시작 거리 {e['apart']} m / 약 {e['t']:.0f}초 뒤 {e['dist']} m 에서 만남",
                    flush=True,
                )
    old = json.loads(sn.RANDOM.read_text(encoding="utf-8")) if sn.RANDOM.exists() else {}
    sn.RANDOM.write_text(json.dumps({**old, **out}, ensure_ascii=False, indent=1), encoding="utf-8")
    png = ob.MAPS.parents[1] / "logs" / "M4" / f"m4_6_random_R{first}.png"
    plot(out, png)
    print(f"걸러진 이유: {dict(why)}\n저장: {sn.RANDOM}\n그림: {png}")
