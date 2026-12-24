# ============================================================
# 셀43-9: tank_autonomy/decide/planning/m4/scenario.py  (적 등장 시나리오를 찾고 검사)
#  - 시나리오 = 적이 숨어 있는 자리(spot), 달려 나올 목표(goal), 우리가 경로 몇 m 를 갔을 때 적이 출발하는지(trigger_m)
#  - A: 장애물 뒤에서 나옴 (발견 직전에 시선을 막던 게 장애물)  /  B: 언덕 밑에서 나옴 (막던 게 지형)
#  - 조건 (사용자 요구): 발견 전에는 한 번도 안 보임 / 발견 순간 150 m 안 / 우리 주행 방향(앞쪽)에서 나옴
#  - 셀44-11: 발견 = 우리 화면에 포탑이 보임 (sight.detect). 드러난 순간부터 WATCH 초 동안 계속 화면 안이어야 함
#  - 셀44-15 (M4-5): 일부러 '불리한 상황' 으로 놓음
#      gun = 적 포신 (좌우, 위아래). 달리는 방향과 상관없이, 우리가 나타날 자리를 미리 거의 겨누고 있음
#      조건: 세 지연 모두 T적 + GAP <= T우리 (aim.judge) / 고른 진지로 가는 동안 노출이 EXPOSE 초 이하 (with_gun, refuge)
#  - 적이 출발하기까지의 통신 지연은 정확히 모름 -> LAGS 세 가지 모두에서 조건을 지키는 시나리오만 씀
# ============================================================
import json
import math
import os
from pathlib import Path

import numpy as np

from tank_autonomy.decide.planning.common.water import is_water
from tank_autonomy.decide.planning.m4 import aim
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import obstacles as ob
from tank_autonomy.decide.planning.m4 import sight as si

PATH = Path(
    os.environ.get("M4_SCENARIOS") or ob.MAPS / "m4_scenarios.json"
)  # 환경변수: 시험용 다른 시나리오 파일
RANDOM = Path(
    os.environ.get("M4_RANDOM") or ob.MAPS / "m4_random.json"
)  # 무작위 시작 배치 (이름 R1, R2, ...)
ACCEL = 2.4
LAGS = (0.5, 1.0, 1.6)  # trigger 를 지난 뒤 적이 실제로 움직이기까지 (초)
DT = 0.1
MIN_DIST, MAX_DIST = 40.0, 145.0  # 요구는 150 m 안
GLIMPSE = 3  # 이만큼(x DT 초) 이어서 보여야 발견. 셀44-10: A2 는 0.1초 스치는 틈이 있는데 실제 실행에서는 발견 안 됨
WATCH = 1.3  # 드러난 뒤 이 시간 동안 화면 안에 있어야 함 (초, 판단에 두 틱 필요)
MAX_OFF = 20.5  # 그동안 정면에서 벗어난 각의 최대 (화면 ±24° 에서 여유 3.5°)


class Timeline:
    """우리 전차의 (시각 -> 위치, 진행 방향, 경로 진행 m). M4-3 모의 주행에서 뽑음"""

    def __init__(self, route_name="mid", route=None, heading=320):
        r = d.simulate(route_name, heading=heading, route=route, delay=d.LAG_REAL)
        assert r["arrived"]
        xy = r["traj"][:: round(DT / (d.TICK / d.SUB))]
        step = len(r["traj"]) / len(xy) * d.TICK / d.SUB
        t = np.arange(len(xy)) * step
        self.t = np.arange(0, t[-1], DT)
        self.xy = np.c_[np.interp(self.t, t, xy[:, 0]), np.interp(self.t, t, xy[:, 1])]
        g = np.gradient(self.xy, axis=0)
        self.heading = np.degrees(np.arctan2(g[:, 0], g[:, 1]))
        R = r["route"]
        near = [int(np.argmin(np.hypot(R.pts[:, 0] - x, R.pts[:, 1] - z))) for x, z in self.xy]
        self.s = np.maximum.accumulate(R.s[near])
        self.length = R.length


def enemy_at(sc, t_since_go):
    """적이 출발한 지 t초 뒤 위치 (목표까지 직선, 가속 ACCEL)"""
    a, b = np.array(sc["spot"], float), np.array(sc["goal"], float)
    L = float(np.hypot(*(b - a)))
    t, t_max = (
        max(t_since_go, 0.0),
        d.V_MAX / ACCEL,
    )  # 최고 속도까지만 빨라짐 (셀45-1: 멀리서 오는 적)
    move = min(L, 0.5 * ACCEL * min(t, t_max) ** 2 + d.V_MAX * max(0.0, t - t_max))
    p = a + (b - a) * move / L
    return (float(p[0]), float(p[1]))


def play(sc, tl, S, lag):
    """한 번 돌려 봄 -> 발견 정보 dict / 끝까지 발견 못 하면 None"""
    k_trig = int(np.searchsorted(tl.s, sc["trigger_m"]))
    t_go = tl.t[min(k_trig, len(tl.t) - 1)] + lag
    prev = None
    for k in range(len(tl.t)):
        us = tuple(tl.xy[k])
        en = enemy_at(sc, tl.t[k] - t_go)
        if S.exposed(us, en) and all(
            S.exposed(tuple(tl.xy[j]), enemy_at(sc, tl.t[j] - t_go))
            for j in range(k + 1, min(k + GLIMPSE, len(tl.t)))
        ):
            off, keep = 0.0, True
            for j in range(k, min(k + round(WATCH / DT) + 1, len(tl.t))):
                u, n = tl.xy[j], enemy_at(sc, tl.t[j] - t_go)
                off = max(
                    off,
                    abs(
                        (math.degrees(math.atan2(n[0] - u[0], n[1] - u[1])) - tl.heading[j] + 180)
                        % 360
                        - 180
                    ),
                )
                keep = keep and S.exposed(tuple(u), n)
            why = S.why_hidden(*prev) if prev else "처음부터 보임"
            return {
                "t": float(tl.t[k]),
                "us": us,
                "enemy": en,
                "dist": math.dist(us, en),
                "off": float(off),
                "keep": keep,
                "why": why,
                "progress": float(tl.s[k] / tl.length),
                "moved": math.dist(en, sc["spot"]),
            }
        if not S.mutual(us, en):
            prev = (us, en)
    return None


def check(sc, tl, S):
    """세 지연 모두에서 조건을 지키면 (True, 가운데 지연의 발견 정보), 아니면 (False, 이유)"""
    mid = None
    for lag in LAGS:
        r = play(sc, tl, S, lag)
        if r is None:
            return False, "발견 안 됨"
        if r["moved"] < 3.0:
            return False, "적이 나오기 전에 보임"
        if not MIN_DIST <= r["dist"] <= MAX_DIST:
            return False, f"거리 {r['dist']:.0f} m"
        if r["off"] > MAX_OFF:
            return False, f"방향 {r['off']:.0f}°"
        if not r["keep"]:
            return False, "보이다가 바로 가려짐"
        want = {"A": "장애물", "B": "지형"}[sc["kind"]]
        if r["why"] != want:
            return False, f"막던 것: {r['why']}"
        if lag == LAGS[1]:
            mid = r
    return True, mid


TILT = 8.0  # 적이 처음 서는 자리의 경사 (°): 가파르면 미끄러지고, 포신 위아래가 막힘 (실제 A1: 20° 에서 출발 못 함)
CLIMB = 12.0  # 적이 달리는 길의 오르막·내리막 (°)
PITCH_ROOM = 1.5  # 처음 포신 위아래는 한계에서 이만큼 안쪽 (지형 계산 오차)
GAP = 0.15  # 적이 이만큼은 먼저 겨눠야 '불리' (초)
EXPOSE = 6.0  # 진지로 피하는 동안 적에게 보이는 시간 (초, 미리 달려 본 값)


LEADS = (
    1.0,
    0.5,
    0.25,
)  # 셀44-21: 0.0 을 뺌 (실제 A5: 처음부터 거의 다 겨눈 적은 너무 유리함). 적 포신이 우리를 겨누기까지 남은 시간 (초 x 40°). 불리 조건을 지키는 것 중 큰 값
APART = 25.0  # 고른 시나리오끼리 이만큼은 다른 자리 (m)


SPOT_ROOM = 9.0  # 숨은 자리 ~ 장애물 (m): 포신 길이 5.2 + 준비하며 밀리는 거리. 셀44-18: 실제 A3 는 벽에서 4.5 m 라 포탑을 돌리다 벽에 걸림


def steady(sc, T, boxes=None):
    """적이 실제로 서 있고 달릴 수 있는 자리인가 (경사, 포탑을 돌릴 자리)"""
    (x, z), (gx, gz) = sc["spot"], sc["goal"]
    if d.clearance((x, z), boxes or ob.load_boxes()[0]) < SPOT_ROOM:
        return False
    h = aim.bearing((x, z), (gx, gz))
    n = int(math.dist((x, z), (gx, gz)) / 2) + 2
    return (
        max(T.slope_along(x, z, a) for a in range(0, 360, 15)) <= TILT
        and max(
            abs(T.slope_along(x + (gx - x) * f, z + (gz - z) * f, h)) for f in np.linspace(0, 1, n)
        )
        <= CLIMB
    )


def with_gun(sc, tl, S):
    """LEADS 중 큰 것부터 -> 불리한 시나리오 또는 None"""
    return next((g for g in (_with_gun(sc, tl, S, x) for x in LEADS) if g), None)


def _with_gun(sc, tl, S, lead):
    """적 포신을 '우리가 나타날 자리'에 맞춘 시나리오 -> 세 지연 모두 불리하면 돌려줌, 아니면 None"""
    T, R = S.T, [play(sc, tl, S, lag) for lag in LAGS]
    if any(r is None for r in R) or not steady(sc, T):
        return None
    us, en = R[1]["us"], R[1]["enemy"]
    lo, hi = T.pitch_limits(*en, aim.bearing(en, us))
    side = (
        1 if d.adiff(aim.bearing(sc["spot"], sc["goal"]), aim.bearing(en, us)) >= 0 else -1
    )  # 달리던 방향 쪽에서 돌아옴
    out = dict(
        sc,
        gun=[
            round((aim.bearing(en, us) + side * lead * aim.YAW_RATE) % 360, 1),
            round(min(hi, max(lo, T.need_pitch(en, us))), 1),
        ],
    )
    lo, hi = T.pitch_limits(
        *sc["spot"], out["gun"][0]
    )  # 준비할 때는 숨은 자리에서 그 각도로 서 있어야 함
    if not lo + PITCH_ROOM <= out["gun"][1] <= hi - PITCH_ROOM:
        return None
    worst = None
    for r in R:
        h = float(tl.heading[int(np.argmin(np.abs(tl.t - r["t"])))])
        # 우리 포신은 차체 앞: 위아래는 0° (명령을 안 보낸 값) 와 경사만큼 들린 값 중 빨리 겨누는 쪽
        j = [
            aim.judge(T, r["us"], (h, p), r["enemy"], out["gun"])
            for p in (0.0, T.slope_along(*r["us"], h))
        ]
        te, tu = j[0]["t_enemy"], min(x["t_ours"] for x in j)
        if math.isinf(te) or not te + GAP <= tu:
            return None
        if worst is None or tu - te < worst[0] or (tu - te == worst[0] and te > worst[1][0]):
            worst = (tu - te, (te, tu))
    out["expect"] = {
        **sc.get("expect", {}),
        "t_enemy": round(worst[1][0], 2),
        "t_ours": None if math.isinf(worst[1][1]) else round(worst[1][1], 2),
    }
    return out


def refuge(sc, tl, S, E):
    """발견 순간 진지로 피하면: 고른 길의 Result (evade.Evader E)"""
    from tank_autonomy.decide.planning.m4.perception import Observation

    r = play(sc, tl, S, LAGS[1])
    k = int(np.argmin(np.abs(tl.t - r["t"])))
    v = float(np.hypot(*(tl.xy[k] - tl.xy[max(0, k - 3)])) / (3 * DT))
    body = aim.bearing(sc["spot"], sc["goal"])
    out = E.plan(
        {
            "pos": r["us"],
            "heading": float(tl.heading[k]),
            "speed": v,
            "last": ("W", v / d.V_MAX, "", 0.0),
        },
        Observation(*r["enemy"], *sc["gun"], body),
    )
    return out["best"]


def path_ok(a, b, boxes, T):
    n = int(math.dist(a, b) / 1.0) + 2
    prev = None
    for f in np.linspace(0, 1, n):
        p = (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
        if (
            not (8 <= p[0] <= 292 and 8 <= p[1] <= 292)
            or is_water(*p)
            or d.clearance(p, boxes) < 3.0
        ):
            return False
        h = T.height(*p)
        if (
            prev is not None and abs(h - prev) > 0.45
        ):  # 1 m 에 45 cm 넘게 변함 = 전차가 오르기 가파름
            return False
        prev = h
    return True


def search(kind, want=6, seed=1, tries=400_000, tl=None, S=None):
    tl, S = tl or Timeline(), S or si.Sight()
    boxes = ob.load_boxes()[0]
    rng = np.random.default_rng(seed)
    lo, hi = np.searchsorted(tl.s, [0.15 * tl.length, 0.85 * tl.length])
    found = []
    need = {"A": "장애물", "B": "지형"}[kind]
    for _ in range(tries):
        if len(found) >= want:
            break
        k = int(rng.integers(lo, hi))
        us = tuple(tl.xy[k])
        ang = math.radians(tl.heading[k] + rng.uniform(-20, 20))
        dist = rng.uniform(55, 125)
        g = (us[0] + dist * math.sin(ang), us[1] + dist * math.cos(ang))  # 발견될 때 적이 있을 자리
        if not (10 <= g[0] <= 290 and 10 <= g[1] <= 290) or is_water(*g) or not S.clear(us, g):
            continue
        a2 = rng.uniform(0, 2 * math.pi)
        back = rng.uniform(7, 28)
        spot = (round(g[0] - back * math.sin(a2), 1), round(g[1] - back * math.cos(a2), 1))
        if S.why_hidden(us, spot) != need:
            continue
        goal = (round(g[0] + 12 * math.sin(a2), 1), round(g[1] + 12 * math.cos(a2), 1))
        if not path_ok(spot, goal, boxes, S.T):
            continue
        if any(math.dist(spot, f["spot"]) < 30 for f in found):
            continue
        tau = math.sqrt(2 * back / ACCEL)
        t_trig = tl.t[k] - LAGS[1] - tau
        if t_trig < 0.5:
            continue
        sc = {
            "kind": kind,
            "spot": list(spot),
            "goal": list(goal),
            "trigger_m": round(float(np.interp(t_trig, tl.t, tl.s)), 1),
        }
        ok, info = check(sc, tl, S)
        if ok:
            found.append(
                {
                    **sc,
                    "expect": {
                        "progress": round(info["progress"], 2),
                        "dist": round(info["dist"]),
                        "off": round(info["off"]),
                    },
                }
            )
    return found


def load():
    return json.loads(PATH.read_text(encoding="utf-8"))


def load_all():
    """고정 시나리오(A, B) + 무작위 시작 배치(R, 셀45-1: tank_autonomy/decide/planning/m4/random_start.py)"""
    return {**load(), **(json.loads(RANDOM.read_text(encoding="utf-8")) if RANDOM.exists() else {})}


def _many(a):
    """씨앗 하나 -> 조건을 지키는 시나리오들 + (찾은 수, 불리한 수)"""
    from tank_autonomy.decide.planning.m4 import evade as ev

    kind, seed, expose = a
    tl, S = Timeline(), si.Sight()
    E = ev.Evader(S)
    E.warm()
    found = search(kind, want=6, seed=seed, tries=40_000, tl=tl, S=S)
    guns = [g for g in (with_gun(f, tl, S) for f in found) if g]
    out = []
    for g in guns:
        b = refuge(g, tl, S, E)
        if b is not None and b.drives_ok and b.end_hidden and b.exposed_s <= expose:
            g["expect"].update(
                cp=b.cp, exposed_s=round(b.exposed_s, 1), refuge_s=round(b.t_arrive, 1)
            )
            out.append(g)
    return kind, seed, out, len(found), len(guns)


def make(seeds, expose=EXPOSE, workers=12):
    from concurrent.futures import ProcessPoolExecutor

    with ProcessPoolExecutor(workers) as ex:
        return list(ex.map(_many, [(k, s, expose) for k in "AB" for s in seeds]))


if __name__ == "__main__":
    rs, out = make(range(1, 25)), {}
    for kind in "AB":
        pool, pick = (
            sorted(
                (g for k, _, gs, *_ in rs if k == kind for g in gs),
                key=lambda g: g["expect"]["exposed_s"],
            ),
            [],
        )
        for g in pool:  # 노출이 짧은 것부터, 서로 다른 자리에서
            if len(pick) < 6 and all(
                math.dist(g["spot"], p["spot"]) + abs(g["trigger_m"] - p["trigger_m"]) >= APART
                for p in pick
            ):
                pick.append(g)
        for n, g in enumerate(sorted(pick, key=lambda g: g["trigger_m"]), 1):
            out[f"{kind}{n}"] = g
            print(
                f"{kind}{n}",
                [float(v) for v in (*g["spot"], *g["goal"])],
                g["trigger_m"],
                "포신",
                g["gun"],
                g["expect"],
            )
    PATH.write_text(json.dumps(out, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    print(f"저장: {PATH}  ({len(out)}개)")
