# ============================================================
# 셀47-4: experiments/planning/m5/sim_enemy_m5.py  (M5-2 확인: 적 복사본을 시뮬레이터 없이 가상 시계로 몰아 봄)
#  - 팀원 적 코드 복사본(experiments/planning/m5/enemy_m5)의 far_move + 포탑 명령을 그대로 부르고, 움직임만 간단한 물리로 흉내
#      전진 속도 = 19.3 x W 세기 (M4 실측), 회전 = TURN_RATE x A/D 세기 (가정), 포탑은 명령 방향으로 40°/s
#      제자리 보정(D 키·E 키 확인)은 건너뜀 (d_sign = +1, e_sign = +1 로 둠)
#  - 확인하는 것
#      1) hide_pass 가 실제로 가림 길을 지나가나, 몇 초 걸리나
#      2) 그동안 우리 최단경로 위 자리(벽이 없으면 길이 잘 보이는 곳)에서 적 포탑이 연속 몇 초 안 보이나
#      3) 적이 장애물 상자(차체 반 폭 2 m 넓힘)에 막혀 못 나아간 시간, 영역 밖으로 나간 시간
#         모의에서도 상자 안으로는 못 들어감 (2026-12-22: 처음엔 통과시켜서 실제 시뮬레이터의 벽 끼임을 못 잡았음)
#  - 실행: python -m experiments.planning.m5.sim_enemy_m5 [판 수=3] [판마다 초=600]
#  - 결과: 터미널 + logs/M5/m5_2_enemy_sim.png
# ============================================================
import math
import os
import sys
import tempfile
import time as _real_time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
for p in (str(ROOT), str(ROOT / "experiments" / "planning" / "m5" / "enemy_m5")):
    if p not in sys.path:
        sys.path.insert(0, p)
os.environ["TANK_SCENARIO"] = "far"

from tank_autonomy.decide.planning.m5 import prefabs as pf
from tank_autonomy.decide.planning.m5 import world as w
from tank_autonomy.decide.planning.m5.sight import Sight, load_objects

DT = 0.1  # 가상 틱 (초)
TURN_RATE = 45.0  # A/D 세기 1.0 일 때 차체 회전 (°/s, 가정)
TURRET_RATE = 40.0  # 포탑 좌우 (°/s, 셀37 실측)
HALF_W = 2.0
FIG = ROOT / "logs" / "M5" / "m5_2_enemy_sim.png"


class Clock:
    """팀원 코드의 time.time() 을 가상 시계로 바꿈"""

    def __init__(self):
        self.t = 1_000_000.0

    def time(self):
        return self.t

    def __getattr__(self, k):
        return getattr(_real_time, k)


def load_es(clock):
    old = os.getcwd()
    os.chdir(tempfile.mkdtemp())  # 팀원 코드가 만드는 기록 폴더(logs/far_*)를 임시 폴더로
    try:
        import enemy_scenarios as es
    finally:
        os.chdir(old)
    es.time = clock
    return es


def run(es, clock, seed, secs, viewers, S, boxes):
    import random

    random.seed(seed)
    es.S.__init__()
    es.S.drv = es.Driver()
    es.S.next_hide = None  # hide_pass 시간표도 처음부터 (enemy_m5_run 의 /init 과 같게)
    drv = es.S.drv
    drv.d_sign, es.S.e_sign, es.S.turret_world_mode = 1, 1, True
    x, z = w.ENEMY_START
    head, tur = 45.0, 45.0
    es.S.enemy_body, es.S.enemy_turret_raw = head, tur
    track, passes = [], []
    blocked = 0.0
    cur = None
    for i in range(int(secs / DT)):
        now = clock.t
        drv.add(now, x, z)
        es.S.enemy_body, es.S.enemy_turret_raw = head, tur
        cmd = es.enemy_policy(now)
        ws, ad, qe = cmd["moveWS"], cmd["moveAD"], cmd["turretQE"]
        v = 19.3 * ws["weight"] * {"W": 1, "S": -1}.get(ws["command"], 0)
        r = TURN_RATE * ad["weight"] * {"D": 1, "A": -1}.get(ad["command"], 0)
        head = (head + r * DT) % 360
        nx_, nz_ = (
            x + v * DT * math.sin(math.radians(head)),
            z + v * DT * math.cos(math.radians(head)),
        )
        if (
            any(
                bx.x_min - HALF_W < nx_ < bx.x_max + HALF_W
                and bx.z_min - HALF_W < nz_ < bx.z_max + HALF_W
                for bx in boxes
            )
            and v != 0
        ):
            blocked += DT  # 집·바위에 막힘: 못 나아감 (차체 반 폭 2 m)
        else:
            x, z = nx_, nz_
        tur = (
            tur + TURRET_RATE * qe["weight"] * {"E": 1, "Q": -1}.get(qe["command"], 0) * DT
        ) % 360
        c = es.S.ctrl
        b = c["behavior"] if c else "-"
        track.append((now, x, z, head, tur, b))
        if b == "hide_pass" and c.get("stage") == 1 and cur is None:
            cur = {"t_in": now, "i_in": len(track) - 1}
        if cur is not None and (b != "hide_pass" or c.get("stage") != 1):
            cur.update(t_out=now, i_out=len(track) - 1)
            passes.append(cur)
            cur = None
        clock.t += DT
    T = np.array([(t, x, z, h, u) for t, x, z, h, u, _ in track])
    hit = blocked
    out = sum(not w.in_area(px, pz) for _, px, pz, *_ in track) * DT
    res = []
    for ps in passes:
        seg = track[max(0, ps["i_in"] - 60) : ps["i_out"] + 60 : 2]  # 들어가기 6초 전 ~ 나온 뒤 6초
        hid = []
        for us in viewers:
            best = run_ = 0
            for _, px, pz, *_ in seg:
                run_ = 0 if S.exposed(us, (px, pz)) else run_ + 1
                best = max(best, run_)
            hid.append(best * 2 * DT)
        res.append((ps["t_out"] - ps["t_in"], hid))
    kinds = {}
    for *_, b in track:
        kinds[b] = kinds.get(b, 0) + DT
    return T, res, hit, out, kinds


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 3
    secs = float(sys.argv[2]) if len(sys.argv) > 2 else 600.0
    clock = Clock()
    es = load_es(clock)
    objs = load_objects(w.MAP_NAME)
    S = Sight(objs)
    boxes = [pf.box(o) for o in objs]  # 나무도 막음 (적이 나무도 피하게 바꿈, 2026-12-22)
    from experiments.planning.m5.make_m5_map import lane_open, resample, straight_route

    def is_wall(o):
        b = pf.box(o)
        return any(
            math.dist(((b.x_min + b.x_max) / 2, (b.z_min + b.z_max) / 2), q) < 1.0
            for q in w.HIDE_WALL
        )

    bare = Sight([o for o in objs if not is_wall(o)])
    print(f"  가림 벽 집 {sum(map(is_wall, objs))}채 확인")
    route = straight_route(objs)
    viewers = [
        p
        for p in resample(route, 10.0)
        if w.area_gap(p) >= 60 and lane_open(bare, w.HIDE_LANE, p) > 0.6
    ]
    print(
        f"[M5-2 적 모의] {n}판 x {secs:.0f}초, 확인 자리(우리 최단경로, 벽이 없으면 가림 길이 보이는 곳) {len(viewers)}곳"
    )
    runs = []
    for k in range(n):
        T, res, hit, out, kinds = run(es, clock, 100 + k, secs, viewers, S, boxes)
        runs.append(T)
        share = ", ".join(
            f"{b} {v / secs * 100:.0f}%" for b, v in sorted(kinds.items(), key=lambda kv: -kv[1])
        )
        print(
            f"  [판 {k + 1}, seed {100 + k}] 행동 비율: {share} / 장애물에 막혀 못 나아간 시간 {hit:.1f}초 / 영역 밖 {out:.1f}초"
        )
        for j, (dur, hid) in enumerate(res, 1):
            print(
                f"    가림 길 {j}번째: 길 위 {dur:.1f}초, 확인 자리에서 연속 안 보임 최소 {min(hid):.1f}초 / 중간 {np.median(hid):.1f}초 / 최대 {max(hid):.1f}초"
            )
        if not res:
            print("    가림 길을 한 번도 안 지나감")
    draw(objs, runs, viewers)


def draw(objs, runs, viewers):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle

    plt.rcParams["font.family"] = "Malgun Gothic"
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.add_patch(Polygon(w.AREA_POLY, closed=True, fill=False, ec="red", lw=2, ls="--"))
    for o in objs:
        b = pf.box(o)
        c = {"House002": "#b91c1c", "Rock002": "#57534e", "Tree004": "#14532d"}[
            pf.kind_of(o["prefabName"])
        ]
        ax.add_patch(Rectangle((b.x_min, b.z_min), b.x_max - b.x_min, b.z_max - b.z_min, color=c))
    L = np.array(w.HIDE_LANE)
    ax.plot(L[:, 0], L[:, 1], "-", color="#f97316", lw=6, alpha=0.35, label="가림 길")
    for k, T in enumerate(runs):
        ax.plot(T[:, 1], T[:, 2], lw=0.8, label=f"적 판 {k + 1}")
    ax.plot(*w.ENEMY_START, "^", color="red", ms=10, label="적 시작")
    V = np.array(viewers)
    ax.plot(V[:, 0], V[:, 1], "o", color="#1d4ed8", ms=4, label="확인 자리")
    ax.set_xlim(-5, 220), ax.set_ylim(-5, 220), ax.set_aspect("equal")
    ax.legend(loc="upper right", fontsize=8)
    ax.set_title("M5-2 적 복사본 모의 (가상 시계)")
    fig.savefig(FIG, dpi=110, bbox_inches="tight")
    print(f"[그림] {FIG}")


if __name__ == "__main__":
    main()
