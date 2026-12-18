# ============================================================
# experiments/planning/m4/reverse_compare.py  (M4 회피를 전진으로 할 때와 후진으로 할 때 비교, 시뮬레이터 없이)
#  - 실행: python -m experiments.planning.m4.reverse_compare [A3,A1] [기록 폴더, 기본 logs/M4]
#  - 시작 상태 = 실제 회피 기록(m4_5_*_evade_*)의 발견 순간: 우리 위치·차체·속도, 적 위치·포신. 기록 한 판이 시험 한 판
#  - 전진 = 운용 코드(evade.Evader)가 만드는 후보 그대로
#  - 후진 = 먼저 서고(STOP), 차체 앞을 길의 반대쪽으로 돌린 뒤 같은 진지로 뒤로 감. 길 찾기·추종기·장애물 검사는 운용 코드를 씀
#    뒤로 가는 전차 = 방향을 180° 뒤집은 전차가 최고 8.4 m/s 로 앞으로 가는 것과 같다고 보고 계산 (가속 2.4 는 전진과 같음)
#  - 적 = evade._exposure_one 과 같은 포신 모델 (좌우 40°/s, 위아래 6/3.5°/s, 앞서 겨눔) + 재장전 6초. 적 위치 후보(drift) 3개 평균
#  - 예상 발사 = 적이 쏠 것으로 보는 발 수의 기댓값. 피해 상한 = 쏜 포탄이 전부 맞는다고 칠 때의 피해 기댓값 (전면 5, 측면 10, 후면 20)
#    실제로는 빗나가는 포탄이 많으므로 피해 상한은 두 방법을 견주는 데만 씀
#  - 노출 시간은 서 있는 동안도 셈. 발견부터 진지 도착(또는 HORIZON)까지
#  - 한계: 후진 길의 흔들림 시험(_shaky)은 안 함, 후진 추종은 실제 시뮬레이터에서 확인 안 됨
# ============================================================
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

from experiments.planning.m4.rear_exposure_report import (
    FRONT_MAX_DEG,
    REAR_MIN_DEG,
    ROOT,
    read_track,
)
from tank_autonomy.decide.planning.m3.duel import REV_MAX
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import evade as ev
from tank_autonomy.decide.planning.m4.perception import Observation

RELOAD = 6.0  # enemy_turret.RELOAD
SHELL_V = 60.0
DAMAGE = np.array([5.0, 10.0, 20.0])  # 전면, 측면, 후면
DT = ev.SAMPLE
STOP = ("STOP", 1.0, "", 0.0)


def load_starts(scenario, folder):
    for js in sorted(folder.glob(f"m4_5_{scenario}_evade_*.json")):
        rec = json.loads(js.read_text(encoding="utf-8-sig"))
        dc = rec.get("decision")
        if not dc:
            continue
        row = min(
            read_track(js.with_name(js.stem + "_track.csv")), key=lambda r: abs(r["t"] - dc["t"])
        )
        o = dc["obs"]
        state = {
            "pos": (row["x"], row["z"]),
            "heading": row["heading"],
            "speed": row["speed"],
            "last": ("W", 1.0, "", 0.0),
        }
        yield js, rec, state, Observation(o["x"], o["z"], o["yaw"], o["pitch"])


def drive(follower, car, applied, t0, flip):
    """추종기로 끝까지 달림 -> [(t, x, z, 실제 차체 방향)]. flip = 후진 (차체 방향이 움직이는 방향의 반대)"""
    t, sub, out = t0, d.TICK / d.SUB, []
    while t < ev.HORIZON and follower.phase != "done":
        cmd = follower.step((car.x, car.z), car.h, car.v)
        for k in range(d.SUB):
            car.run(applied if (k + 0.5) * sub < ev.LAG else cmd, sub)
            if k % 4 == 3:
                out.append((t + (k + 1) * sub, car.x, car.z, (car.h + 180.0 * flip) % 360))
        applied = cmd
        t += d.TICK
    return out, t


def brake(state):
    """STOP 을 보내고 설 때까지 -> (자취, 전차, 시각)"""
    car = d.Physics(*state["pos"], heading=state["heading"])
    car.v = state["speed"]
    out, t, n = [], 0.0, round(DT / 0.05)
    while car.v > 0.05 or not out:
        for k in range(n):
            car.run(state["last"] if t + k * 0.05 < ev.LAG else STOP, 0.05)
        t += DT
        out.append((t, car.x, car.z, car.h))
    return out, car, t


def finish(E, follower, rt, cp, entry, track, t):
    r = ev.Result(cp["id"], entry)
    r.arrived = follower.phase == "done"
    r.t_arrive = t if r.arrived else math.inf
    r.stop = track[-1][1:3]
    r.guard_stops, r.length = follower.guard_stops, rt.length
    r.min_clear = d.clearance_min(np.array([q[1:3] for q in track]), E.boxes)
    r.hull_gap = E.gap(track)
    return r


def forward_options(E, state):
    """운용 코드의 후보. 차체 방향이 필요해서 고른 길을 같은 추종기로 다시 달림"""
    for r, rt, _ in E.prepare(state)["items"]:
        cp = next(c for c in E.places["checkpoints"] if c["id"] == r.cp)
        F = d.Follower(
            rt, E.boxes, finish=cp, start="drive", last=state["last"], brake_to_center=True
        )
        car = d.Physics(*state["pos"], heading=state["heading"])
        car.v = state["speed"]
        track, _ = drive(F, car, state["last"], 0.0, False)
        yield r, track


def reverse_options(E, state):
    head, car, t0 = brake(state)
    pos, back = (car.x, car.z), (car.h + 180.0) % 360
    for cp in E.places["checkpoints"]:
        for entry, _ in E.targets(cp):
            lengths = []
            for wide in (True, False):
                for rt in E.routes(pos, back, 0.0, cp, entry, wide=wide):
                    if any(abs(rt.length - n) < 1.0 for n in lengths):
                        continue
                    lengths.append(rt.length)
                    rt = d.Route(rt.pts, rt.s, np.minimum(rt.v, REV_MAX))
                    F = d.Follower(rt, E.boxes, finish=cp, start="align", brake_to_center=True)
                    ghost = d.Physics(*pos, heading=back)
                    track, t = drive(F, ghost, STOP, t0, True)
                    track = head + track
                    yield finish(E, F, rt, cp, entry, track, t), track


def face_index(track, en):
    """시각마다 적이 보는 면: 0 전면, 1 측면, 2 후면"""
    a = np.array(track)
    to = np.degrees(np.arctan2(en[0] - a[:, 1], en[1] - a[:, 2]))
    off = np.abs((to - a[:, 3] + 180) % 360 - 180)
    return np.where(off < FRONT_MAX_DEG, 0, np.where(off >= REAR_MIN_DEG, 2, 1))


def fire_chance(E, track, obs, en):
    """evade._exposure_one 과 같은 포신 모델 -> 시각마다 (보임, 장전돼 있다면 그 DT 안에 쏠 확률)"""
    a = np.array(track)
    p, n = a[:, 1:3], len(a)
    dist = np.maximum(np.hypot(p[:, 0] - en[0], p[:, 1] - en[1]), 1e-3)
    u = (p - en) / dist[:, None] * ev.HALF_LEN
    H = E.T.heights
    brg = np.degrees(np.arctan2(u[:, 0], u[:, 1])) % 360
    need = np.degrees(
        np.arctan2(H(p[:, 0], p[:, 1]) + ev.BODY_H - E.T.height(*en) - ev.EYE_H, dist)
    )
    slope = np.degrees(
        np.arctan2(
            H(en[0] + u[:, 0], en[1] + u[:, 1]) - H(en[0] - u[:, 0], en[1] - u[:, 1]),
            2 * ev.HALF_LEN,
        )
    )
    vis = E.S.clear_many(p, en)
    lead = np.minimum(np.arange(n) + max(1, round(ev.E_LEAD / DT)), n - 1)
    lo, hi = ev.PITCH_MIN + slope, ev.PITCH_MAX + slope
    reach = (need >= lo - ev.PITCH_SLACK) & (need <= hi + ev.PITCH_SLACK)
    goal = np.clip(need[lead], lo[lead], hi[lead])
    yaw, pitch, chance = obs.yaw, obs.pitch, np.zeros(n)
    for i in range(n):
        if a[i, 0] < ev.E_REACT + ev.E_DELAY:
            continue
        yaw += float(np.clip(d.adiff(brg[lead[i]], yaw), -ev.E_YAW * DT, ev.E_YAW * DT))
        pitch += float(np.clip(goal[i] - pitch, -ev.E_DOWN * DT, ev.E_UP * DT))
        sweep, off = d.adiff(brg[lead[i]], brg[i]), d.adiff(yaw, brg[i])
        on = min(0.0, sweep) - ev.YAW_TOL <= off <= max(0.0, sweep) + ev.YAW_TOL
        if vis[i] and reach[i] and on and abs(need[i] - pitch) <= ev.PITCH_TOL:
            w = min(0.95, 2 * ev.YAW_TOL / (abs(sweep) + 2 * ev.YAW_TOL))
            chance[i] = 1 - (1 - w) ** (DT / d.TICK)
    return np.asarray(vis, bool), chance, dist


def measure(E, track, obs):
    """노출 시간(전체, 후면), 마지막으로 보인 시각, 면별 예상 발사 수 (적 위치 후보 평균)"""
    go = math.radians(obs.yaw)
    rows = []
    for dr in ev.ENEMY_DRIFT:
        en = (obs.x + math.sin(go) * dr, obs.z + math.cos(go) * dr)
        vis, chance, dist = fire_chance(E, track, obs, en)
        face = face_index(track, en)
        loaded, fired, shots = 1.0, np.zeros(len(track)), np.zeros(3)
        back = round(RELOAD / DT)
        for i, c in enumerate(chance):
            if i >= back:
                loaded += fired[i - back]
            fired[i] = loaded * c
            loaded -= fired[i]
            hit = min(len(track) - 1, i + round(dist[i] / SHELL_V / DT))
            shots[face[hit]] += fired[i]
        last = track[np.nonzero(vis)[0][-1]][0] + DT if vis.any() else 0.0
        rows.append([vis.sum() * DT, (vis & (face == 2)).sum() * DT, last, *shots])
    m = np.mean(rows, axis=0)
    return {
        "exposed": m[0],
        "rear": m[1],
        "hidden_at": m[2],
        "shots": m[3:].sum(),
        "rear_shots": m[5],
        "damage": float(m[3:] @ DAMAGE),
    }


def compare(E, state, obs):
    """방법 이름 -> (Result, measure 결과, 자취)"""
    out = {}
    for name, options in (("전진", forward_options), ("후진", reverse_options)):
        done = []
        for r, track in options(E, state):
            E._exposure(r, [q[:3] for q in track], obs)
            done.append((r, measure(E, track, obs), track))
        if not done:
            continue
        out[f"{name} (지금 고르는 규칙)"] = min(done, key=lambda c: c[0].key())
        ok = [c for c in done if c[0].rank <= 1]  # 실제로 가서 숨을 수 있는 진지만
        if ok:
            out[f"{name} (피해 상한 최소)"] = min(ok, key=lambda c: (c[1]["damage"], c[0].t_arrive))
    return out


def main(argv):
    names = argv[0].split(",") if argv else ["A3", "A1"]
    folder = Path(argv[1]) if len(argv) > 1 else ROOT / "logs" / "M4"
    E = ev.Evader()
    cols = ("exposed", "rear", "hidden_at", "shots", "rear_shots", "damage")
    total = defaultdict(list)
    print(
        "| 기록 | 방법 | 진지 | 도착 | 보임 | 후면 | 숨은 시각 | 예상 발사 | 후면 발사 | 피해 상한 | 간격 |"
    )
    print("| --- " * 11 + "|")
    for sc in names:
        for js, _, state, obs in load_starts(sc, folder):
            for how, (r, m, _) in compare(E, state, obs).items():
                total[sc, how].append([r.t_arrive, *(m[c] for c in cols)])
                print(
                    f"| {js.stem[5:]} | {how} | {r.cp} | {r.t_arrive:.1f} | {m['exposed']:.1f} | {m['rear']:.1f} "
                    f"| {m['hidden_at']:.1f} | {m['shots']:.1f} | {m['rear_shots']:.1f} | {m['damage']:.1f} | {r.hull_gap:.1f} |"
                )
    print(
        "\n평균\n| 시나리오 | 방법 | 판 | 도착 | 보임 | 후면 | 숨은 시각 | 예상 발사 | 후면 발사 | 피해 상한 |"
    )
    print("| --- " * 10 + "|")
    for (sc, how), rows in total.items():
        mean = " | ".join(f"{statistics.mean(c):.1f}" for c in zip(*rows, strict=True))
        print(f"| {sc} | {how} | {len(rows)} | {mean} |")
    return total


if __name__ == "__main__":
    main(sys.argv[1:])
