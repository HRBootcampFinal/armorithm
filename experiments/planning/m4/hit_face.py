# ============================================================
# experiments/planning/m4/hit_face.py  (맞은 면 판정 방법 비교: 기록만 사용)
#  - 실행: python -m experiments.planning.m4.hit_face [logs/M4] [--since 1222_1730]
#  - 피해 로그(Player.log 사본, logs/M4_sim)로 피해량(5/10/20)을 알 수 있는 우리 피격마다 면을 세 방법으로 판정
#    (a) 쏜 시각: 그 시각 우리 차체 방향과 적 방향의 각
#    (b) 맞은 시각: 포탄 결과를 받은 시각 우리 차체 방향과, 그 시각 우리 위치에서 본 적 방향의 각
#    (c) 탄착점: 맞은 시각 우리 차체 중심에서 본 탄착 좌표(x, z) 방향과 차체 방향의 각
#    참고 (d) 포탄 진행 방향: 적 -> 탄착점 방향과 차체 방향의 각 (시뮬레이터 로그의 'Dot (front vs hit)'과 비교용)
#  - 쏜 시각: 적 서버의 발사 기록(wall clock)을 판 시각으로 옮김.
#    옮기는 양 = 발사 때 우리 위치(blue_pos)와 주행 기록이 가장 가까운 시각 - 발사 wall clock 의 판 안 중앙값
#  - 맞은 시각: 결과 json bullets[].t (우리 서버가 포탄 결과를 받은 판 시각, 0.1초 단위)
#  - 주행 기록 행 사이는 선형 보간 (차체 방향은 가까운 쪽으로 돌려서)
# ============================================================
import json
import math
import statistics
import sys
from collections import Counter
from itertools import pairwise
from pathlib import Path

from experiments.planning.m4.rear_exposure_report import (
    FRONT_MAX_DEG,
    REAR_MIN_DEG,
    ROOT,
    SIM_FACE,
    read_damage,
    read_track,
    same_spot,
    sim_logs,
)
from tank_autonomy.act.maneuver.rear_exposure import angle_diff_deg, bearing_deg

SHELL_MPS = 56.5


def side(off):
    off = abs(off)
    return "전면" if off < FRONT_MAX_DEG else "후면" if off >= REAR_MIN_DEG else "측면"


def at(rows, t):
    """시각 t 의 보간 상태 (x, z, heading, ex, ez)"""
    if t <= rows[0]["t"]:
        a = b = rows[0]
    elif t >= rows[-1]["t"]:
        a = b = rows[-1]
    else:
        a, b = next((p, q) for p, q in pairwise(rows) if p["t"] <= t <= q["t"])
    k = 0.0 if b["t"] == a["t"] else (t - a["t"]) / (b["t"] - a["t"])

    def lin(key):
        if a[key] is None or b[key] is None:
            return a[key] if b[key] is None else b[key]
        return a[key] + (b[key] - a[key]) * k

    h = (a["heading"] + angle_diff_deg(b["heading"], a["heading"]) * k) % 360
    return {"x": lin("x"), "z": lin("z"), "heading": h, "ex": lin("ex"), "ez": lin("ez")}


def off_deg(heading, frm, to):
    """차체 정면과 frm->to 방향 사이 각 (0 = 정면, 180 = 정후방)"""
    return abs(angle_diff_deg(bearing_deg(frm, to), heading))


def nearest_time(rows, pos):
    """주행 기록에서 pos 와 가장 가까운 시각 (행 사이 보간)"""
    best = (math.inf, rows[0]["t"])
    for a, b in pairwise(rows):
        for k in (i / 10 for i in range(11)):
            p = (a["x"] + (b["x"] - a["x"]) * k, a["z"] + (b["z"] - a["z"]) * k)
            best = min(best, (math.dist(p, pos), a["t"] + (b["t"] - a["t"]) * k))
    return best


def shot_times(shots, rows):
    """발사마다 판 시각. 정지 중 발사는 위치로 시각을 못 정하므로 움직이는 중 발사로 옮기는 양을 정함"""
    if not shots:
        return []
    offs = []
    for s in shots:
        d, t = nearest_time(rows, tuple(s["blue_pos"]))
        moving = abs(at_speed(rows, t)) > 1.0
        if d < 1.0 and moving:
            offs.append(t - s["t"])
    if not offs:
        offs = [nearest_time(rows, tuple(s["blue_pos"]))[1] - s["t"] for s in shots]
    off = statistics.median(offs)
    return [s["t"] + off for s in shots]


def at_speed(rows, t):
    return min(rows, key=lambda r: abs(r["t"] - t))["speed"]


def judge(js, episodes):
    res = json.loads(js.read_text(encoding="utf-8-sig"))
    rows = read_track(js.with_name(js.stem + "_track.csv"))
    shots = res.get("shots") or []
    t_shots = shot_times(shots, rows)
    hits = [b for b in res.get("bullets") or [] if b.get("hit_us")]
    episode = next(
        (e for e in episodes if any(same_spot(d, b.get("data") or {}) for d in e for b in hits)), []
    )
    out = []
    for b in hits:
        dmg = next((d for d in episode if same_spot(d, b["data"])), None)
        if dmg is None:
            continue
        fired = [(t, s) for t, s in zip(t_shots, shots, strict=True) if t < b["t"]]
        if not fired:
            continue
        t_shot, shot = fired[-1]
        imp = (float(b["data"]["x"]), float(b["data"]["z"]))
        s0, s1 = at(rows, t_shot), at(rows, b["t"])
        enemy0, enemy1 = (s0["ex"], s0["ez"]), (s1["ex"], s1["ez"])
        a = off_deg(s0["heading"], (s0["x"], s0["z"]), enemy0)
        bb = off_deg(s1["heading"], (s1["x"], s1["z"]), enemy1)
        c = off_deg(s1["heading"], (s1["x"], s1["z"]), imp)
        dd = off_deg(s1["heading"], enemy1, imp)
        sim = SIM_FACE.get(dmg["damage"], "?")
        out.append(
            {
                "run": js.stem,
                "file": js,
                "t_shot": t_shot,
                "t_hit": b["t"],
                "flight": b["t"] - t_shot,
                "flight_calc": shot["dist"] / SHELL_MPS,
                "turn": abs(angle_diff_deg(s1["heading"], s0["heading"])),
                "a": a,
                "b": bb,
                "c": c,
                "d": dd,
                "c_dist": math.dist((s1["x"], s1["z"]), imp),
                "sim_angle": dmg["angle"],
                "damage": dmg["damage"],
                "sim": sim,
            }
        )
    return out


def main(argv):
    since = None
    if "--since" in argv:
        i = argv.index("--since")
        since = argv[i + 1]
        argv = argv[:i] + argv[i + 2 :]
    folder = Path(argv[0]) if argv else ROOT / "logs" / "M4"
    episodes = read_damage(sim_logs())
    files = [
        js
        for js in sorted(folder.glob("m4_5_*.json"))
        if since is None or "_".join(js.stem.split("_")[-2:]) >= since
    ]
    hits = [h for js in files for h in judge(js, episodes)]
    print(
        "| 판 | 쏜 시각(초) | 맞은 시각(초) | 비행(초) | 거리/56.5(초) | 그사이 회전 "
        "| (a) 쏜 시각 | (b) 맞은 시각 | (c) 탄착점 | (d) 포탄 진행 방향 | 시뮬 각 | 피해 로그 |"
    )
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for h in hits:
        cell = {k: f"{h[k]:.0f}° {side(h[k])}" for k in "abcd"}
        print(
            f"| {h['run'].removeprefix('m4_5_')} | {h['t_shot']:.1f} | {h['t_hit']:.1f} | {h['flight']:.2f} "
            f"| {h['flight_calc']:.2f} | {h['turn']:.0f}° | {cell['a']} | {cell['b']} "
            f"| {cell['c']} (중심에서 {h['c_dist']:.1f} m) | {cell['d']} | {h['sim_angle']:.1f}° | {h['damage']} {h['sim']} |"
        )
    n = len(hits)
    print(f"\n피격 {n}개 (피해 로그와 짝지은 것)")
    for k, name in (("a", "쏜 시각"), ("b", "맞은 시각"), ("c", "탄착점"), ("d", "포탄 진행 방향")):
        ok = sum(side(h[k]) == h["sim"] for h in hits)
        err = statistics.mean(abs(h[k] - h["sim_angle"]) for h in hits) if n else 0
        print(f"  ({k}) {name}: 면 일치 {ok}/{n}, 시뮬 각과 평균 차 {err:.1f}°")
    miss = [h for h in hits if all(side(h[k]) != h["sim"] for k in "abc")]
    if miss:
        print("\n(a)(b)(c) 모두 피해 로그와 다른 피격:")
        for h in miss:
            print(f"  {h['run']} {h['t_hit']}초 -> {h['file']}")
    print("\n피해 로그 면 분포:", dict(Counter(h["sim"] for h in hits)))
    return hits


if __name__ == "__main__":
    main(sys.argv[1:])
