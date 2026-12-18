# ============================================================
# experiments/planning/m4/rear_exposure_report.py  (M4 실제 후면 노출: 주행 기록에서 재기)
#  - 실행: python -m experiments.planning.m4.rear_exposure_report [폴더 ...] [--only A1,B2]
#    폴더 기본값 logs/M4. fast_m4_5 의 기록 폴더(m45_...)를 넘겨도 같은 모양이라 읽힘
#  - m4_5_<시나리오>_<evade|baseline>_<시각>.json 과 같은 이름의 _track.csv 를 짝으로 읽음
#  - 실제 후면 노출 = visible 참, |speed| > 1 m/s, is_rear_exposed(heading, (x, z), [(enemy_x, enemy_z)], 41) 인 행의 시간 합
#    행의 시간 = 다음 행까지의 t 차이 (마지막 행은 행 간격 중앙값)
#  - 예측 = decision.chosen.rear_exposed_s (첫 판단). 기준선은 판단이 없어 '-'
#  - 맞은 면 = 시뮬레이터 로그(Player.log)의 피해량: 5 전면, 10 측면, 20 후면. 포탄 좌표로 판과 짝지음
#    로그에 없으면 '피해 기록 없음'으로 적고, 차체 방향과 적 방향 사이 각으로 계산한 면을 참고로 붙임 (실제 면과 자주 다름)
#    Player.log 는 시뮬레이터를 두 번 다시 켜면 사라지므로 logs/M4_sim/*.log 로 복사해 두면 함께 읽음
#  - 적의 실제 위치(enemy_x, enemy_z)를 쓰므로 운용 코드가 아니라 실험 코드
# ============================================================
import csv
import json
import os
import re
import statistics
import sys
from collections import defaultdict
from itertools import pairwise
from pathlib import Path

from tank_autonomy.act.maneuver.rear_exposure import angle_diff_deg, bearing_deg, is_rear_exposed

ROOT = Path(__file__).resolve().parents[3]
REAR_HALF_DEG = 41.0
MOVING_MPS = 1.0
FRONT_MAX_DEG, REAR_MIN_DEG = 46.0, 139.0  # 실측 면 경계 (정면 기준)
SIM_FACE = {5: "전면", 10: "측면", 20: "후면"}  # 시뮬레이터 피해량 -> 맞은 면
SIM_LOG_DIR = ROOT / "logs" / "M4_sim"
POS_TOL_M = 0.011  # 로그 좌표는 소수 둘째 자리까지
BIG_GAP_S = 1.0  # 예측과 실제가 이만큼 넘게 다르면 기록 경로를 따로 보여 줌


def _f(v):
    return None if v in ("", None) else float(v)


def read_track(path):
    with open(path, encoding="utf-8-sig", newline="") as fp:
        rows = [
            {
                "t": float(r["t"]),
                "x": float(r["x"]),
                "z": float(r["z"]),
                "heading": float(r["heading"]),
                "speed": float(r["speed"]),
                "ex": _f(r["enemy_x"]),
                "ez": _f(r["enemy_z"]),
                "visible": r["visible"].strip().lower() == "true",
            }
            for r in csv.DictReader(fp)
        ]
    gaps = [b["t"] - a["t"] for a, b in pairwise(rows)]
    last = statistics.median(gaps) if gaps else 0.0
    for r, g in zip(rows, [*gaps, last], strict=True):
        r["dt"] = g
    return rows


def rear_row(r):
    return (
        r["visible"]
        and abs(r["speed"]) > MOVING_MPS
        and r["ex"] is not None
        and is_rear_exposed(r["heading"], (r["x"], r["z"]), [(r["ex"], r["ez"])], REAR_HALF_DEG)
    )


def face(r):
    if r["ex"] is None:
        return "?"
    off = abs(angle_diff_deg(bearing_deg((r["x"], r["z"]), (r["ex"], r["ez"])), r["heading"]))
    side = "전면" if off < FRONT_MAX_DEG else "후면" if off >= REAR_MIN_DEG else "측면"
    return f"{side}({off:.0f}°)"


def sim_logs():
    live = Path(os.environ.get("USERPROFILE", "")) / "AppData" / "LocalLow"
    live = live / "BANGBAEDONG VALLEY Co.,Ltd" / "tank challenge"
    return [*sorted(SIM_LOG_DIR.glob("*.log")), live / "Player-prev.log", live / "Player.log"]


def read_damage(paths):
    """시뮬레이터 로그의 우리 피격을 판(/init)별로 묶은 목록. 같은 판이 여러 파일에 있으면 한 번만"""
    episodes = []
    for path in paths:
        if not path.exists():
            continue
        cur, angle, damage = [], None, None
        found = [cur]
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            if "(/init)" in line:
                cur = []
                found.append(cur)
            elif m := re.search(r"it angle: ([\d.]+)", line):
                angle = float(m[1])
            elif m := re.search(r"damage:(\d+)", line):
                damage = int(m[1])
            elif (m := re.search(r"Bullet Blue: \(([^)]+)\)", line)) and damage is not None:
                x, _, z = map(float, m[1].split(","))
                cur.append({"x": x, "z": z, "angle": angle, "damage": damage})
                angle, damage = None, None
        episodes += [e for e in found if e and e not in episodes]
    return episodes


def sim_face(d):
    off = "" if d["angle"] is None else f"{d['angle']:.0f}°, "
    return f"{SIM_FACE.get(d['damage'], '?')}({off}피해 {d['damage']})"


def same_spot(d, data):
    return all(k in data and abs(d[k] - data[k]) <= POS_TOL_M for k in ("x", "z"))


def hit_labels(bullets, rows, episodes):
    hits = [b for b in bullets if b.get("hit_us")]
    episode = next(
        (e for e in episodes if any(same_spot(d, b.get("data") or {}) for d in e for b in hits)), []
    )
    left, out = list(episode), []
    for b in hits:
        d = next((d for d in left if same_spot(d, b.get("data") or {})), None)
        if d:
            left.remove(d)
            out.append(f"{b['t']}초 {sim_face(d)}")
        else:
            near = min(rows, key=lambda q: abs(q["t"] - b["t"])) if rows else None
            guess = f", 각도 계산 {face(near)}" if near else ""
            out.append(f"{b['t']}초 피해 기록 없음{guess}")
    return out + [f"판 기록 밖 {sim_face(d)}" for d in left]


def one(js, episodes):
    res = json.loads(js.read_text(encoding="utf-8-sig"))
    tr = js.with_name(js.stem + "_track.csv")
    rows = read_track(tr) if tr.exists() else []
    dc = res.get("decision") or {}
    ch = dc.get("chosen") or {}
    sw = dc.get("switches") or []
    return {
        "scenario": res["scenario"],
        "mode": res["mode"],
        "file": js,
        "track": tr if rows else None,
        "pred_rear": ch.get("rear_exposed_s"),
        "pred_exposed": ch.get("exposed_s"),
        "last_pred_rear": (sw[-1].get("chosen") or {}).get("rear_exposed_s") if sw else None,
        "switches": len(sw),
        "real_rear": round(sum(r["dt"] for r in rows if rear_row(r)), 1) if rows else None,
        "real_exposed": res.get("exposed_s"),
        "visible_s": round(sum(r["dt"] for r in rows if r["visible"]), 1) if rows else None,
        "outcome": res["outcome"],
        "shots": len(res.get("shots") or []),
        "hits": hit_labels(res.get("bullets") or [], rows, episodes),
    }


def fmt(v):
    return "-" if v is None else f"{v:g}"


def main(argv):
    only = None
    if "--only" in argv:
        i = argv.index("--only")
        only = set(argv[i + 1].split(","))
        argv = argv[:i] + argv[i + 2 :]
    dirs = [Path(a) for a in argv] or [ROOT / "logs" / "M4"]
    episodes = read_damage(sim_logs())
    runs = [
        one(js, episodes)
        for d in dirs
        for js in sorted(d.glob("m4_5_*.json"))
        if only is None or js.name.split("_")[2] in only
    ]
    if not runs:
        print("m4_5_*.json 기록이 없음:", ", ".join(map(str, dirs)))
        return []
    print(
        "| 시나리오 | 모드 | 판 | 예측 후면(초) | 실제 후면(초) | 실제 노출(초) | 결과 | 쏨 | 맞은 면 |"
    )
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    group = defaultdict(list)
    for r in runs:
        group[r["scenario"], r["mode"]].append(r)
    for (sc, mode), rs in sorted(group.items()):
        for k, r in enumerate(rs, 1):
            pred = fmt(r["pred_rear"])
            if r["switches"]:
                pred += f" (바꿈 {r['switches']}번, 마지막 {fmt(r['last_pred_rear'])})"
            print(
                f"| {sc} | {mode} | {k} | {pred} | {fmt(r['real_rear'])} | {fmt(r['real_exposed'])} "
                f"| {r['outcome']} | {r['shots']} | {', '.join(r['hits']) or '-'} |"
            )
    print()
    for (sc, mode), rs in sorted(group.items()):
        real = [r["real_rear"] for r in rs if r["real_rear"] is not None]
        if real:
            print(
                f"{sc} {mode}: 실제 후면 노출 평균 {statistics.mean(real):.1f}초, 최대 {max(real):.1f}초 ({len(real)}판)"
            )
    big = [
        r
        for r in runs
        if r["pred_rear"] is not None
        and r["real_rear"] is not None
        and abs(r["pred_rear"] - r["real_rear"]) > BIG_GAP_S
    ]
    if big:
        print(f"\n예측과 실제가 {BIG_GAP_S:g}초 넘게 다른 판:")
        for r in big:
            print(
                f"  {r['scenario']} {r['mode']}: 예측 {r['pred_rear']} / 실제 {r['real_rear']} -> {r['file']} , {r['track']}"
            )
    missing = [r for r in runs if r["track"] is None]
    for r in missing:
        print(f"  (주행 CSV 없음: {r['file']})")
    return runs


if __name__ == "__main__":
    main(sys.argv[1:])
