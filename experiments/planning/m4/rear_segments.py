# ============================================================
# experiments/planning/m4/rear_segments.py  (M4 실제 후면 노출: 판별 합계 + 구간별 시작 상황)
#  - 실행: python -m experiments.planning.m4.rear_segments [폴더 ...] [--only A1,B2] [--since 1222_1700] [--detail]
#    --since = 파일 이름의 시각(월일_시분)이 이것 이상인 판만. 같은 폴더의 예전 판과 안 섞이게
#    폴더 기본값 logs/M4. fast_m4_5 의 기록 폴더도 같은 모양이라 읽힘
#  - 후면 행 판정·주행 CSV 읽기·피해 로그 짝짓기는 rear_exposure_report 와 같은 함수를 씀
#    실제 후면 노출 = visible 참, |speed| > 1 m/s, is_rear_exposed(heading, (x, z), [(enemy_x, enemy_z)], 41) 인 행의 시간 합
#  - 후면 노출 구간 = 후면 행이 이어진 덩어리. 사이가 MERGE_GAP_S 이하로 끊긴 것은 한 구간으로 봄 (판정 경계에서 깜빡임)
#  - 구간 시작 상황 (시작 직전 LOOKBACK_S 초의 행으로):
#      출발 직후 = 그 사이 속도가 1 m/s 이하인 행이 있음 (기록 시작에서 2초가 안 된 구간도 여기)
#      꺾은 직후 = 아니고, 차체 방향이 TURN_DEG 보다 많이 돎 (그 사이 방향의 최대 - 최소, 이어 붙여서)
#      달리던 중 = 나머지
#  - 구간 길이: 초 = 후면 행의 시간 합, m = 후면 행의 |speed| x 시간 합 (행 간격이 0.6초라 위치 차이로 재면 한 행짜리 구간이 0 m 가 됨)
#  - 맞은 면 =맞은 시각에 가장 가까운 행의 차체 방향과 적 방향 사이 각 (전면 < 46°, 후면 >= 139°)
#    시뮬레이터 피해 로그(Player.log, logs/M4_sim/*.log)에 같은 포탄이 있으면 그 면도 같이 적음
# ============================================================
import itertools
import json
import statistics
import sys
from collections import defaultdict
from pathlib import Path

from experiments.planning.m4.rear_exposure_report import (
    MOVING_MPS,
    ROOT,
    face,
    hit_labels,
    read_damage,
    read_track,
    rear_row,
    sim_logs,
)

LOOKBACK_S = 2.0
TURN_DEG = 30.0
MERGE_GAP_S = 0.5
KINDS = ("달리던 중", "꺾은 직후", "출발 직후")
BIG_GAP_S = 1.0


def segments(rows):
    """후면 행이 이어진 구간들: [(시작 행 번호, 끝 행 번호)] (끝 포함)"""
    out = []
    for i, r in enumerate(rows):
        if not rear_row(r):
            continue
        if out and r["t"] - (rows[out[-1][1]]["t"] + rows[out[-1][1]]["dt"]) <= MERGE_GAP_S:
            out[-1][1] = i
        else:
            out.append([i, i])
    return out


def heading_span(hs):
    """방향 목록을 이어 붙였을 때 최대 - 최소 (°)"""
    acc, lo, hi = hs[0], hs[0], hs[0]
    for a, b in itertools.pairwise(hs):
        acc += (b - a + 180.0) % 360.0 - 180.0
        lo, hi = min(lo, acc), max(hi, acc)
    return hi - lo


def kind(rows, i):
    t0 = rows[i]["t"]
    before = [r for r in rows[: i + 1] if t0 - LOOKBACK_S <= r["t"] <= t0]
    if t0 - rows[0]["t"] < LOOKBACK_S or any(abs(r["speed"]) <= MOVING_MPS for r in before[:-1]):
        return "출발 직후"
    if heading_span([r["heading"] for r in before]) > TURN_DEG:
        return "꺾은 직후"
    return "달리던 중"


def describe(rows, a, b):
    rear = [r for r in rows[a : b + 1] if rear_row(r)]
    return {
        "kind": kind(rows, a),
        "t": rows[a]["t"],
        "rear_s": round(sum(r["dt"] for r in rear), 1),
        "m": round(sum(abs(r["speed"]) * r["dt"] for r in rear), 1),
    }


def faces_hit(res, rows, episodes):
    hits = [b for b in res.get("bullets") or [] if b.get("hit_us")]
    if not hits:
        return []
    sim = hit_labels(res.get("bullets") or [], rows, episodes)
    out = []
    for k, b in enumerate(hits):
        near = min(rows, key=lambda q: abs(q["t"] - b["t"])) if rows else None
        calc = face(near) if near else "?"
        s = sim[k] if k < len(sim) and "피해 기록 없음" not in sim[k] else ""
        out.append(f"{b['t']}초 {calc}" + (f" [시뮬 {s.split('초 ', 1)[-1]}]" if s else ""))
    return out


def one(js, episodes):
    res = json.loads(js.read_text(encoding="utf-8-sig"))
    tr = js.with_name(js.stem + "_track.csv")
    rows = read_track(tr) if tr.exists() else []
    ch = (res.get("decision") or {}).get("chosen") or {}
    segs = [describe(rows, a, b) for a, b in segments(rows)] if rows else []
    return {
        "scenario": res["scenario"],
        "mode": res["mode"],
        "file": js,
        "track": tr if rows else None,
        "pred_rear": ch.get("rear_exposed_s"),
        "pred_exposed": ch.get("exposed_s"),
        "real_rear": round(sum(r["dt"] for r in rows if rear_row(r)), 1) if rows else None,
        "real_exposed": res.get("exposed_s"),
        "outcome": res["outcome"],
        "success": res["success"],
        "shots": len(res.get("shots") or []),
        "hits": faces_hit(res, rows, episodes),
        "segs": segs,
    }


def fmt(v):
    return "-" if v is None else f"{v:g}"


def seg_cell(segs, k):
    s = [x for x in segs if x["kind"] == k]
    if not s:
        return "0"
    return f"{len(s)} ({sum(x['rear_s'] for x in s):.1f}초, {sum(x['m'] for x in s):.0f} m)"


def main(argv):
    detail = "--detail" in argv
    argv = [a for a in argv if a != "--detail"]
    opt = {}
    for k in ("--only", "--since"):
        if k in argv:
            i = argv.index(k)
            opt[k] = argv[i + 1]
            argv = argv[:i] + argv[i + 2 :]
    only = set(opt["--only"].split(",")) if "--only" in opt else None
    since = opt.get("--since", "")
    dirs = [Path(a) for a in argv] or [ROOT / "logs" / "M4"]
    episodes = read_damage(sim_logs())
    runs = [
        one(js, episodes)
        for d in dirs
        for js in sorted(d.glob("m4_5_*.json"))
        if (only is None or js.name.split("_")[2] in only)
        and "_".join(js.stem.split("_")[-2:]) >= since
    ]
    if not runs:
        print("m4_5_*.json 기록이 없음:", ", ".join(map(str, dirs)))
        return []
    print(
        "| 시나리오 | 모드 | 판 | 예측 후면(초) | 실제 후면(초) | 예측 노출(초) | 실제 노출(초) | 결과 | 쏨 | 맞은 면 | "
        + " | ".join(f"{k} 개수 (초, m)" for k in KINDS)
        + " |"
    )
    print("|" + " --- |" * (10 + len(KINDS)))
    group = defaultdict(list)
    for r in runs:
        group[r["scenario"], r["mode"]].append(r)
    for (sc, mode), rs in sorted(group.items()):
        for n, r in enumerate(rs, 1):
            res = "성공" if r["success"] else r["outcome"]
            print(
                f"| {sc} | {mode} | {n} | {fmt(r['pred_rear'])} | {fmt(r['real_rear'])} | {fmt(r['pred_exposed'])} "
                f"| {fmt(r['real_exposed'])} | {res} | {r['shots']} | {', '.join(r['hits']) or '-'} | "
                + " | ".join(seg_cell(r["segs"], k) for k in KINDS)
                + " |"
            )
    print()
    for (sc, mode), rs in sorted(group.items()):
        real = [r["real_rear"] for r in rs if r["real_rear"] is not None]
        if real:
            print(
                f"{sc} {mode}: 실제 후면 노출 평균 {statistics.mean(real):.1f}초, 최대 {max(real):.1f}초 ({len(real)}판)"
            )
    if detail:
        print("\n후면 노출 구간:")
        for r in runs:
            for s in r["segs"]:
                print(
                    f"  {r['scenario']} {r['mode']} {r['file'].name}: {s['t']}초부터 {s['rear_s']}초, {s['m']} m, {s['kind']}"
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
    for r in runs:
        if r["track"] is None:
            print(f"  (주행 CSV 없음: {r['file']})")
    return runs


if __name__ == "__main__":
    main(sys.argv[1:])
