# ============================================================
# experiments/planning/m4/rear_weight.py  (후면 벌점 REAR_W 를 바꿔 가며 M4 회피를 여러 적 위치에서 시험, 시뮬레이터 없이)
#  - 위치 만들기: python -m experiments.planning.m4.rear_weight make 24          (scenario.search, 씨앗 24개 x A/B)
#                 make 1400 8 = 자리 사이를 8 m 까지 좁혀 많이 만들기. 환경변수 M4_WEIGHT_DIR = 기록 폴더 이름 (기본 M4_weight)
#  - 실행:        python -m experiments.planning.m4.rear_weight run 0,1,3,5,10 1 [이름,이름 | tune | check]   (벌점들, 무작위 번호들, 고르기용/확인용 위치)
#  - 집계:        python -m experiments.planning.m4.rear_weight report [tune | check]      (뒤에 붙이면 벌점 0 과의 차이와 95% 범위)
#  - 실제 시뮬레이터: python -m experiments.planning.m4.rear_weight serve NB44 2    (우리 서버. 기록 = 기록 폴더/sim_w2)
#  - 운용 코드는 안 고침: 판마다 새 프로세스에서 evade.REAR_W 값만 바꿔 넣고 fast_m4_5 로 끝까지 달림
#  - 벌점이 base 면 회피 안 함(기준선). 같은 위치·같은 무작위 번호끼리 비교 (적 출발 시점, 포신 흔들림이 같음)
#  - 새 위치는 '적이 먼저 겨누는 자리' 조건만 지킴. '진지로 피하는 노출이 짧은 자리'로는 안 거름 (결과가 좋은 쪽으로 치우치지 않게)
#  - 기록: logs/M4_weight/scenarios.json, runs.jsonl (이미 한 판은 건너뜀), 판마다 폴더 하나
# ============================================================
import json
import math
import os
import sys
import time
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

OUT = Path(__file__).resolve().parents[3] / "logs" / os.environ.get("M4_WEIGHT_DIR", "M4_weight")
SCENARIOS, RUNS = OUT / "scenarios.json", OUT / "runs.jsonl"
WORKERS = 8  # 판단이 실제 시간 안에 끝나야 하므로 코어 수보다 적게
DAMAGE = {"전면": 5, "측면": 10, "후면": 20}


def _search(a):
    kind, seed = a
    from tank_autonomy.decide.planning.m4 import scenario as sn
    from tank_autonomy.decide.planning.m4 import sight as si

    tl, S = sn.Timeline(), si.Sight()
    found = sn.search(kind, want=6, seed=seed, tries=40_000, tl=tl, S=S)
    return kind, [g for g in (sn.with_gun(f, tl, S) for f in found) if g]


def make(n, gap=None):
    """원래 시나리오 + 새 위치 (씨앗은 원래 시나리오를 만든 1~24 와 겹치지 않게 101 부터)"""
    from tank_autonomy.decide.planning.m4 import scenario as sn

    gap, out = sn.APART if gap is None else gap, dict(sn.load())
    jobs = [(k, s) for k in "AB" for s in range(101, 101 + n)]
    with ProcessPoolExecutor(WORKERS) as ex:
        for kind, found in ex.map(_search, jobs):
            for g in found:
                if min(apart(g, p) for p in out.values()) >= gap:
                    out[f"N{kind}{sum(k.startswith('N' + kind) for k in out) + 1}"] = g
    OUT.mkdir(parents=True, exist_ok=True)
    SCENARIOS.write_text(
        json.dumps(out, ensure_ascii=False, indent=1, default=float), encoding="utf-8"
    )
    print(f"{len(out)}개 위치 -> {SCENARIOS}")


def play(job):
    """한 판 -> 집계에 쓸 값만"""
    name, weight, seed = job
    os.environ.update(M4_SCENARIOS=str(SCENARIOS), M4_RAND=str(seed), OMP_NUM_THREADS="1")
    from experiments.planning.m4 import fast_m4_5
    from experiments.planning.m4 import rear_exposure_report as rr
    from tank_autonomy.decide.planning.m4 import evade as ev

    if weight != "base":
        ev.REAR_W = float(weight)
    out = OUT / f"{name}_w{weight}_r{seed}"
    out.mkdir(parents=True, exist_ok=True)
    for old in out.glob("m4_5_*"):
        old.unlink()
    t0 = time.time()
    _, _, r = fast_m4_5.run((name, "baseline" if weight == "base" else "evade", 0.1, out))
    row = {"name": name, "w": weight, "seed": seed, "took": round(time.time() - t0, 1)}
    js = next(out.glob("m4_5_*.json"), None)
    if js is None:
        return {**row, "outcome": "끝나지 않음"}
    track = rr.read_track(js.with_name(js.stem + "_track.csv"))
    seen = (r["detection"] or {}).get("t")
    dc = r.get("decision") or {}
    ch = dc.get("chosen") or {}
    hits = []
    for b in r["bullets"]:
        if b["hit_us"]:
            near = min(track, key=lambda q: abs(q["t"] - b["t"]))
            hits.append(rr.face(near)[:2])
    ranges = [
        ((q["x"] - q["ex"]) ** 2 + (q["z"] - q["ez"]) ** 2) ** 0.5
        for q in track
        if q["visible"] and q["ex"] is not None
    ]
    return {
        **row,
        "outcome": r["outcome"],
        "reason": r["reason"],
        "cp": r["checkpoint"],
        "first_cp": ch.get("cp"),
        "entry": ch.get("entry"),
        "decided_t": dc.get("t"),
        "ms": dc.get("ms"),
        "pred_rear": ch.get("rear_exposed_s"),
        "pred_exposed": ch.get("exposed_s"),
        "pred_arrive": ch.get("t_arrive"),
        "end_hidden": ch.get("end_hidden"),
        "switches": len(dc.get("switches") or []),
        "rear": round(sum(q["dt"] for q in track if rr.rear_row(q)), 2),
        "exposed": r["exposed_s"],
        "arrive": None if r["arrive_s"] is None or seen is None else round(r["arrive_s"] - seen, 1),
        "nearest": round(min(ranges), 1) if ranges else None,
        "shots": len(r["shots"]),
        "bullets": len(r["bullets"]),
        "hits": hits,
        "damage": sum(DAMAGE.get(h, 0) for h in hits),
        "hull_gap": r["hull_gap"],
        "rub_s": r["hull_s"],
        "stops": r["stops_midway"],
    }


def serve(name, weight):
    """실제 시뮬레이터용 우리 서버. 적 서버는 환경변수 M4_SCENARIOS 로 같은 위치 파일을 주고 enemy_m4 그대로"""
    import logging

    os.environ["M4_SCENARIOS"] = str(SCENARIOS)
    from experiments.planning.m4 import sim_stage5 as s5
    from experiments.planning.m4 import sim_stage6 as s6
    from tank_autonomy.decide.planning.m4 import evade as ev

    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    ev.REAR_W = float(weight)
    s5.OUT = OUT / f"sim_w{weight}"
    s5.OUT.mkdir(parents=True, exist_ok=True)
    s5.Run = s6.Run6  # /init 이 새 Run 을 만들 때도 이 클래스를 쓰게
    s6.setup(name, "evade")
    print(f"[{name}, REAR_W {ev.REAR_W}] port {s5.PORT} / 기록 {s5.OUT}", flush=True)
    s5.app.run(host="0.0.0.0", port=s5.PORT, threaded=True)


def load_runs():
    if not RUNS.exists():
        return []
    return [json.loads(x) for x in RUNS.read_text(encoding="utf-8").splitlines() if x]


def run(weights, seeds, names=None):
    names = names or list(json.loads(SCENARIOS.read_text(encoding="utf-8")))
    done = {(r["name"], r["w"], r["seed"]) for r in load_runs()}
    jobs = [(n, w, s) for s in seeds for n in names for w in weights if (n, w, s) not in done]
    print(f"{len(jobs)}판 (이미 한 판 {len(done)})", flush=True)
    t0 = time.time()
    with (
        open(RUNS, "a", encoding="utf-8") as fp,
        ProcessPoolExecutor(WORKERS, max_tasks_per_child=1) as ex,
    ):
        futures = {ex.submit(play, j): j for j in jobs}
        for k, f in enumerate(as_completed(futures), 1):
            try:
                fp.write(json.dumps(f.result(), ensure_ascii=False) + "\n")
                fp.flush()
            except Exception as e:  # noqa: BLE001
                print("!!", futures[f], repr(e), flush=True)
            if k % 25 == 0 or k == len(jobs):
                print(f"{k}/{len(jobs)}판, {time.time() - t0:.0f}초", flush=True)


def apart(p, q):
    return math.dist(p["spot"], q["spot"]) + abs(p["trigger_m"] - q["trigger_m"])


def split():
    """위치 나누기 -> (고르기용, 확인용). 1단계(M4_weight)에서 본 위치와의 거리로. 12 ~ 15 m 는 어느 쪽에도 안 씀"""
    new = json.loads(SCENARIOS.read_text(encoding="utf-8"))
    old = json.loads((OUT.parent / "M4_weight" / "scenarios.json").read_text(encoding="utf-8"))
    far = {k: min(apart(v, o) for o in old.values()) for k, v in new.items()}
    return [k for k, f in far.items() if f < 12], [k for k, f in far.items() if f >= 15]


def areas(names, scenarios):
    """가까운 위치는 결과가 비슷함 -> 10 m 안으로 이어지는 것끼리 한 구역 (오차 계산 단위)"""
    left, out = set(names), []
    while left:
        todo, group = [left.pop()], []
        while todo:
            a = todo.pop()
            group.append(a)
            near = {b for b in left if apart(scenarios[a], scenarios[b]) < 10}
            left -= near
            todo += near
        out.append(group)
    return out


def compare(names):
    """위치마다 평균 낸 뒤, 벌점 0 과의 차이와 95% 범위 (구역을 다시 뽑는 부트스트랩)"""
    import numpy as np

    scenarios = json.loads(SCENARIOS.read_text(encoding="utf-8"))
    rows = [r for r in load_runs() if r["name"] in set(names) and r["w"] != "base"]
    weights = sorted({r["w"] for r in rows}, key=float)
    cell = defaultdict(list)
    for r in rows:
        cell[r["name"], r["w"]].append(r)
    names = [n for n in names if all((n, w) in cell for w in weights)]
    groups = areas(names, scenarios)
    rng = np.random.default_rng(0)
    picks = [rng.integers(0, len(groups), len(groups)) for _ in range(4000)]
    print(f"위치 {len(names)}곳, 구역 {len(groups)}개")
    keys = {
        "피해": lambda r: r.get("damage") or 0,
        "맞은 비율": lambda r: bool(r.get("hits")),
        "후면 노출": lambda r: r.get("rear") or 0,
        "전체 노출": lambda r: r.get("exposed") or 0,
        "도착": lambda r: r.get("arrive") or 0,
        "발사": lambda r: r.get("shots") or 0,
        "장애물 닿음": lambda r: (r.get("rub_s") or 0) > 0,
    }
    for label, f in keys.items():
        per = {w: {n: np.mean([f(r) for r in cell[n, w]]) for n in names} for w in weights}
        line = []
        for w in weights:
            text = f"{w}: {np.mean(list(per[w].values())):.3f}"
            if w != weights[0]:
                diff = [np.array([per[w][n] - per[weights[0]][n] for n in g]) for g in groups]
                tot, cnt = np.array([x.sum() for x in diff]), np.array([len(x) for x in diff])
                boot = [tot[p].sum() / cnt[p].sum() for p in picks]
                lo, hi = np.percentile(boot, [2.5, 97.5])
                text += f" ({tot.sum() / cnt.sum():+.3f} [{lo:+.3f}, {hi:+.3f}])"
            line.append(text)
        print(f"{label:8s}", " | ".join(line))


def mean(rows, key):
    v = [r[key] for r in rows if r.get(key) is not None]
    return sum(v) / len(v) if v else float("nan")


def report():
    rows, by = load_runs(), defaultdict(dict)
    for r in rows:
        by[r["name"], r["seed"]][r["w"]] = r
    weights = sorted(
        {r["w"] for r in rows}, key=lambda w: (w == "base", float(w) if w != "base" else 0)
    )
    full = {k: v for k, v in by.items() if len(v) == len(weights)}
    print(f"모든 벌점으로 돌린 조건 {len(full)}개 (위치 {len({k[0] for k in full})}곳)")
    print(
        "| 벌점 | 후면 노출 | 전체 노출 | 도착 | 최근접 m | 발사 | 맞은 판 | 후면 피격 | 피해 | 도착해 숨음 | 닿은 판 | 멈춘 판 | 진지 바꿈 |"
    )
    print("| --- " * 13 + "|")
    for w in weights:
        g = [v[w] for v in full.values()]
        print(
            f"| {w} | {mean(g, 'rear'):.2f} | {mean(g, 'exposed'):.2f} | {mean(g, 'arrive'):.1f} | {mean(g, 'nearest'):.0f} "
            f"| {mean(g, 'shots'):.2f} | {sum(bool(r.get('hits')) for r in g)} | {sum(h == '후면' for r in g for h in r.get('hits', []))} "
            f"| {mean(g, 'damage'):.2f} | {sum(r['outcome'] in ('success', 'hit', 'unknown') and r.get('cp') is not None for r in g)}/{len(g)} "
            f"| {sum((r.get('rub_s') or 0) > 0 for r in g)} | {sum((r.get('stops') or 0) > 0 for r in g)} | {mean(g, 'switches'):.2f} |"
        )


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "make":
        make(int(a[1]), float(a[2]) if len(a) > 2 else None)
    elif a[0] == "run":
        run(
            a[1].split(","),
            [int(s) for s in a[2].split(",")],
            split()[a[3] == "check"]
            if len(a) > 3 and a[3] in ("tune", "check")
            else a[3].split(",")
            if len(a) > 3
            else None,
        )
    elif a[0] == "serve":
        serve(a[1], a[2])
    elif len(a) > 1:
        compare(split()[a[1] == "check"])
    else:
        report()
