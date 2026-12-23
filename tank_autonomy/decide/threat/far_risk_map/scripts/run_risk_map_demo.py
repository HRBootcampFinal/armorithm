"""원거리 동적 위험도 지도 MVP 데모 (합성 데이터, LONGDIST2, 1:1).

  python scripts/run_risk_map_demo.py [--duration 60] [--dt 1.0] [--seed 7] [--out results/risk_map/demo]

출력 (--out 아래)
  frames.npz        시각화·재생용: t, risk(uint8, N×300×300), r0, rf, hold, 적 진실·관측·대표 표본, 아군, 상태
  path_team/        경로팀 전달 메시지 (c104.risk_map/1 초안) 프레임별 JSON + latest.json
  summary.json      프레임별 상태·통계·시간
그다음 scripts/render_risk_map.py로 GIF·PNG·재생 창을 만든다.
"""
import argparse
import json
import os
import sys
import time

import numpy as np

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "src"))

from risk_map import config  # noqa: E402
from risk_map import export as EX  # noqa: E402
from risk_map.engine import RiskMapEngine  # noqa: E402
from risk_map.synthetic import SyntheticScenario  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=os.path.join(ROOT, "config", "risk_map_v0.1.json"))
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--dt", type=float, default=1.0, help="판단 주기 (s). 시나리오 내부는 0.5 s")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--own-xz", type=float, nargs=2, metavar=("X", "Z"), help="아군 위치 고정 (기본은 합성 이동)")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "risk_map", "demo"))
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, "path_team"), exist_ok=True)
    rm = config.load(a.config)
    eng = RiskMapEngine(rm)
    if a.own_xz is not None and not eng.cache.in_map(*a.own_xz):
        ap.error("--own-xz must be inside the map")
    sc = SyntheticScenario(eng.ctx.occupied, seed=a.seed, duration_s=a.duration, step_s=0.5)
    every = max(1, int(round(a.dt / 0.5)))
    rec = {k: [] for k in ("t", "risk", "r0", "rf", "hold", "truth", "obs", "muzzle", "own", "status", "reps0", "repsF",
                           "e18_mean")}
    summ = []
    for i in range(sc.n):
        s = sc.step_at(i)                 # 관측·E18 갱신은 0.5 s마다 (판단 주기와 별개)
        if i % every:
            continue
        own = s["own"] if a.own_xz is None else a.own_xz
        t0 = time.perf_counter()
        r = eng.update(s["t"], s["obs"], s["e18"], own_xz=own)
        ms = (time.perf_counter() - t0) * 1e3
        r.basis["own_source"] = "synthetic" if a.own_xz is None else "fixed"
        msg = EX.encode(r, rm, eng.ctx.map_sha256)
        txt = EX.dumps(msg)
        json_ms = (time.perf_counter() - t0) * 1e3
        with open(os.path.join(a.out, "path_team", f"risk_{r.seq:04d}.json"), "w", encoding="utf-8") as f:
            f.write(txt)
        with open(os.path.join(a.out, "path_team", "latest.json"), "w", encoding="utf-8") as f:
            f.write(txt)
        tr = s["truth"]
        rec["t"].append(s["t"])
        for k in ("risk", "r0", "rf"):
            rec[k].append(np.clip(np.rint(np.asarray(getattr(r, k), float) * 255), 0, 255).astype(np.uint8))
        rec["hold"].append(np.packbits(r.hold))
        rec["truth"].append([tr["x"], tr["z"], tr["muzzle"]])
        rec["obs"].append([np.nan] * 2 if s["obs"] is None else [s["obs"]["x"], s["obs"]["z"]])
        rec["muzzle"].append(np.nan if r.basis.get("muzzle_az_deg") is None else r.basis["muzzle_az_deg"])
        rec["own"].append(r.basis["own_xz"])
        rec.setdefault("mode", []).append(r.basis.get("muzzle_mode", "no_track"))
        rec["status"].append(r.status)
        sl = r.slices or [(0.0, [])]
        rec["reps0"].append(np.array(sl[0][1], float).reshape(-1, 3))
        rec["repsF"].append(np.array([[dt, x, z, w] for dt, reps in sl[1:] for x, z, w in reps], float).reshape(-1, 4))
        pts = (s["e18"] or {}).get("points") or []
        rec["e18_mean"].append(np.array([[p["dt"], p["x"], p["z"], p["radius95"]] for p in pts], float).reshape(-1, 4))
        st = {"seq": r.seq, "t": s["t"], "status": r.status, "seen": s["obs"] is not None,
              "k0_source": r.basis.get("k0_source"), "e18_mode": r.basis.get("e18_mode"),
              "own_xz": r.basis["own_xz"], "muzzle_mode": rec["mode"][-1], "through_json_ms": round(json_ms, 1),
              "hourglass_k0": r.basis.get("hourglass_k0"), "muzzle_az": r.basis.get("muzzle_az_deg"),
              "risk_max": round(float(r.risk.max()), 3), "risk_mean": round(float(r.risk.mean()), 4),
              "cells_gt_0.5": int((r.risk > 0.5).sum()), "cells_gt_0": int((r.risk > 0).sum()),
              "hold_cells": int(r.hold.sum()), "anchor_evals": r.timing_ms.get("n_anchor_evals"),
              "update_ms": round(ms, 1), "json_bytes": len(txt)}
        summ.append(st)
        print(f"t {s['t']:5.1f} {r.status:16s} seen {int(st['seen'])} k0 {st['k0_source']!s:9s} "
              f"max {st['risk_max']:.2f} >0.5 {st['cells_gt_0.5']:6d} hold {st['hold_cells']:6d} "
              f"evals {st['anchor_evals']!s:4s} {ms:7.0f} ms", flush=True)
    obj = lambda L: np.array(L, dtype=object)  # noqa: E731
    np.savez_compressed(os.path.join(a.out, "frames.npz"), t=np.array(rec["t"]), risk=np.stack(rec["risk"]),
                        r0=np.stack(rec["r0"]), rf=np.stack(rec["rf"]), hold=np.stack(rec["hold"]),
                        truth=np.array(rec["truth"]), obs=np.array(rec["obs"]), muzzle=np.array(rec["muzzle"]),
                        own=np.array(rec["own"]), status=np.array(rec["status"]), reps0=obj(rec["reps0"]),
                        repsF=obj(rec["repsF"]), e18_mean=obj(rec["e18_mean"]), occupied=eng.ctx.occupied, area=np.array(rm["e18"]["area"], float),
                        mode=np.array(rec["mode"]), heights=eng.ctx.heights)
    upd = [s["update_ms"] for s in summ if s["status"] == "OK"]
    out = {"config": os.path.relpath(a.config, ROOT), "duration_s": a.duration, "dt_s": a.dt, "seed": a.seed,
           "map_sha256": eng.ctx.map_sha256, "obstacle_offset_m": eng.ctx.offset_m,
           "hit_model": eng.hit.describe(), "anchor_cache": {"dir": eng.cache.dir, "built_now": eng.cache.builds},
           "update_ms_ok": {"median": float(np.median(upd)) if upd else None, "max": float(np.max(upd)) if upd else None},
           "frames": summ}
    with open(os.path.join(a.out, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print(f"저장: {a.out}  (갱신 중앙값 {out['update_ms_ok']['median']} ms)")


if __name__ == "__main__":
    main()
