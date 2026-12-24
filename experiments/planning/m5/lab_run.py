# ============================================================
# 셀49-3: experiments/planning/m5/lab_run.py  (M5 케이스 실험 실행: 경로 방식별로 무작위 여러 판 -> 표 + 비교 그림 1장)
#   python -m experiments.planning.m5.lab_run c1 --seeds 10
#   결과: logs/M5/lab_<케이스>_<시각>/ 에 summary.csv, runs.csv, cases.png (시드 여러 개를 한 장에) (위험 지도 실행 그림은 안 만듦: 사용자 요청으로 멈춤)
# ============================================================
import argparse
import csv
import time

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from experiments.planning.m5 import lab
from tank_autonomy.decide.planning.common.terrain import ROOT
from tank_autonomy.decide.planning.common.water import water_mask

plt.rcParams["font.family"] = "Malgun Gothic"
plt.rcParams["axes.unicode_minus"] = False
MODES = ("shortest", "static", "watch")
NAMES = {
    "shortest": "순수 최단",
    "static": "고정 위험 회피",
    "watch": "멀리서 보고 L1 피함",
    "near": "앞 35m만 봄(예전)",
    "dynamic": "실시간 재계획",
}
COLORS = {"shortest": "k", "static": "tab:blue", "watch": "tab:red", "dynamic": "tab:orange"}


def panel(ax, L, runs, seed):
    c = L.case
    ax.imshow(L.R.H.T, origin="lower", cmap="gray", extent=(0, 300, 0, 300), alpha=0.45)
    ax.imshow(
        np.ma.masked_where(~water_mask().T, np.ones((300, 300))),
        origin="lower",
        cmap="Blues",
        vmin=0,
        vmax=1.5,
        extent=(0, 300, 0, 300),
        alpha=0.6,
    )
    im = ax.imshow(
        np.ma.masked_where(L.static <= 0, L.static).T * 100,
        origin="lower",
        cmap="YlOrRd",
        extent=(0, 300, 0, 300),
        alpha=0.45,
        vmin=0,
        vmax=60,
    )
    for o in L.objs:
        b = lab.pf.box(o)
        ax.add_patch(
            plt.Rectangle(
                (b.x_min, b.z_min), b.x_max - b.x_min, b.z_max - b.z_min, color="saddlebrown", lw=0
            )
        )
    ax.add_patch(
        plt.Polygon(c.poly, fill=False, color="purple", lw=1.5)
        if c.poly
        else plt.Circle(c.center, c.radius, fill=False, color="purple", lw=1.5)
    )
    t_end = max((r["t"] or lab.LIMIT) for r in runs.values())
    et = np.array(next(iter(runs.values()))["etrack"])
    et = et[et[:, 0] <= t_end]
    ax.scatter(et[:, 1], et[:, 2], c=et[:, 0], cmap="cool", s=3, zorder=3)
    ax.plot(et[0, 1], et[0, 2], "o", color="purple", ms=6)
    for m, r in runs.items():
        tr = np.array(r["track"])
        ax.plot(
            tr[:, 1],
            tr[:, 2],
            color=COLORS[m],
            lw=1.8,
            label=f"{NAMES[m]}: L1 {r['L1']:.1f}s, "
            + (f"{r['t']:.0f}s 도착" if r["t"] else "도착 못 함"),
        )
        l1 = tr[tr[:, 3] == 3]
        ax.plot(l1[:, 1], l1[:, 2], "x", color=COLORS[m], ms=6, mew=1.5, zorder=4)
    ax.plot(*c.start, "b^", ms=10)
    ax.plot(*c.finish, "b*", ms=12)
    ax.set_xlim(0, 300), ax.set_ylim(0, 300)
    ax.set_xticks(range(0, 301, 50)), ax.set_yticks(range(0, 301, 50)), ax.grid(alpha=0.3)
    ax.legend(loc="lower left", fontsize=7)
    ax.set_title(f"시드 {seed}: 적 움직임(하늘색 -> 분홍 = 시간), x = 실제 L1", fontsize=9)
    return im


def draw(L, by_seed, out):
    n = len(by_seed)
    cols = min(3, n)
    rows = (n + cols - 1) // cols
    fig, axs = plt.subplots(rows, cols, figsize=(6.2 * cols, 6.2 * rows), squeeze=False)
    for ax, (seed, runs) in zip(axs.ravel(), by_seed.items()):
        im = panel(ax, L, runs, seed)
    for ax in axs.ravel()[n:]:
        ax.axis("off")
    fig.colorbar(
        im, ax=axs.ravel().tolist(), shrink=0.5, label="그 칸을 맞힐 수 있는 적 자리 비율 (%)"
    )
    fig.suptitle(f"케이스 {L.case.name}: {L.case.note} / 보라 원 = 적 영역", fontsize=13)
    fig.savefig(out, dpi=70, bbox_inches="tight")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("case", nargs="?", default="c1")
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--modes", default=",".join(MODES))
    ap.add_argument("--draw", type=int, default=6, help="그림에 넣을 시드 수")
    ap.add_argument("--quiet", action="store_true", help="판마다 상태 설명을 안 찍음 (요약만)")
    a = ap.parse_args()
    modes = a.modes.split(",")
    L = lab.Lab(lab.CASES[a.case])
    out = ROOT / "logs" / "M5" / f"lab_{a.case}_{time.strftime('%m%d_%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)
    rows, by_seed = [], {}
    for seed in range(a.seeds):
        for m in modes:
            t0 = time.time()
            if not a.quiet:
                print(f"\n===== {a.case} 시드 {seed} / {NAMES[m]} =====", flush=True)
            r = L.run(m, seed=seed, log=not a.quiet)
            rows.append(
                {
                    "mode": m,
                    "seed": seed,
                    "F1": r["F1"],
                    "L1": r["L1"],
                    "L2": r["L2"],
                    "L3": r["L3"],
                    "seen": r["seen"],
                    "t": r["t"] or np.nan,
                    "len": r["len"],
                    "waits": r["n_wait"],
                    "wait": r["wait"],
                }
            )
            if seed < a.draw:
                by_seed.setdefault(seed, {})[m] = {k: r[k] for k in ("track", "etrack", "L1", "t")}
            print(
                f"[결과] [{a.case} 시드 {seed}] {NAMES[m]:8s} 바라보는쪽L1 {r['F1']:4.1f}초 포신L1 {r['L1']:4.1f}초 L2 {r['L2']:4.1f}초 적 봄 {r['seen']:4.1f}초 "
                f"도착 {r['t'] or float('nan'):5.1f}초 길 {r['len']:4.0f} m 기다림 {r['n_wait']}번 ({time.time() - t0:.0f}초 걸림)",
                flush=True,
            )
    with open(out / "runs.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"\n[요약] 케이스 {a.case}, {a.seeds}판")
    with open(out / "summary.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "방식",
                "바라보는쪽 L1 0초 판",
                "바라보는쪽 L1 평균",
                "L1 0초 판 비율",
                "L1 평균(초)",
                "L1 최대",
                "L2 평균",
                "적 본 시간 평균",
                "도착 평균(초)",
                "길 평균(m)",
                "기다림 평균",
            ]
        )
        for m in modes:
            R = [x for x in rows if x["mode"] == m]
            g = lambda k: np.array([x[k] for x in R], float)  # noqa: B023
            line = [
                NAMES[m],
                f"{(g('F1') == 0).mean() * 100:.0f}%",
                f"{g('F1').mean():.1f}",
                f"{(g('L1') == 0).mean() * 100:.0f}%",
                f"{g('L1').mean():.1f}",
                f"{g('L1').max():.1f}",
                f"{g('L2').mean():.1f}",
                f"{g('seen').mean():.1f}",
                f"{np.nanmean(g('t')):.1f}",
                f"{g('len').mean():.0f}",
                f"{g('waits').mean():.1f}",
            ]
            w.writerow(line)
            print("  " + " | ".join(line))
    if by_seed:
        draw(L, by_seed, out / "cases.png")
    print(f"[저장] {out}")


if __name__ == "__main__":
    main()
