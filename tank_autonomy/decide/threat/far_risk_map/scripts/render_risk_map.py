"""위험도 지도 시각화·재생.

  python scripts/render_risk_map.py [--in results/risk_map/demo] [--fps 4] [--png 0,15,30] [--show]

  --in 아래 frames.npz → risk_map.gif (전체 재생), frame_XXX.png (선택 프레임)
  --show  창에서 재생 (슬라이더·재생/정지·←/→ 키)
그림: 왼쪽 최종 지도 R (0~1), 오른쪽 위 현재 R0, 오른쪽 아래 미래 통합 R_F. 회색 = 장애물 칸(보정 후), 빗금 = 판정 보류 칸.
"""
import argparse
import io
import math
import os

import numpy as np

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))


def load(path):
    f = np.load(os.path.join(path, "frames.npz"), allow_pickle=True)
    return {k: f[k] for k in f.files}


def setup(backend=None):
    import matplotlib
    if backend:
        matplotlib.use(backend)
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = "Malgun Gothic"
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams["hatch.linewidth"] = 0.4
    plt.rcParams["hatch.color"] = "#444444"
    return matplotlib, plt


class Painter:
    def __init__(self, D, plt):
        from matplotlib.colors import ListedColormap
        self.D, self.plt = D, plt
        self.fig = plt.figure(figsize=(13.0, 8.0), dpi=90)
        gs = self.fig.add_gridspec(2, 2, width_ratios=[2.0, 1.0], left=0.05, right=0.98, top=0.90, bottom=0.07,
                                   wspace=0.12, hspace=0.22)
        self.ax = self.fig.add_subplot(gs[:, 0])
        self.ax0 = self.fig.add_subplot(gs[0, 1])
        self.axf = self.fig.add_subplot(gs[1, 1])
        ext = [0, 300, 0, 300]
        area = [float(v) for v in D["area"]]
        occ = np.ma.masked_where(~D["occupied"], np.ones_like(D["occupied"], float))
        gray = ListedColormap(["#2f4f6f"])
        cm = plt.get_cmap("YlOrRd").copy()
        cm.set_under("white")
        self.ims = []
        for a, key, ttl in ((self.ax, "risk", "최종 위험도 R"), (self.ax0, "r0", "현재 R0"), (self.axf, "rf", "미래 통합 R_F (τ 4.5 s)")):
            im = a.imshow(D[key][0] / 255.0, origin="lower", extent=ext, cmap=cm, vmin=1e-3, vmax=1.0, interpolation="nearest")
            a.imshow(occ, origin="lower", extent=ext, cmap=gray, interpolation="nearest", zorder=2)
            a.set_title(ttl, fontsize=10)
            a.add_patch(plt.Rectangle((area[0], area[2]), area[1] - area[0], area[3] - area[2], fill=False, ls="--", lw=0.8, ec="#3a7bd5"))
            self.ims.append((im, key))
        self.ax.set_xlim(0, 300); self.ax.set_ylim(0, 300)
        self.ax.set_xlabel("x (m)"); self.ax.set_ylabel("z (m)")
        for a in (self.ax0, self.axf):
            a.set_xlim(-10, 160); a.set_ylim(-10, 180); a.tick_params(labelsize=7)
        self.fig.colorbar(self.ims[0][0], ax=self.ax, fraction=0.035, pad=0.01, label="위험도 점수 (확률 아님)")
        self.dyn = []
        self.title = self.fig.suptitle("", fontsize=12, fontweight="bold", y=.988)
        self.detail = self.fig.text(.5, .932, "", ha="center", fontsize=10, color="#24445c")

    def draw(self, k):
        D, plt = self.D, self.plt
        for art in self.dyn:
            art.remove()
        self.dyn = []
        for im, key in self.ims:
            im.set_data(D[key][k] / 255.0)
        n = D["occupied"].size
        hold = np.unpackbits(D["hold"][k])[:n].reshape(D["occupied"].shape)
        if hold.any():
            self.dyn.append(self.ax.contourf(np.arange(300) + 0.5, np.arange(300) + 0.5, hold.astype(float), levels=[0.5, 1.5],
                                             colors="none", hatches=["//"], extend="neither"))
        tx, tz, tm = D["truth"][k]
        ox, oz = D["own"][k]
        reps0, repsF, em = D["reps0"][k], D["repsF"][k], D["e18_mean"][k]
        for a, big in ((self.ax, True), (self.ax0, False), (self.axf, False)):
            if a is not self.ax0 and len(repsF):
                self.dyn.append(a.scatter(repsF[:, 1], repsF[:, 2], s=8 + 120 * repsF[:, 3] if big else 6, c=repsF[:, 0],
                                          cmap="cool", vmin=1, vmax=10, edgecolors="none", alpha=0.8, zorder=4))
            if a is not self.axf and len(reps0):
                self.dyn.append(a.scatter(reps0[:, 0], reps0[:, 1], s=30, marker="s", facecolors="none", edgecolors="#00e5ff",
                                          lw=1.2, zorder=5))
            if len(em) and big:
                self.dyn += a.plot(em[:, 1], em[:, 2], "-", color="#7fdbff", lw=1.0, zorder=4)
            self.dyn += a.plot([tx], [tz], "x", color="#00ff66", ms=9 if big else 6, mew=2.2, zorder=6)
            if not np.isnan(D["obs"][k][0]):
                self.dyn += a.plot([D["obs"][k][0]], [D["obs"][k][1]], "o", mfc="none", mec="#00ff66", ms=10 if big else 6, zorder=6)
        mz = D["muzzle"][k]
        mode = str(D["mode"][k]) if "mode" in D else "legacy"
        if not np.isnan(mz):
            L = 40.0
            ex, ez = reps0[0][:2] if len(reps0) else (tx, tz)
            self.dyn.append(self.ax.annotate("", xy=(ex + L * math.sin(math.radians(mz)), ez + L * math.cos(math.radians(mz))),
                                             xytext=(ex, ez), arrowprops=dict(arrowstyle="->", color="#006b40", lw=2), zorder=7))
        elif mode == "toward_own" and len(reps0):
            ex, ez = reps0[np.argmax(reps0[:, 2]), :2]
            self.dyn.append(self.ax.annotate("", xy=(ox, oz), xytext=(ex, ez),
                arrowprops=dict(arrowstyle="-|>", ls="--", color="#4933ac", lw=1.8), zorder=7))
        self.dyn += self.ax.plot([ox], [oz], "^", color="#3a7bd5", ms=10, mec="white", zorder=7)
        if k == 0:
            from matplotlib.lines import Line2D
            from matplotlib.patches import Patch
            h = [Line2D([], [], marker="x", ls="", color="#00ff66", mew=2, label="적 진실 위치 (합성)"),
                 Line2D([], [], marker="o", ls="", mfc="none", mec="#00ff66", label="적 관측 (E01)"),
                 Line2D([], [], color="#006b40", label="관측 포구 방향" if mode != "legacy" else "저장된 포구 방향"),
                 Line2D([], [], color="#4933ac", ls="--", label="아군 방향 가정 (대표 1개)"),
                 Line2D([], [], marker="s", ls="", mfc="none", mec="#00e5ff", label="현재 시점 표본 (앵커)"),
                 Line2D([], [], marker="o", ls="", color="#c050ff", label="미래 표본 (색 = 1~10 s)"),
                 Line2D([], [], color="#7fdbff", label="E18 평균 경로"),
                 Line2D([], [], marker="^", ls="", color="#3a7bd5", label="아군 입력 위치"),
                 Patch(fc="#2f4f6f", label="장애물 칸 (보정 +3 m)"), Patch(fc="none", hatch="////", label="판정 보류 (상한 사용)"),
                 Line2D([], [], color="#3a7bd5", ls="--", label="적 이동 범위 AREA")]
            self.ax.legend(handles=h, loc="upper right", fontsize=7.5, framealpha=0.85)
        st = str(D["status"][k])
        seen = not np.isnan(D["obs"][k][0])
        desc = {"no_track":"미탐지 · 점수 미정", "toward_own":"미관측 · 아군 방향 가정",
                "observed":"관측 · E07 사용", "unknown":"아군 위치 없음"}.get(mode, "기존 기록")
        self.title.set_text(f"LONGDIST2     |     합성 위험도 지도     ·     {D['t'][k]:.1f}초     |     {desc}")
        value = "—" if st == "NO_KNOWN_THREAT" else f"{D['risk'][k,int(oz),int(ox)]/255:.2f}"
        self.detail.set_text(f"{st}     ·     아군 (x, z) = ({ox:.1f}, {oz:.1f}) m     ·     아군 칸 점수 {value}     ·     1 m 격자")

    def png(self):
        buf = io.BytesIO()
        self.fig.savefig(buf, format="png")
        buf.seek(0)
        return buf


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--in", dest="inp", default=os.path.join(ROOT, "results", "risk_map", "demo"))
    ap.add_argument("--fps", type=float, default=3.0)
    ap.add_argument("--png", default="", help="PNG로 저장할 프레임 번호 (쉼표). 비우면 4장 자동")
    ap.add_argument("--show", action="store_true")
    a = ap.parse_args()
    D = load(a.inp)
    N = len(D["t"])
    if a.show:
        matplotlib, plt = setup()
        from matplotlib.widgets import Button, Slider
        P = Painter(D, plt)
        P.fig.subplots_adjust(bottom=0.12)
        sax = P.fig.add_axes([0.10, 0.02, 0.6, 0.025])
        bax = P.fig.add_axes([0.74, 0.012, 0.07, 0.04])
        sl = Slider(sax, "프레임", 0, N - 1, valinit=0, valstep=1)
        bt = Button(bax, "재생/정지")
        state = {"play": False}
        sl.on_changed(lambda v: (P.draw(int(v)), P.fig.canvas.draw_idle()))
        bt.on_clicked(lambda e: state.__setitem__("play", not state["play"]))
        timer = P.fig.canvas.new_timer(interval=int(1000 / a.fps))
        timer.add_callback(lambda: state["play"] and sl.set_val((int(sl.val) + 1) % N))
        timer.start()

        def key(e):
            if e.key in ("right", "left"):
                sl.set_val(min(N - 1, max(0, int(sl.val) + (1 if e.key == "right" else -1))))
            elif e.key == " ":
                state["play"] = not state["play"]
        P.fig.canvas.mpl_connect("key_press_event", key)
        P.draw(0)
        plt.show()
        return
    matplotlib, plt = setup("Agg")
    from PIL import Image
    P = Painter(D, plt)
    picks = [int(x) for x in a.png.split(",") if x.strip()] if a.png else sorted({0, N // 4, N // 2, (3 * N) // 4, N - 1})
    imgs = []
    for k in range(N):
        P.draw(k)
        buf = P.png()
        imgs.append(Image.open(buf).convert("P", palette=Image.ADAPTIVE, colors=128))
        if k in picks:
            with open(os.path.join(a.inp, f"frame_{k:03d}.png"), "wb") as f:
                f.write(buf.getvalue())
    imgs[0].save(os.path.join(a.inp, "risk_map.gif"), save_all=True, append_images=imgs[1:], duration=int(1000 / a.fps), loop=0)
    print(f"저장: {os.path.join(a.inp, 'risk_map.gif')} ({N} 프레임), PNG {picks}")


if __name__ == "__main__":
    main()
