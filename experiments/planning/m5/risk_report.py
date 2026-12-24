# ============================================================
# 셀48-2: experiments/planning/m5/risk_report.py  (M5-3 위험 지도 기록 -> 그림)
#  - 실행마다 enemy_m5_run 이 RiskRecorder 로 틱마다 위험 지도(tank_autonomy/decide/planning/m5/risk)를 계산해서 risk.npz 로 저장하고, 끝날 때 이 그림을 만듦
#      risk_anim.gif   : 모든 틱 (빨강 L1, 주황 L2, 노랑 L3, 회색 = 적 영역, 검정 = 집·바위·나무)
#      risk_frames.png : 8장 모음 (보임 / 가려짐 바뀔 때 포함)
#      risk_summary.png: 칸마다 L1 이었던 시간 비율 + 우리 경로를 그 자리 단계로 색칠 + 시간에 따른 우리 자리 단계
#  - 다시 그리기: python -m experiments.planning.m5.risk_report logs/M5/risk_<시각>/risk.npz
# ============================================================
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from tank_autonomy.decide.planning.m5 import world as w
from tank_autonomy.decide.planning.m5.risk import AREA_CODE, N

SCALE = 2
COL = {1: (255, 214, 64), 2: (255, 140, 30), 3: (220, 30, 30)}
NAME = {0: "안전", 1: "L3", 2: "L2", 3: "L1"}
FONT_PATH = "C:/Windows/Fonts/malgun.ttf"


def _font(size):
    try:
        return ImageFont.truetype(FONT_PATH, size)
    except OSError:
        return ImageFont.load_default()


def _base(H, block):
    """지형 음영 (회색) + 물체 (검정) -> RGB [z 위가 북쪽]"""
    gz, gx = np.gradient(H.T)
    shade = np.clip(0.75 + 0.25 * (-gx - gz) / 2, 0.45, 1.0)
    rgb = np.repeat((shade * 235)[..., None], 3, axis=2)
    rgb[(block - H).T > 0.5] = (25, 25, 25)
    return rgb


def _frame(base, lv, info, trail, font):
    rgb = base.copy()
    L = lv.T
    for k, c in COL.items():
        m = L == k
        rgb[m] = rgb[m] * 0.35 + np.array(c) * 0.65
    rgb[L == AREA_CODE] = rgb[L == AREA_CODE] * 0.5 + np.array((120, 120, 140)) * 0.5
    img = Image.fromarray(np.flipud(rgb).astype(np.uint8)).resize(
        (N * SCALE, N * SCALE), Image.NEAREST
    )
    d = ImageDraw.Draw(img)

    def P(p):
        return p[0] * SCALE, (N - p[1]) * SCALE

    if len(trail) > 1:
        d.line([P(p) for p in trail], fill=(30, 90, 255), width=2)
    for q, col in ((w.START, (255, 255, 255)), (w.FINISH, (255, 255, 0))):
        x, y = P(q)
        d.rectangle((x - 5, y - 5, x + 5, y + 5), outline=(0, 0, 0), fill=col)
    us = info["us"]
    if us is not None and not np.isnan(us[0]):
        x, y = P(us)
        d.ellipse(
            (x - 6, y - 6, x + 6, y + 6), fill=(30, 90, 255), outline=(255, 255, 255), width=2
        )
    e, g = info["used"], info["gun"]
    if e is not None and not np.isnan(e[0]):
        x, y = P(e)
        r = 7 if info["seen"] else 6
        d.ellipse(
            (x - r, y - r, x + r, y + r),
            fill=(0, 0, 0) if info["seen"] else None,
            outline=(0, 0, 0),
            width=2,
        )
        if not np.isnan(g):
            a = np.radians(g)
            d.line(
                (x, y, x + 40 * SCALE * np.sin(a), y - 40 * SCALE * np.cos(a)),
                fill=(0, 0, 0),
                width=3,
            )
    tr = info.get("true")
    if tr is not None and not info["seen"] and not np.isnan(tr[0]):
        x, y = P(tr)
        d.ellipse((x - 3, y - 3, x + 3, y + 3), fill=(120, 120, 120))  # 실제 위치 (계산에는 안 씀)
    state = "보임" if info["seen"] else f"가려짐 {info['dt']:.1f}초 (예측)"
    d.rectangle((0, 0, N * SCALE, 30), fill=(255, 255, 255))
    d.text(
        (6, 4),
        f"{info['t']:5.1f}초  적 {state}  우리 자리 {NAME[int(info['our'])]}",
        fill=(0, 0, 0),
        font=font,
    )
    return img


def render(npz, out_dir=None):
    npz = Path(npz)
    out = Path(out_dir) if out_dir else npz.parent
    D = np.load(npz)
    LV, T, US, USED, GUN, SEEN, DT, OUR, TRUE = (
        D[k] for k in ("lv", "t", "us", "used", "gun", "seen", "dt", "our", "true")
    )
    if not len(T):
        print("[위험 그림] 기록 없음")
        return None
    base = _base(D["H"], D["block"])
    font = _font(16)
    frames = []
    for i in range(len(T)):
        info = {
            "t": T[i],
            "us": US[i],
            "used": USED[i],
            "gun": GUN[i],
            "seen": bool(SEEN[i]),
            "dt": DT[i],
            "our": OUR[i],
            "true": TRUE[i],
        }
        frames.append(_frame(base, LV[i], info, US[: i + 1][~np.isnan(US[: i + 1, 0])], font))
    small = [f.resize((N + N // 2, N + N // 2)) for f in frames]
    small[0].save(
        out / "risk_anim.gif",
        save_all=True,
        append_images=small[1:],
        duration=int(max(100, np.median(np.diff(T)) * 1000) if len(T) > 1 else 500),
        loop=0,
    )

    pick = list(np.linspace(0, len(T) - 1, 8).astype(int))
    flips = [i for i in range(1, len(T)) if SEEN[i] != SEEN[i - 1]]
    for k, i in enumerate(flips[:4]):
        pick[1 + 2 * k] = i
    pick = sorted(set(pick))[:8]
    cw = N * SCALE // 2
    sheet = Image.new("RGB", (cw * 4, cw * ((len(pick) + 3) // 4)), "white")
    for k, i in enumerate(pick):
        sheet.paste(frames[i].resize((cw, cw)), ((k % 4) * cw, (k // 4) * cw))
    sheet.save(out / "risk_frames.png")

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    plt.rcParams["font.family"] = "Malgun Gothic"
    dtk = np.r_[np.diff(T), np.median(np.diff(T)) if len(T) > 1 else 0.6]
    L1share = ((LV == 3) * dtk[:, None, None]).sum(0) / max(T[-1] - T[0] + dtk[-1], 1e-6)
    L1share = np.where(LV[0] == AREA_CODE, np.nan, L1share)
    fig, axs = plt.subplots(1, 3, figsize=(19, 6), gridspec_kw={"width_ratios": [1, 1, 1.2]})
    im = axs[0].imshow(
        L1share.T * 100, origin="lower", extent=(0, N, 0, N), cmap="Reds", vmin=0, vmax=100
    )
    axs[0].set_title("칸마다 L1 이었던 시간 (%)")
    fig.colorbar(im, ax=axs[0], shrink=0.8)
    mx = LV.max(0).astype(float)
    mx[LV[0] == AREA_CODE] = np.nan
    axs[1].imshow(
        mx.T,
        origin="lower",
        extent=(0, N, 0, N),
        cmap=ListedColormap(["#eeeeee", "#ffd640", "#ff8c1e", "#dc1e1e"]),
        vmin=-0.5,
        vmax=3.5,
    )
    axs[1].set_title("칸마다 가장 높았던 단계 (회색 안전 · 노랑 L3 · 주황 L2 · 빨강 L1)")
    ok = ~np.isnan(US[:, 0])
    for ax in axs[:2]:
        ax.scatter(
            US[ok, 0],
            US[ok, 1],
            c=np.array([COL.get(int(o), (40, 90, 255)) for o in OUR[ok]]) / 255,
            s=10,
            edgecolors="none",
        )
        ax.plot(*w.START, "ks", ms=7), ax.plot(*w.FINISH, "k*", ms=11)
    t_at = {k: float(dtk[OUR == k].sum()) for k in range(4)}
    axs[2].step(T, OUR, where="post", color="k")
    axs[2].fill_between(
        T,
        0,
        3.4,
        where=~SEEN.astype(bool),
        step="post",
        color="#9db4ff",
        alpha=0.35,
        label="적 가려짐 (예측 사용)",
    )
    axs[2].set_yticks([0, 1, 2, 3], ["안전", "L3", "L2", "L1"])
    axs[2].set_xlabel("시간 (초)")
    axs[2].set_title(
        f"우리 자리 단계: L1 {t_at[3]:.1f}초 · L2 {t_at[2]:.1f}초 · L3 {t_at[1]:.1f}초 · 안전 {t_at[0]:.1f}초"
    )
    axs[2].legend(loc="upper right")
    fig.savefig(out / "risk_summary.png", dpi=90, bbox_inches="tight")
    plt.close(fig)
    print(
        f"[위험 그림] {out / 'risk_summary.png'}, risk_frames.png, risk_anim.gif ({len(T)}장)",
        flush=True,
    )
    return t_at


if __name__ == "__main__":
    render(sys.argv[1])
