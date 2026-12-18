# ============================================================
# 셀9: tank_autonomy/decide/planning/common/viz.py
#  - 지도 + 막힌 영역 + 진지 + 경로를 한 그림에 그리기
#  - 나중에 위험 지도(risk)를 배경으로 얹을 수 있게 설계 (M3·M4)
#  - 단독 실행: python -m tank_autonomy.decide.planning.common.viz   -> logs/viz_test.png
# ============================================================
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

from tank_autonomy.decide.planning.common.config import FIG_SIZE, FIG_DPI, LOGS_DIR


def _set_korean_font():
    """한글 깨짐 방지: koreanize_matplotlib가 있으면 쓰고, 없으면 윈도우 기본 '맑은 고딕'"""
    try:
        import koreanize_matplotlib  # noqa: F401
    except ImportError:
        matplotlib.rcParams["font.family"] = "Malgun Gothic"
    matplotlib.rcParams["axes.unicode_minus"] = False


def draw_map(ax, map_data, grid=None, show_checkpoints=True):
    """배경: 막힌 영역(회색) + 장애물(갈색) + 진지(초록 원) + 출발/목적지"""
    size = map_data.map_size
    if grid is not None:
        # 안전 여유까지 포함한 막힌 칸 (imshow는 [행, 열] 이라 전치해서 x-z 방향 맞춤)
        ax.imshow(
            grid.blocked.T,
            origin="lower",
            extent=[0, size, 0, size],
            cmap="Greys",
            alpha=0.25,
            interpolation="nearest",
        )
    for o in map_data.obstacles:
        ax.add_patch(
            Rectangle(
                (o.x_min, o.z_min),
                o.x_max - o.x_min,
                o.z_max - o.z_min,
                facecolor="#b08968",
                edgecolor="#7f5539",
                linewidth=1.5,
            )
        )
        ax.text(
            (o.x_min + o.x_max) / 2,
            (o.z_min + o.z_max) / 2,
            o.name.replace("house_", "H"),
            ha="center",
            va="center",
            fontsize=7,
            color="white",
        )
    if show_checkpoints:
        for cp in map_data.checkpoints:
            ax.add_patch(
                Circle(
                    cp.pos,
                    cp.radius,
                    facecolor="#95d5b2",
                    edgecolor="#2d6a4f",
                    linewidth=1.5,
                    alpha=0.8,
                )
            )
            ax.text(
                cp.x,
                cp.z + cp.radius + 3,
                cp.id,
                ha="center",
                fontsize=8,
                color="#1b4332",
                fontweight="bold",
            )
    ax.plot(*map_data.start, "s", color="#2b9348", markersize=11, label="출발", zorder=5)
    ax.plot(*map_data.goal, "*", color="#d00000", markersize=16, label="목적지", zorder=5)
    ax.set_xlim(0, size)
    ax.set_ylim(0, size)
    ax.set_aspect("equal")
    ax.set_xlabel("x")
    ax.set_ylabel("z")
    ax.grid(alpha=0.15)


def draw_path(
    ax, pts, color="#1d4ed8", label="경로", lw=2.5, marker="o", numbered=False, style="-"
):
    """경로점 리스트를 선으로 그림. numbered=True면 WP 번호 표시"""
    if not pts:
        return
    xs, zs = [p[0] for p in pts], [p[1] for p in pts]
    ax.plot(
        xs,
        zs,
        style,
        color=color,
        linewidth=lw,
        marker=marker,
        markersize=5 if marker else 0,
        label=label,
        zorder=4,
    )
    if numbered:
        for i, p in enumerate(pts):
            ax.text(p[0] + 3, p[1] - 6, f"WP{i}", fontsize=7, color=color)


def draw_risk(ax, risk, map_size, label="위험도"):
    """[M3·M4용] 위험 지도(0~1)를 빨간 배경으로"""
    im = ax.imshow(
        risk.T,
        origin="lower",
        extent=[0, map_size, 0, map_size],
        cmap="Reds",
        alpha=0.45,
        vmin=0,
        vmax=1,
        interpolation="nearest",
    )
    plt.colorbar(im, ax=ax, fraction=0.046, pad=0.04, label=label)


def new_figure(title=""):
    _set_korean_font()
    fig, ax = plt.subplots(figsize=(FIG_SIZE, FIG_SIZE))
    if title:
        ax.set_title(title, fontsize=11)
    return fig, ax


def save(fig, name):
    """logs 폴더에 png 저장하고 경로 반환"""
    from pathlib import Path

    out = Path(name) if Path(name).is_absolute() else LOGS_DIR / name  # 전체 경로면 그대로 사용
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(out, dpi=FIG_DPI)
    return out


# ---------------- 단독 실행 ----------------
if __name__ == "__main__":
    from tank_autonomy.decide.planning.common.map_loader import load_map
    from tank_autonomy.decide.planning.common.grid_map import build_grid
    from tank_autonomy.decide.planning.common.astar import astar, nearest_goal
    from tank_autonomy.decide.planning.common.smoothing import smooth_path, path_length

    m = load_map()
    g = build_grid(m)

    # 목적지 경로
    r = astar(g, m.start, m.goal)
    raw = [g.to_pos(c) for c in r.cells]
    wps = smooth_path(g, r.cells, m.start, m.goal)

    # 가장 가까운 진지 경로
    cps = m.checkpoints
    r2 = nearest_goal(g, m.start, [c.pos for c in cps], [c.radius for c in cps])
    cp_wps = smooth_path(g, r2.cells, m.start) if r2.found else []
    cp_name = cps[r2.goal_index].id if r2.found else "-"

    fig, ax = new_figure(
        f"M1 확인: 목적지 경로 {path_length(wps):.1f} / 가장 가까운 진지 {cp_name}"
    )
    draw_map(ax, m, g)
    draw_path(ax, raw, color="#93c5fd", label="A* 원래 경로 (칸)", lw=1, marker=None)
    draw_path(ax, wps, color="#1d4ed8", label="다듬은 경로", numbered=True)
    draw_path(ax, cp_wps, color="#f59e0b", label=f"가장 가까운 진지({cp_name})", lw=2, style="--")
    ax.legend(loc="upper left", fontsize=8)

    out = save(fig, "viz_test.png")
    print(f"[viz] 저장: {out}")
    plt.show()
