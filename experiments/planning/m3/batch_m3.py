# ============================================================
# 셀42-2: experiments/planning/m3/batch_m3.py  (M3 대량 검증: 랜덤 배치 N판을 시뮬레이터 없이 돌려 성공률을 냄)
#  - 왜 필요한가
#      위치를 고정하면 같은 상황만 반복해서 풀게 됨 -> 랜덤 배치(셀40) 수백 판으로 '어떤 상황에서 깨지는지' 찾음
#  - 방법
#      판단·주행 코드는 sim_stage3 의 것을 그대로 부름 (대기 -> 주행 -> 교전 -> 끝)
#      시뮬레이터 자리에는 실측 물리 모델 (가속·후진·제동·회전, duel 과 같은 값)
#      적 자리에는 적 서버와 같은 규칙 (중심이 보이면 0.5초 반응 + 한 틱, 좌우 40°/s, 위아래 6/3.5°/s, 맞으면 발사)
#  - 한계: 모델 안에서의 결과 (미끄러짐, 차체 기울기, 통신 지연 흔들림 없음) -> 실제보다 낙관적일 수 있음
#          최종 확인은 시뮬레이터에서. 실패한 번호는 sim_stage3 R<번호> 로 그대로 재현해 볼 수 있음
#  - 42-1에서 바뀐 점 (R332: 실제로는 진지 계산에 4.2초가 걸렸는데 검증에는 계산 시간이 0초라 성공률이 후하게 나옴)
#      a) 진지 계산은 잰 시간 × LAT_FACTOR 만큼 늦게 끝나는 것으로 넣음 (R332: 이 PC 단독 2.3초, 시뮬레이터와 같이 4.2초 -> 2배)
#      b) 성공 3등급으로 셈 (36-15 x)
#  - 42-2에서 바뀐 점
#      c) 성공 = 진지 도착 (1, 2등급)만. 숨기만 한 판은 '생존, 진지 미도착' 실패
#      d) --noise: 주행 오차를 넣음 (실제 시험 R45093: 계산에서는 선대로 가지만 시뮬레이터에서는 틀어져서 다시 들킴)
#  - 실행: python -m experiments.planning.m3.batch_m3              (1~500번)
#          python -m experiments.planning.m3.batch_m3 100 --start 10001 --name final
#  - 결과: logs/M3/batch/<이름>.json (판마다) + <이름>.png (맵 위 결과)
# ============================================================
import argparse
import collections
import json
import math
import os
import random
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

LABEL = {
    "cp_unseen": "성공 1: 안 들키고 진지 도착",
    "cp_seen": "성공 2: 들켰지만 안 맞고 진지 도착",
    "hidden_only": "실패: 생존, 진지 미도착",
    "shot": "실패: 적이 쏨",
    "not_hidden": "실패: 안 맞았지만 숨지도 못함",
    "no_encounter": "집계 제외: 적을 못 만남",
    "invalid": "집계 제외: 한 틱 불리 조건이 안 맞음",
    "error": "프로그램 오류",
}
EXCLUDED = ("no_encounter", "invalid")
WIN = ("cp_unseen", "cp_seen")
LAT_FACTOR = 2.0


class _LateJob:
    """바로 계산해 두고, 잰 시간 × LAT_FACTOR 가 지난 뒤에야 '끝났다'고 답하는 job"""

    def __init__(self, D, st, en, t, banned):
        from tank_autonomy.decide.planning.m3 import checkpoint_plan as cpm

        t0 = time.thread_time()
        self.out = cpm.plan_job(D, st, en, cpm.load_checkpoints("near_map"), banned)
        self.ready = t + max(0.05, (time.thread_time() - t0) * LAT_FACTOR)

    def poll(self, t):
        return t >= self.ready, self.out


def run_one(seed):
    """배치 한 판 -> 결과 dict"""
    argv, sys.argv = sys.argv, ["batch", "P1"]
    from experiments.planning.m3 import sim_stage3 as s

    sys.argv = argv
    from tank_autonomy.decide.planning.common.grid_map import build_grid
    from tank_autonomy.decide.planning.common.map_loader import MapData
    from tank_autonomy.decide.planning.common.terrain import ROOT, get_terrain
    from tank_autonomy.decide.planning.m3 import duel
    from tank_autonomy.decide.planning.m3.random_place import make_placement

    out = {"seed": seed}
    try:
        cfg = make_placement(seed)
        s.PLACE, s.CFG, s.TEST_LABEL = f"R{seed}", cfg, f"batch_R{seed}"
        s.BLUE_START, s.RED_START, s.GOAL = cfg["blue"], cfg["red"], cfg["goal"]
        s.ENEMY_GOAL, s.MOVING, s.CP_MODE = None, False, True
        s.print = lambda *a, **k: None
        s._log_open = lambda: None
        s._cp_submit = _LateJob
        obs = duel.boxes_from_map(ROOT / "data" / "maps" / "near_map.map")
        S = s.S
        S.clear()
        S.update(s._fresh())
        S.update(
            obs=obs,
            grid=build_grid(MapData("batch", 300, cfg["blue"][0::2], cfg["goal"], obs)),
            boxes=duel.shrink_boxes(obs),
            base=Path(tempfile.gettempdir()) / f"m3batch_{os.getpid()}",
        )
        T = get_terrain()
        hard = duel.hard_grid(obs)
        ep = cfg["red"][0::2]
        enemy = {
            "x": ep[0],
            "z": ep[1],
            "turret_yaw": cfg["enemy_yaw"],
            "turret_pitch": 0.0,
            "ready": True,
            "shots": [],
            "t_seen": None,
            "t_aimed": None,
        }
        S["enemy"] = enemy
        x, z, h, v = cfg["blue"][0], cfg["blue"][2], 0.0, 0.0
        t, dt, sub = 0.0, 0.05, 11
        aim_at = None
        # 주행 오차 (--noise, 42-2): 판마다 가속·최고 속도·회전 속도를 실측값에서 조금 틀고, 달리는 동안 차체가 천천히 휨
        rn = random.Random(seed * 7 + 1)
        noisy = os.environ.get("M3_NOISE") == "1"
        k_acc, k_turn, drift = (
            (rn.uniform(0.85, 1.15), rn.uniform(0.85, 1.15), rn.uniform(-1.5, 1.5))
            if noisy
            else (1.0, 1.0, 0.0)
        )
        with s.app.app_context():
            while t < 300 and S["phase"] != "끝":
                pos = (x, z)
                s._update_motion(pos, 1000.0 + t)
                S["pos"] = pos
                vis = s._visible(pos)
                S["vis"] = vis
                was = S["phase"]
                s._step(pos, t, 1000.0 + t, vis)
                if was == "대기" and S["prepared"]:
                    S["turret_ready"], S["turret"], S["pitch"] = True, S["turret_goal"], 0.0
                cmd, w = S["last_cmd"], S["ad_w"]
                for _ in range(sub):
                    v0 = v
                    if cmd == "W":
                        v = (
                            min(duel.FWD_MAX, v + duel.FWD_ACC * k_acc * dt)
                            if v >= 0
                            else min(0.0, v + duel.COAST_DEC * dt)
                        )
                    elif cmd == "S":
                        v = (
                            max(-duel.REV_MAX, v - duel.REV_ACC * k_acc * dt)
                            if v <= 0
                            else max(0.0, v - duel.COAST_DEC * dt)
                        )
                    else:
                        v = (
                            max(0.0, v - duel.BRAKE_DEC * dt)
                            if v > 0
                            else min(0.0, v + duel.BRAKE_DEC * dt)
                        )
                        if cmd in ("A", "D") and abs(v) < 0.5:
                            h = (
                                h + (1 if cmd == "D" else -1) * duel.TURN_RATE * k_turn * w * dt
                            ) % 360
                    if abs(v) > 0.5:
                        h = (h + drift * dt) % 360
                    nx = x + (v0 + v) / 2 * dt * math.sin(math.radians(h))
                    nz = z + (v0 + v) / 2 * dt * math.cos(math.radians(h))
                    if not duel._hard_at(hard, nx, nz) or duel._hard_at(hard, x, z):
                        x, z = nx, nz
                    else:
                        v = 0.0
                    t += dt
                    # 적 모델
                    D = S["duel"]
                    if D is None or S["phase"] == "대기":
                        continue
                    seen = D.vf.visible((x, z))
                    if enemy["t_seen"] is None:
                        if seen:
                            enemy["t_seen"] = 1000.0 + t
                            aim_at = t + duel.E_REACT + duel.TICK
                        continue
                    if t < aim_at:
                        continue
                    brg = duel._bearing(ep, (x, z))
                    need = T.need_pitch(ep, (x, z))
                    lo, hi = T.pitch_limits(ep[0], ep[1], brg)
                    ey = duel._adiff(brg, enemy["turret_yaw"])
                    enemy["turret_yaw"] = (
                        enemy["turret_yaw"] + max(-40 * dt, min(40 * dt, ey))
                    ) % 360
                    dp = min(hi, max(lo, need)) - enemy["turret_pitch"]
                    enemy["turret_pitch"] += max(
                        -duel.E_PITCH_DOWN * dt, min(duel.E_PITCH_UP * dt, dp)
                    )
                    if (
                        seen
                        and not enemy["shots"]
                        and lo <= need <= hi
                        and abs(duel._adiff(brg, enemy["turret_yaw"])) <= duel.E_YAW_TOL
                        and abs(need - enemy["turret_pitch"]) <= duel.E_PITCH_TOL
                    ):
                        enemy["shots"].append(
                            {
                                "t_after_seen": round(1000.0 + t - enemy["t_seen"], 2),
                                "blue_pos": [round(x, 1), round(z, 1)],
                            }
                        )
        r = S["result"] or {}
        out.update(
            blue=list(cfg["blue"][0::2]),
            red=list(ep),
            goal=list(cfg["goal"]),
            reason=r.get("reason"),
            detect=(S["detect"] or {}).get("pos"),
            stop=[round(x, 1), round(z, 1)],
            checkpoint=r.get("checkpoint"),
            cut=r.get("cut_real"),
            cp_info=r.get("cp_info"),
            time=None if S["t_detect"] is None or not r else round(r["time"] - S["t_detect"], 1),
        )
        if S["t_detect"] is None:
            out["outcome"] = "no_encounter"
        elif not (S["predict"] or {}).get("valid", True):
            out["outcome"] = "invalid"
        else:
            out["outcome"] = r.get("outcome") or "not_hidden"
    except Exception as ex:  # noqa: BLE001
        import traceback

        out.update(
            outcome="error",
            reason=f"{type(ex).__name__}: {ex}",
            trace=traceback.format_exc()[-1500:],
        )
    return out


def summary(rows):
    c = collections.Counter(r["outcome"] for r in rows)
    n = sum(v for k, v in c.items() if k not in EXCLUDED)
    lines = [f"전체 {len(rows)}판 / 집계 {n}판"]
    for k, name in LABEL.items():
        if k not in c:
            continue
        pct = "" if k in EXCLUDED or not n else f"  {c[k] / n * 100:5.1f}%"
        lines.append(f"  {name:28s} {c[k]:4d}판{pct}")
    if n:
        win, _cp = sum(c[k] for k in WIN), c["cp_unseen"] + c["cp_seen"]
        lines.append(f"  => 성공 (진지 도착) {win}판 {win / n * 100:.1f}%")
    return "\n".join(lines)


def draw(rows, path, name):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    from tank_autonomy.decide.planning.common.terrain import ROOT
    from tank_autonomy.decide.planning.m3 import duel
    from tank_autonomy.decide.planning.m3.checkpoint_plan import load_checkpoints

    plt.rcParams["font.family"] = "Malgun Gothic"
    plt.rcParams["axes.unicode_minus"] = False
    color = {
        "cp_unseen": "#15803d",
        "cp_seen": "#86efac",
        "hidden_only": "#2563eb",
        "shot": "#dc2626",
        "not_hidden": "#9ca3af",
    }
    fig, ax = plt.subplots(figsize=(8, 10))
    for o in duel.boxes_from_map(ROOT / "data" / "maps" / "near_map.map"):
        ax.add_patch(
            Rectangle(
                (o.x_min, o.z_min),
                o.x_max - o.x_min,
                o.z_max - o.z_min,
                color="#374151" if o.name.startswith("Rock") else "#a7c4a7",
            )
        )
    for k, col in color.items():
        pts = [r["detect"] for r in rows if r["outcome"] == k and r.get("detect")]
        if pts:
            ax.scatter(
                [p[0] for p in pts],
                [p[1] for p in pts],
                s=26,
                color=col,
                alpha=0.8,
                label=f"{LABEL[k]} ({len(pts)})",
            )
    for i, p in load_checkpoints():
        ax.text(
            *p,
            str(i),
            ha="center",
            va="center",
            fontsize=8,
            bbox={"boxstyle": "circle,pad=0.25", "fc": "white", "ec": "black"},
        )
    ax.set_xlim(20, 215)
    ax.set_ylim(0, 295)
    ax.set_aspect("equal")
    ax.set_title(f"M3 진지 방식: 적을 발견한 자리별 결과 ({name})")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.06), fontsize=8, ncol=2)
    fig.savefig(path, dpi=120, bbox_inches="tight")


if __name__ == "__main__":
    from tank_autonomy.decide.planning.common.config import LOGS_DIR

    ap = argparse.ArgumentParser()
    ap.add_argument("n", nargs="?", type=int, default=500)
    ap.add_argument("--start", type=int, default=1)
    ap.add_argument("--name", default="dev")
    ap.add_argument("--noise", action="store_true")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 4) - 4))
    a = ap.parse_args()
    os.environ["M3_NOISE"] = "1" if a.noise else "0"
    seeds = range(a.start, a.start + a.n)
    rows = []
    with ProcessPoolExecutor(a.workers) as ex:
        for r in ex.map(run_one, seeds):
            rows.append(r)
            if len(rows) % 50 == 0 or len(rows) == a.n:
                print(f"  {len(rows)} / {a.n}판", flush=True)
    d = LOGS_DIR / "M3" / "batch"
    d.mkdir(parents=True, exist_ok=True)
    (d / f"{a.name}.json").write_text(
        json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8"
    )
    draw(rows, d / f"{a.name}.png", a.name)
    print(summary(rows))
    for k in ("shot", "not_hidden", "error"):
        bad = [r["seed"] for r in rows if r["outcome"] == k][:10]
        if bad:
            print(f"  {LABEL[k]} 예: {bad}")
    print(f"[저장] {d / a.name}.json / .png")
