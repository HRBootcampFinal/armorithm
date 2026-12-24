# ============================================================
# experiments/planning/m4/explain.py  (M4-5 판단 이유를 터미널에 보여 줌. 판단 자체는 안 바꿈)
#  - 실행 중: sim_stage6 이 진지를 고르거나 바꿀 때 저절로 출력
#  - 지난 판: python -m experiments.planning.m4.explain B1          (B1 의 가장 최근 기록)
#             python -m experiments.planning.m4.explain B1 152402   (시각이 152402 인 기록)
#  - 예전 기록에는 진지 네 곳이 다 안 남아 있음 -> 빠진 진지는 발견한 순간을 다시 계산해서 채우고 '다시 계산' 이라고 표시
# ============================================================
import csv
import json
import math
import sys
from pathlib import Path

from tank_autonomy.decide.planning.m4 import aim
from tank_autonomy.decide.planning.m4 import evade as ev

LOGS = Path(__file__).resolve().parents[3] / "logs" / "M4"


def entry(r):
    """evade.Result -> 기록용 dict"""
    return dict(r.brief(), rank=r.rank, cost_s=None if math.isinf(r.cost_s) else round(r.cost_s, 1))


def per_cp(results):
    """진지마다 가장 좋은 길 하나 (results 는 좋은 순)"""
    out = {}
    for r in results:
        out.setdefault(r.cp, entry(r))
    return list(out.values())


def old(c):
    """셀44-19 전의 기록: 그때는 도착 시간만 봤음"""
    return "closer" not in c


def why(c, best):
    """진지 c 의 판정을 한 문장으로"""
    if c is best:
        return "<- 선택"
    if c["rank"] == 4:
        return "탈락: 끝까지 갈 수 있는 길이 없음"
    if c["rank"] == 3:
        return "탈락: 도착해도 적에게 보임"
    if c["rank"] == 2:
        return "뒤로 밀림: 숨을 수 있지만 가는 길에 장애물에 걸릴 위험"
    if c["rank"] == 1 and best["rank"] == 0:
        return f"뒤로 밀림: 숨을 수 있지만 적과 {c['near']} m 로 너무 가까움 (기준 {ev.FAR:.0f} m)"
    if c["rank"] == best["rank"] and min(c["tier"], 2) > min(best["tier"], 2):
        return "밀림: 숨을 수 있지만 가는 길에 맞을 위험이 더 큼"
    if c["cost_s"] is not None and best["cost_s"] is not None and c["cost_s"] > best["cost_s"]:
        if old(best):
            return f"밀림: 숨을 수 있지만 {c['cost_s'] - best['cost_s']:.1f}초 더 걸림"
        diff = dict(
            도착=c["t_arrive"] - best["t_arrive"],
            노출=ev.EXPOSE_W * (c["exposed_s"] - best["exposed_s"]),
            접근=ev.NEAR_W * (c.get("closer", 0) - best["closer"]) + near_s(c) - near_s(best),
            **{
                "부딪힐 위험": gap_s(c)
                - gap_s(best)
                + ev.RISKY_S * (c.get("risky", False) - best.get("risky", False)),
                "맞을 위험": ev.RISK_W * (c["risk"] - best["risk"]),
            },
            **{"바위에 스칠 위험": ev.RISKY_S * (bool(c.get("risky")) - bool(best.get("risky")))},
        )
        return f"밀림: 숨을 수 있지만 점수가 {c['cost_s'] - best['cost_s']:.1f} 더 나쁨 (주된 이유: {max(diff, key=diff.get)})"
    return "밀림: 조건이 비슷하고 쏠 위험이 더 큼"


def gap_s(c):
    """셀45-7: 장애물 옆을 좁게 지나는 벌점 (초)"""
    return 0.0 if c.get("hull_gap") is None else ev.GAP_W * max(0.0, ev.GAP_OK - c["hull_gap"])


def near_s(c):
    """셀45-5: 적 옆을 가까이 지나는 벌점 (초)"""
    return 0.0 if c.get("pass_near") is None else ev.CLOSE_W * max(0.0, ev.CLOSE - c["pass_near"])


def switched(left, best, stuck=False):
    """가는 도중 길을 바꾼 이유"""
    if stuck:
        return "장애물 앞에서 멈춰서 길을 새로 찾음"
    if left is None:
        return None
    if not left["end_hidden"]:
        return f"가던 {left['cp']}번은 도착해도 적에게 보이게 됨"
    if left.get("guard_stops") or left.get("stops_mid"):
        return f"가던 {left['cp']}번 길이 장애물에 걸릴 위험"
    return f"가던 {left['cp']}번보다 더 안전하고 점수도 좋은 길이 생김"


def lines(rec, cps, verdict=None, dist=None, left=None, stuck=False):
    """rec = 판단 기록 (obs, t, ms), cps = 진지별 dict (좋은 순) -> 출력할 줄들"""
    o, best = rec["obs"], cps[0]

    def num(v, u=""):
        return "-" if v is None else f"{v}{u}"

    def sec(v):
        return "못 겨눔" if v is None or math.isinf(v) else f"{v:.1f}초"

    out = [f"  ---------- 판단 이유 ({rec['t']}초, 계산 {rec['ms']} ms) ----------"]
    out.append(
        f"  1) 본 것: 적 위치 ({o['x']}, {o['z']})"
        + (f", 거리 {dist:.0f} m" if dist is not None else "")
        + f", 적 포신 좌우 {o['yaw']}° 위아래 {o['pitch']}°"
    )
    way = switched(left, best, stuck)
    if way:
        out.append(f"  ** 바꾼 이유: {way}")
    if verdict:
        out.append(
            f"  2) 불리한가: 적이 우리를 겨누기까지 {aim.said(verdict)} / 우리가 적을 겨누기까지 {sec(verdict['t_ours'])} -> {'불리 -> 진지로 피함' if verdict['unfavorable'] else '불리하지 않음'}"
        )
    out.append("  3) 진지마다 길을 미리 달려 본 결과 (진지마다 가장 좋은 길 하나, 좋은 순)")
    if not old(best):
        out.append(
            f"     점수 = 도착 + 노출 + 적에게 다가간 거리 x {ev.NEAR_W} + {ev.CLOSE:.0f} m 보다 가까이 지나간 만큼 x {ev.CLOSE_W} + 쏠 확률 x {ev.RISK_W:.0f}초 + 장애물 옆이 {ev.GAP_OK:.0f} m 보다 좁은 만큼 x {ev.GAP_W:.0f} (+ 좁은 길이면 {ev.TIGHT_S:.0f}, 바위에 스칠 수 있거나 보이는 데서 서면 {ev.RISKY_S:.0f}), 낮을수록 좋음"
        )
    for c in cps:
        arr = "도착 못 함" if c["t_arrive"] is None else f"도착 {c['t_arrive']:4.1f}초"
        hid = (
            "-         "
            if c["t_arrive"] is None
            else "서면 가려짐"
            if c["end_hidden"]
            else "서면 보임  "
        )
        out.append(
            f"     {c['cp']}번: {arr} | {hid} | 적과 {num(c.get('near'), ' m'):>6} | 노출 {c['exposed_s']:4.1f}초 | 장애물 여유 {c['min_clear']} m | "
            + (
                ""
                if old(best) or c["cost_s"] is None or c.get("pass_near") is None
                else f"가는 길 최단 {c['pass_near']} m | 쏠 확률 {c['risk'] * 100:3.0f}% | 점수 {c['cost_s']:4.1f}{' (스칠 위험 포함)' if c.get('risky') else ''} | "
            )
            + why(c, best)
            + (f" | {c['note']}" if c.get("note") == "끝까지 꺾음" else "")
            + (" (다시 계산)" if c.get("again") else "")
        )
    gone = [i for i in (1, 2, 3, 4) if i not in [c["cp"] for c in cps]]
    if gone:
        out.append(
            f"     {', '.join(map(str, gone))}번: "
            + (
                "비교 생략 (더 빨리 닿으면서 완전히 안전한 진지를 이미 찾음)"
                if best["tier"] == 0
                else "갈 수 있는 길이 안 만들어짐"
            )
        )
    kind = {
        0: f"걸리지 않고 갈 수 있고, 서면 가려지고, 적과 {ev.FAR:.0f} m 넘게 떨어진 진지",
        1: "숨을 수는 있지만 적과 가까운 진지 (먼 곳이 없음)",
        2: "서면 가려지지만 가는 길이 빠듯한 진지 (더 나은 곳이 없음)",
        3: "갈 수는 있지만 서면 보이는 진지 (숨을 곳이 없음)",
        4: "갈 만한 진지가 없음",
    }[best["rank"]]
    same = [
        c for c in cps if c["rank"] == best["rank"] and min(c["tier"], 2) == min(best["tier"], 2)
    ]
    out.append(
        f"  4) 결론: {best['cp']}번 = {kind}"
        + (
            f" {len(same)}곳 중 " + ("가장 빨리 도착" if old(best) else "점수가 가장 좋음")
            if len(same) > 1
            else " (이런 곳은 여기뿐)"
        )
    )
    if best["tier"] >= 2:
        out.append(
            f"     주의: 가는 길이 완전히 안전하지는 않음 (예상 노출 {best['exposed_s']}초, 적이 쏠 확률 {best['risk'] * 100:.0f}%)"
        )
    out.append("  " + "-" * 58)
    return out


def recompute(J, track):
    """예전 기록: 발견한 순간의 우리 상태를 주행 기록에서 읽어 네 진지를 다시 계산"""
    from tank_autonomy.decide.planning.m4 import scenario as sn
    from tank_autonomy.decide.planning.m4 import sight as si
    from tank_autonomy.decide.planning.m4.perception import Observation

    D, o, sc = J["decision"], J["decision"]["obs"], sn.load_all()[J["scenario"]]
    rows = list(csv.DictReader(open(track, encoding="utf-8-sig")))  # noqa: SIM115
    k = min(range(len(rows)), key=lambda i: abs(float(rows[i]["t"]) - D["t"]))
    r, p = rows[k], rows[max(0, k - 1)]
    E = ev.Evader(si.Sight())
    E.warm()
    state = {
        "pos": (float(r["x"]), float(r["z"])),
        "heading": float(r["heading"]),
        "speed": float(r["speed"]),
        "last": (p["ws"], float(p["ws_w"]), p["ad"] or "", float(p["ad_w"])),
    }
    return per_cp(
        E.plan(
            state,
            Observation(o["x"], o["z"], o["yaw"], o["pitch"], aim.bearing(sc["spot"], sc["goal"])),
        )["results"]
    )


def early(c):
    """셀44-19 전의 비용: 도착 + 좁은 길 벌점"""
    return (
        None
        if c["t_arrive"] is None
        else round(c["t_arrive"] + (ev.TIGHT_S if c["min_clear"] < ev.ROOMY else 0.0), 1)
    )


def fill(c):
    """예전 기록의 dict 에 없는 rank, cost_s 를 채움 (evade.Result 와 같은 규칙)"""
    if "rank" in c:
        return c
    r = ev.Result(
        c["cp"],
        c["entry"],
        arrived=c["arrived"],
        t_arrive=math.inf if c["t_arrive"] is None else c["t_arrive"],
        end_hidden=c["end_hidden"],
        near=math.inf if c.get("near") is None else c["near"],
        min_clear=c["min_clear"],
        guard_stops=c["guard_stops"],
        stops_mid=c["stops_mid"],
    )
    return dict(c, rank=r.rank, cost_s=early(c))


def show(path):
    J = json.loads(Path(path).read_text(encoding="utf-8"))
    D = J.get("decision")
    print(f"[{Path(path).stem}] {J['scenario']}: {J['reason']}")
    if not D:
        print("  진지를 고른 기록이 없음")
        return
    cps = D.get("by_cp")
    if not cps:  # 예전 기록: 남아 있는 것은 그대로, 빠진 진지만 다시 계산
        got = {}
        for c in [D["chosen"], *D["others"]]:
            got.setdefault(c["cp"], fill(c))
        extra = [
            dict(c, again=True, cost_s=early(c))
            for c in recompute(J, str(path)[:-5] + "_track.csv")
            if c["cp"] not in got
        ]
        head, *rest = [*got.values(), *extra]
        cps = [
            head,
            *sorted(
                rest,
                key=lambda c: (
                    c["rank"],
                    min(c["tier"], 2),
                    math.inf if c["cost_s"] is None else c["cost_s"],
                ),
            ),
        ]
    print("\n".join(lines(D, cps, J.get("verdict"), (J.get("detection") or {}).get("dist_m"))))
    for w in D.get("switches") or []:
        print(
            f"  [{w['t']}초] 가는 도중 다시 판단 -> {w['chosen']['cp']}번 진지 (예상 도착 {w['chosen']['t_arrive']}초 뒤)"
        )
        if w.get("by_cp"):
            print(
                "\n".join(
                    lines(w, w["by_cp"], left=w.get("left"), stuck=w.get("left_by") == "stuck")
                )
            )


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(
            "시나리오 이름을 주세요: python -m experiments.planning.m4.explain B1 [시각 6자리]"
        )
    stamp = sys.argv[2] if len(sys.argv) > 2 else ""
    found = sorted(
        LOGS.glob(f"m4_[56]_{sys.argv[1]}_evade_*{stamp}.json"), key=lambda p: p.stat().st_mtime
    )
    if not found:
        sys.exit(f"기록이 없음: {sys.argv[1]} {stamp}")
    show(found[-1])
