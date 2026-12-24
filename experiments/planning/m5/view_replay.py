# ============================================================
# 셀49-11: experiments/planning/m5/view_replay.py  (M5 시험 기록 다시 보기, 실시간 화면과 같은 화면)
#   python -m experiments.planning.m5.view_replay                                 -> 가장 최근 판
#   python -m experiments.planning.m5.view_replay view_1223_103300.jsonl         -> logs/M5/ 의 실시간 화면 기록
#   python -m experiments.planning.m5.view_replay --logs far_20261223_103240 m5_2_drive_1223_103259.csv
#        -> 화면 기록이 없던 예전 실행: truth.csv(실제 적) + 주행 기록(우리 위치·판단)으로 만듦 (팀 위험도 지도는 없음)
#   브라우저: http://127.0.0.1:5070  (포트 바꾸기: --port)
# ============================================================
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))


def from_logs(far_dir, drive_csv):
    import os

    os.environ.setdefault("M5_CASE", "c1")
    from tank_autonomy.decide.planning.m5 import baseline as bl
    from tank_autonomy.decide.planning.m5 import world as w5

    far = ROOT / "logs" / far_dir if not Path(far_dir).is_absolute() else Path(far_dir)
    drv = ROOT / "logs" / "M5" / drive_csv if not Path(drive_csv).is_absolute() else Path(drive_csv)
    truth = list(csv.DictReader(open(far / "truth.csv", encoding="utf-8")))  # noqa: SIM115
    rows = list(csv.DictReader(open(drv, encoding="utf-8")))  # noqa: SIM115
    tw = [
        (float(r["sim_time"]), r) for r in truth if r["player_x"]
    ]  # 시뮬레이터 시각 ~ 우리 주행 기록 시각 (둘 다 판 시작부터)
    kind = lambda n: (
        "Tree" if n.startswith("Tree") else "House" if n.startswith("House") else "Rock"
    )
    meta = {
        "map": w5.MAP_NAME,
        "area": {"c": list(w5.AREA_C), "r": w5.AREA_R}
        if getattr(w5, "AREA_R", None)
        else {"poly": w5.AREA_POLY},
        "boxes": [
            [
                round(b.x_min, 1),
                round(b.x_max, 1),
                round(b.z_min, 1),
                round(b.z_max, 1),
                kind(b.name),
            ]
            for b in bl.boxes(w5.MAP_NAME)
        ],
        "start": list(w5.START),
        "finish": list(w5.FINISH),
        "hfov": 48.7,
        "T1": 0.6,
        "T2": 0.35,
        "T3": 0.01,
    }
    out = far / "view_from_logs.jsonl"
    k = 0
    with open(out, "w", encoding="utf-8") as f:
        f.write(json.dumps({"meta": meta}, ensure_ascii=False) + "\n")
        for r in rows:
            t = float(r["t"])
            while k < len(tw) - 1 and tw[k + 1][0] <= t:
                k += 1
            e = tw[k][1]
            f.write(
                json.dumps(
                    {
                        "t": t,
                        "us": [float(r["x"]), float(r["z"]), float(r["heading"])],
                        "view": float(r["view"]) if r["view"] else None,
                        "seen": r["seen"] == "1",
                        "enemy": [
                            float(e["enemy_x"]),
                            float(e["enemy_z"]),
                            float(e["enemy_heading"]),
                            float(e["enemy_turret_world"]),
                        ],
                        "team": {},
                        "level": r["level"],
                        "decision": r["reason"],
                        "slack": None,
                        "limit": None,
                        "wait": r["state"] == "wait",
                        "phase": r["phase"],
                    },
                    ensure_ascii=False,
                )
                + "\n"
            )
    return out


def main():
    """셀49-16: 기본 = 가장 새 판을 따라가는 화면 (판 진행 중이면 실시간). 파일 이름을 주면 그 판만"""
    from experiments.planning.m5.viewer import serve_always

    a = sys.argv[1:]
    port = int(a[a.index("--port") + 1]) if "--port" in a else 5070
    if "--logs" in a:
        i = a.index("--logs")
        serve_always(port, from_logs(a[i + 1], a[i + 2]))
        return
    names = [x for x in a if not x.startswith("--") and not x.isdigit()]
    if not names:
        serve_always(port)
        return
    path = Path(names[0])
    if not path.is_absolute() and not path.exists():
        path = ROOT / "logs" / "M5" / names[0]
    serve_always(port, path)


if __name__ == "__main__":
    main()
