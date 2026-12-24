# ============================================================
# 셀49-12: tank_autonomy/decide/planning/m5/team_worker.py  (위험감지팀 LiveSession 을 따로 된 프로세스에서 돌림)
#  - 실제 10:50 실행: 팀 지도 계산이 우리 서버와 같은 프로세스(파이썬 GIL 공유)에서 돌아 /info·/get_action 응답이 1~1.8초씩 밀림
#    -> 우리 전차가 오래된 위치로 명령을 받아 모퉁이를 지나쳐 바위(77~92, 260~264)에 박힘, 적도 집 앞에서 같은 이유로 늦게 꺾음
#  - 표준입력: 한 줄 = {"k": "obstacles"|"init"|"info"|"action"|"hull"|"stop", ...}
#  - 표준출력: 지도 계산이 끝날 때마다 한 줄 = {"msg": c104.risk_map/1 문자열, "res": 결과 요약}
# ============================================================
import json
import os
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
TR = Path(os.environ.get("M5_TEAM_RISK") or ROOT / "team_risk")  # team_risk.py 와 같은 값
sys.path.insert(0, str(TR / "src"))


def main():
    from risk_live.session import LiveSession
    from risk_map import config

    cfg, hfov = sys.argv[1], float(sys.argv[2])
    out = sys.stdout
    lock = threading.Lock()

    def on_result(res, txt, fr):
        res = dict(
            res, cam_az=fr.get("cam_az"), cam_source=fr.get("source")
        )  # 셀49-15: 팀이 쓴 우리 카메라 방위·출처 (화면·점검용)
        line = json.dumps({"msg": txt, "res": res}, ensure_ascii=False)
        with lock:
            out.write(line + "\n")
            out.flush()

    ses = LiveSession(config.load(cfg), hfov_deg=hfov)
    ses.on_result = on_result
    ses.start()
    out.write(json.dumps({"ready": True}) + "\n")
    out.flush()
    for line in sys.stdin:
        try:
            m = json.loads(line)
        except ValueError:
            continue
        k = m.get("k")
        try:
            if k == "info":
                ses.on_info(m["b"])
            elif k == "action":
                ses.on_action(m["side"], m["b"])
            elif k == "hull":
                ses.hull["enemy"] = m["deg"]
            elif k == "obstacles":
                ses.on_obstacles(m["b"])
            elif k == "init":
                ses.on_init()
            elif k == "stop":
                break
        except Exception as e:  # noqa: BLE001  한 건 실패로 멈추지 않게
            sys.stderr.write(f"[팀 위험도 작업 프로세스] {k} 처리 오류: {type(e).__name__}: {e}\n")
    ses.stop()


if __name__ == "__main__":
    main()
