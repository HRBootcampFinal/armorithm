"""실시간 위험도 지도 시연: 시뮬레이터 ↔ 중계 ↔ 적 전차 서버, 옆에서 가상 인식 + 실제 E18 + 위험도 지도.

  python scripts/run_risk_map_live.py                 팀 장거리 적 서버(server_far.py)도 함께 실행
  python scripts/run_risk_map_live.py --upstream none --up-player P --up-enemy E   이미 켜 둔 서버에 연결
  --own manual 아군 자동 순찰 끄기 (기본 auto: 정해진 길을 돌며 포탑으로 적을 찾음, 사격 안 함)
  --hfov 360   포탑 방향과 무관하게 가림만 판정

시뮬레이터 설정은 그대로 (아군 5000, 적 5100). 화면은 http://127.0.0.1:5050, 경로팀 메시지는 /risk_map. 종료: Ctrl+C
팀원 원본 파일은 고치지 않는다. 적 서버만 다른 포트(5001/5101)로 띄우고 중계가 5000/5100을 받는다.
"""
import argparse
import json
import os
import subprocess
import sys
import time

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "src"))

from risk_live.drive import Pilot  # noqa: E402
from risk_live.relay import attach, make_dash, port_in_use  # noqa: E402
from risk_live.session import LiveSession  # noqa: E402
from risk_live.sight import DEFAULT_HFOV_DEG  # noqa: E402
from risk_map import config  # noqa: E402

FAR = os.path.join(ROOT, "attachments", "tank_server", "tank_server", "server_far.py")


def start_far(out: str, up_player: int, up_enemy: int) -> subprocess.Popen:
    env = dict(os.environ, TANK_PLAYER_PORT=str(up_player), TANK_ENEMY_PORT=str(up_enemy), PYTHONUTF8="1",
               PYTHONUNBUFFERED="1")
    log = open(os.path.join(out, "enemy_server.log"), "w", encoding="utf-8")
    p = subprocess.Popen([sys.executable, "-B", FAR], cwd=out, env=env, stdout=log, stderr=subprocess.STDOUT)
    for _ in range(60):
        if p.poll() is not None:
            raise SystemExit(f"적 전차 서버가 바로 종료됨. 기록: {log.name}")
        if port_in_use(up_player) and port_in_use(up_enemy):
            return p
        time.sleep(0.5)
    p.terminate()
    raise SystemExit(f"적 전차 서버가 30초 안에 켜지지 않음. 기록: {log.name}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--player-port", type=int, default=5000)
    ap.add_argument("--enemy-port", type=int, default=5100)
    ap.add_argument("--dash-port", type=int, default=5050)
    ap.add_argument("--up-player", type=int, default=5001)
    ap.add_argument("--up-enemy", type=int, default=5101)
    ap.add_argument("--upstream", choices=("far", "none"), default="far")
    ap.add_argument("--hfov", type=float, default=DEFAULT_HFOV_DEG, help="카메라 수평 시야각 (도). 360 = 제한 없음")
    ap.add_argument("--own", choices=("auto", "manual"), default="auto", help="아군 주행")
    ap.add_argument("--duration", type=float, default=0.0, help="이 시간(초) 뒤 종료. 0 = 계속")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "risk_map", "live", time.strftime("%Y%m%d_%H%M%S")))
    a = ap.parse_args()
    need = [a.player_port, a.enemy_port, a.dash_port] + ([a.up_player, a.up_enemy] if a.upstream == "far" else [])
    busy = [p for p in need if port_in_use(p)]
    if busy:
        raise SystemExit(f"포트 {busy}를 다른 프로그램이 쓰고 있습니다. 그 프로그램을 끄고 다시 실행하세요.")
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    print("위험도 지도 준비 중...", flush=True)
    log = open(os.path.join(a.out, "frames.jsonl"), "w", encoding="utf-8")

    def on_result(res, txt, frame):
        keep = {k: v for k, v in res.items() if k not in ("risk", "hold", "slices")}
        log.write(json.dumps(dict(keep, truth=frame["truth"], cam_az=frame["cam_az"]), ensure_ascii=False, default=float) + "\n")
        log.flush()

    ses = LiveSession(config.load(), hfov_deg=a.hfov, on_result=on_result)
    child, servers = None, []
    try:
        if a.upstream == "far":
            child = start_far(a.out, a.up_player, a.up_enemy)
        ses.start()
        servers = attach(ses, a.player_port, a.enemy_port, a.up_player, a.up_enemy, Pilot(ses, a.own == "auto")) + [make_dash(a.dash_port, ses)]
        print(f"준비 완료. 화면: http://127.0.0.1:{a.dash_port}   기록: {a.out}   (종료: Ctrl+C)", flush=True)
        t0 = last = time.monotonic()
        while not a.duration or time.monotonic() - t0 < a.duration:
            time.sleep(0.5)
            if child is not None and child.poll() is not None:
                print("[경고] 적 전차 서버가 종료됨. 적은 정지합니다.", flush=True)
                child = None
            if time.monotonic() - last > 10:
                last, s = time.monotonic(), ses.state()
                f, m = s["live"], s["map"]
                print("시뮬레이터 신호 없음" if f is None else
                      f"t {f['t']:.1f} | {'관측 중' if f['visible'] else f['reason']} | "
                      f"{m['status'] if m else '-'} | 지도 {s['counts']['maps']}회" + "".join(" | " + w for w in s["warn"]), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        for s in servers:
            s.shutdown()
            s.server_close()
        ses.stop()
        if child is not None:
            child.terminate()
            child.wait(5)
        log.close()
        print(f"종료. 기록: {a.out}", flush=True)


if __name__ == "__main__":
    main()
