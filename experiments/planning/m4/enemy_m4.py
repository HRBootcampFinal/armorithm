# ============================================================
# 셀43-10: experiments/planning/m4/enemy_m4.py  (M4-4 적 전차 서버)
#  - 실행: python -m experiments.planning.m4.enemy_m4 A2      (시나리오 이름: data/maps/m4_scenarios.json)
#  - 운전·조준 코드는 M3 의 experiments/planning/tools/enemy_turret.py (셀23-15) 를 그대로 씀
#    그 파일을 고치면 M3 시연이 바뀌므로, 여기서 감싸서 세 가지만 바꿈
#      1) 자리·달릴 방향·목표를 시나리오에서 읽음
#      2) REACT 0초: M4 요구 '적은 보이자마자 즉시 조준'
#      3) 발사 막음: M4-4 는 발견까지만 확인 (맞으면 주행을 끝까지 못 봄). 쏠 수 있게 된 시각만 출력
#      4) 셀44-4: 환경변수 M4_FIRE=1 이면 발사를 막지 않고 실제로 쏨 (M4-5: 피했는지 = 안 쏘게 했는지)
#      5) 셀44-13: 포탄이 떨어질 때마다 logs/M4/shells.csv 에 한 줄 (포탄 속도 재기). 우리 전차가 맞아 게임이 멈춰도 남게 적 서버가 바로 씀
#           속도 = 포구 ~ 떨어진 곳 거리 / (떨어진 시각 - 발사 명령 시각 - 명령 지연 0.1초)
#      6) 셀44-16: 출발 전 준비에서 끝없이 걸리던 것 두 가지 (steady). 실제 A1 에서 적이 출발을 안 하고 돌기만 함
#           - 자리에서 3 m 넘게 밀리면 M3 운전이 제자리 회전 -> 6 m 안이면 그 자리에서 준비
#           - 경사 때문에 포신이 목표까지 안 가면 계속 움찔거림 -> 몇 틱 안 변하면 그 각도로 준비 끝
#      7) 셀44-16: 틱마다 적의 상태를 logs/M4/enemy_<이름>_<시각>.csv 에 기록
# ============================================================
import builtins
import csv
import math
import os
import sys
import time
from datetime import datetime
from pathlib import Path

from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import scenario as sn

SHELLS = Path(__file__).resolve().parents[3] / "logs" / "M4" / "shells.csv"


def log_shell(et, name, path=None):
    """마지막 발사와 방금 온 포탄 결과를 짝지어 기록 -> 속도 (m/s, 못 구하면 None)"""
    st = et.st
    if not st["bullets"] or not st["shots"] or len(st["bullets"]) != len(st["shots"]):
        return None
    path = Path(path or SHELLS)
    s, b = st["shots"][-1], st["bullets"][-1]
    x, (ex, ez), blue = b["data"] or {}, st["pos"], st["blue"] or {}
    muzzle = et.get_terrain().height(ex, ez) + 2.0
    try:
        far = math.dist((ex, muzzle, ez), (float(x["x"]), float(x["y"]), float(x["z"])))
    except (KeyError, TypeError, ValueError):
        return None
    sec = b["t"] - s["t"]
    v = far / (sec - d.LAG_REAL) if sec > d.LAG_REAL + 0.02 else None
    new = not path.exists()
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "a", encoding="utf-8-sig" if new else "utf-8", newline="") as fp:
        w = csv.writer(fp)
        if new:
            w.writerow(
                [
                    "언제",
                    "시나리오",
                    "맞은 것",
                    "날아간 거리 m",
                    "걸린 시간 초",
                    "속도 m/s",
                    "적 x",
                    "적 z",
                    "떨어진 x",
                    "떨어진 y",
                    "떨어진 z",
                    "쏠 때 우리 x",
                    "쏠 때 우리 z",
                    "떨어질 때 우리 x",
                    "떨어질 때 우리 z",
                    "포신 좌우",
                    "포신 위아래",
                ]
            )
        w.writerow(
            [
                f"{datetime.now():%m-%d %H:%M:%S}",
                name,
                x.get("hit"),
                round(far, 1),
                round(sec, 3),
                None if v is None else round(v),
                round(ex, 1),
                round(ez, 1),
                x["x"],
                x["y"],
                x["z"],
                *s["blue_pos"],
                blue.get("x"),
                blue.get("z"),
                s["yaw"],
                s["pitch"],
            ]
        )
    return v


TRACE = True  # 틱마다 적 상태 기록
NEAR = (
    6.0  # 자리에서 이만큼 밀린 것까지는 그냥 그 자리에서 준비 (m, 우리 서버의 자리 확인과 같은 값)
)
HANG_TICKS, HANG_DEG, HANG_YAW = (
    5,
    0.3,
    3.0,
)  # 위아래가 이 틱 수 동안 안 변하고 좌우가 거의 맞으면 준비 끝


def steady(et):
    """출발 전 준비가 끝없이 돌지 않게 _drive, _ready 를 감쌈"""
    if not hasattr(et, "print"):  # 발사 모드(M4_FIRE=1)에서는 아래 load_enemy 가 print 를 안 끼움
        et.print = builtins.print
    drive, ready, seen = et._drive, et._ready, []

    def _drive(pos):
        if math.dist(pos, et.SPOT) > NEAR:
            return drive(pos)
        if et.st["speed"] < 0.3:
            et.st["phase"] = "차체"
            et.print(f"[적 서버] 자리에서 {math.dist(pos, et.SPOT):.1f} m 밀림 -> 그 자리에서 준비")
        return et._reply("STOP")

    def _ready():
        st = et.st
        out = ready()
        if st["phase"] != "포신":
            seen.clear()
            return out
        seen.append(st["pitch"])
        del seen[:-HANG_TICKS]
        if (
            len(seen) == HANG_TICKS
            and max(seen) - min(seen) < HANG_DEG
            and abs(et._adiff(et.TARGET, st["turret"])) <= HANG_YAW
        ):
            st.update(phase="준비 끝", ready_yaw=st["turret"], ready_pitch=st["pitch"])
            et.print(
                f"[적 서버] 위아래가 {st['pitch']:.1f}°에서 더 안 감 (목표 {et.TARGET_PITCH:.1f}°) -> 이 각도로 준비 끝"
            )
            seen.clear()
            return et._reply("STOP")
        return out

    et._drive, et._ready = _drive, _ready


STEER_MAX, STEER_FROM = 0.3, 1.5  # 달리면서 바로잡는 핸들 세기, 이 각도(°)부터


def keep_line(et):
    """셀45-1: 멀리 달리는 적(R)은 달리면서 방향을 바로잡음. M3 운전은 12° 벗어날 때까지 그냥 가다가 서서 돌기 때문에, 100 m 를 달리면 중간에 섬"""
    route = et._drive_route

    def _drive_route(pos):
        out = route(pos)
        c = out.get_json()
        err = et._adiff(et._bearing(pos, et.DRIVE_GOAL), et.st["heading"])
        if c["moveWS"]["command"] != "W" or abs(err) < STEER_FROM:
            return out
        q, r = c["turretQE"], c["turretRF"]
        return et._reply(
            "W",
            "D" if err > 0 else "A",
            round(min(STEER_MAX, abs(err) / (et.TURN_RATE * et.TICK)), 3),
            qe=q["command"],
            qe_w=q["weight"],
            rf=r["command"],
            rf_w=r["weight"],
        )

    et._drive_route = _drive_route


def trace(et, name):
    """/get_action 마다 한 줄: 시각, 단계, 위치, 차체, 포신, 보낸 명령"""
    act = et.app.view_functions["get_action"]
    path = SHELLS.parent / f"enemy_{name}_{datetime.now():%m%d_%H%M%S}.csv"
    t0 = time.time()

    def get_action():
        out = act()
        try:
            st, c = et.st, out.get_json()
            new = not path.exists()
            path.parent.mkdir(parents=True, exist_ok=True)
            with open(path, "a", encoding="utf-8-sig" if new else "utf-8", newline="") as fp:
                w = csv.writer(fp)
                if new:
                    w.writerow(
                        [
                            "t",
                            "단계",
                            "x",
                            "y",
                            "z",
                            "속도",
                            "차체",
                            "포신",
                            "위아래",
                            "WS",
                            "AD",
                            "AD세기",
                            "QE",
                            "QE세기",
                            "RF",
                            "RF세기",
                            "발사",
                            "보임",
                        ]
                    )
                p = st["pos"] or (None, None)
                w.writerow(
                    [
                        round(time.time() - t0, 2),
                        st["phase"],
                        p[0],
                        st["y"],
                        p[1],
                        round(st["speed"], 2),
                        round(st["heading"], 1),
                        st["turret"],
                        st["pitch"],
                        c["moveWS"]["command"],
                        c["moveAD"]["command"],
                        c["moveAD"]["weight"],
                        c["turretQE"]["command"],
                        c["turretQE"]["weight"],
                        c["turretRF"]["command"],
                        c["turretRF"]["weight"],
                        c["fire"],
                        (st["blue"] or {}).get("visible"),
                    ]
                )
        except Exception as ex:  # 기록이 실패해도 교전은 계속  # noqa: BLE001
            print(f"[틱 기록 실패] {ex!r}", flush=True)
        return out

    et.app.view_functions["get_action"] = get_action


def load_enemy(name):
    """시나리오를 넣은 enemy_turret module 을 돌려줌"""
    sc = sn.load_all()[name]
    (sx, sz), (gx, gz) = sc["spot"], sc["goal"]
    heading = math.degrees(math.atan2(gx - sx, gz - sz)) % 360
    yaw, pitch = sc.get("gun") or (
        heading,
        0.0,
    )  # 셀44-15: 달리는 방향과 따로 정한 포신 (적에게 유리하게)
    old = sys.argv
    sys.argv = [old[0], f"{yaw:.2f}", str(sx), str(sz), f"{pitch:.2f}", str(gx), str(gz)]
    try:
        import experiments.planning.tools.enemy_turret as et
    finally:
        sys.argv = old
    et.REACT = 0.0
    et.PORT = int(os.environ.get("M4_ENEMY_PORT", et.PORT))
    et.BLUE_STATE_URL = f"http://127.0.0.1:{os.environ.get('M4_PORT', '5000')}/state"
    steady(et)
    if sc["kind"] == "R":
        keep_line(et)
    reply = et._reply

    def no_fire(*a, **k):
        k["fire"] = False
        return reply(*a, **k)

    def say(*a, **k):
        text = " ".join(str(x) for x in a)
        builtins.print(text.replace("발사!", "지금 쏠 수 있음 (M4-4 는 실제로 안 쏨)"), flush=True)

    if os.environ.get("M4_FIRE") != "1":
        et._reply, et.print = no_fire, say
    keep = et.app.view_functions["update_bullet"]

    def update_bullet():
        out = keep()
        try:
            v = log_shell(et, name)
            print(
                f"[포탄 속도] {'못 구함' if v is None else f'약 {v:.0f} m/s'} -> {SHELLS}",
                flush=True,
            )
        except Exception as ex:  # 기록이 실패해도 교전은 계속  # noqa: BLE001
            print(f"[포탄 속도] 기록 실패: {ex!r}", flush=True)
        return out

    et.app.view_functions["update_bullet"] = update_bullet
    return et


if __name__ == "__main__":
    names = sorted(sn.load_all())
    if len(sys.argv) < 2 or sys.argv[1] not in names:
        sys.exit(f"시나리오 이름을 주세요: {' '.join(names)}")
    et = load_enemy(sys.argv[1])
    et.get_terrain()
    if TRACE:
        trace(et, sys.argv[1])
    fire = os.environ.get("M4_FIRE") == "1"
    print(
        f"[적 서버 M4-{'5' if fire else '4'}: {sys.argv[1]}] 포트 {et.PORT} / 숨은 자리 {et.SPOT} -> {et.DRIVE_GOAL}\n"
        f"  우리 서버가 신호를 주면 출발, 우리가 보이면 멈춰서 조준 ({'실제로 발사' if fire else '발사는 안 함'})"
    )
    et.app.run(host="0.0.0.0", port=et.PORT)
