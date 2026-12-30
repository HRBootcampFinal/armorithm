# ============================================================
# 셀50-2: experiments/planning/m6/m6_run.py  (M6 우리 서버: known = 맵 다 아는 A* / lidar = 라이다로 모른 채 자율주행)
#  - 실행: python -m experiments.planning.m6.m6_run known      (맵을 다 아는 A* 로 주행)
#          python -m experiments.planning.m6.m6_run lidar      (장애물 모른 채, 인식팀 라이다 지도로 주행)
#  - 시뮬레이터: 일반 모드 (Versus 아님, 적 없음) -> Load Map(NewMap.map) -> Start
#      lidar 는 Setting 에서 LiDAR: Position Body, Channel 32, Max Distance 150, Y Position 1 (인식팀 README)
#      /init 이 saveLidarData 를 켬. 인식팀 Mapper 는 켜진 뒤 생긴 라이다 파일을 읽고 지움 (인식팀 설계 그대로)
#  - 위치·방향·속도: /info 의 playerPos, playerBodyX, playerSpeed (일반 모드에서는 진짜 값. M1 과 같음)
#  - lidar 판단 (틱마다):
#      지도 버전이 바뀌면 장애물 칸 -> 상자, 추종기의 '박는다' 검사도 새 상자로
#      남은 길(90 m 앞까지)이 새 장애물에 4.5 m 보다 가까우면 -> 지금 자리에서 A* 다시 (뒤에서 계산, 그동안은 원래 길)
#      -> 끝나면 서지 않고 새 길로 갈아탐. 터미널에 이유를 찍음
#      셀50-3: 추종기가 '이대로면 박는다'로 서면 그 자리에서 바로 다시 찍음
#      셀50-3: 언덕 너머 감속 - 남은 길을 따라 땅이 어디까지 보이는지(DEM) 계산해서, 그 안에서 알아채고 설 수 있는 속도로 묶음
#              (다 아는 A* 는 안 묶음 -> 두 판의 시간 차이 = 모르고 달리는 값)
#  - 셀50-5 끼임 풀기 (두 모드 모두): 페달을 밟는데 STUCK_TICKS 틱 동안 STUCK_MOVE m 도 못 가면 끼인 것
#      -> 장애물에서 멀어지는 쪽(앞/뒤)으로 BACK_SEC 초 빠진 뒤, 그 자리에서 길을 다시 찍음 (known 은 같은 장애물로 다시 찍음)
#      가짜 판 1229_111127: 바위에 앞 모서리가 닿은 채 W 를 60틱 넘게 계속 냄 (안전장치는 '더 깊어질 때만' 울려서 안 걸림)
#  - 셀50-7 실시간 화면: http://127.0.0.1:5080 (experiments/planning/m6/viewer, 따로 된 화면 프로그램이 가장 새 판을 따라감)
#      틱마다 logs/M6/view_<mode>_<시각>.jsonl 에 위치·판단·라이다 점·장애물 칸을 씀
#  - 끝 (도착 또는 TIME_LIMIT 초): logs/M6/m6_<mode>_<시각>.csv(틱 기록) / .json(요약) / .png(그림)
#      lidar 판이면 가장 최근 known 판과 바로 비교해서 같이 찍음
# ============================================================
import json
import logging
import math
import os
import sys
import threading

# 셀50-13: --map 이름 / --start x,z / --finish x,z  (nav 를 불러오기 전에 정해야 함)
for _k, _env in (("--map", "M6_MAP"), ("--start", "M6_START"), ("--finish", "M6_FINISH")):
    if _k in sys.argv and sys.argv.index(_k) + 1 < len(sys.argv):
        os.environ[_env] = sys.argv[sys.argv.index(_k) + 1]
import time as wall  # noqa: E402 (위에서 --map 을 환경변수로 먼저 넣어야 nav 가 그 맵을 읽음)
from datetime import datetime  # noqa: E402 (위에서 --map 을 환경변수로 먼저 넣어야 nav 가 그 맵을 읽음)
from pathlib import Path  # noqa: E402 (위에서 --map 을 환경변수로 먼저 넣어야 nav 가 그 맵을 읽음)

import numpy as np  # noqa: E402 (위에서 --map 을 환경변수로 먼저 넣어야 nav 가 그 맵을 읽음)
from flask import Flask, jsonify, request  # noqa: E402 (위에서 --map 을 환경변수로 먼저 넣어야 nav 가 그 맵을 읽음)

from tank_autonomy.decide.planning.common.config import LOGS_DIR, ROOT_DIR  # noqa: E402 (위에서 --map 을 환경변수로 먼저 넣어야 nav 가 그 맵을 읽음)
from tank_autonomy.decide.planning.common.terrain import get_terrain  # noqa: E402 (위에서 --map 을 환경변수로 먼저 넣어야 nav 가 그 맵을 읽음)
from tank_autonomy.decide.planning.m4 import drive as d  # noqa: E402 (위에서 --map 을 환경변수로 먼저 넣어야 nav 가 그 맵을 읽음)
from tank_autonomy.decide.planning.m6 import nav  # noqa: E402 (위에서 --map 을 환경변수로 먼저 넣어야 nav 가 그 맵을 읽음)
from experiments.planning.m6 import viewer as vw  # noqa: E402 (위에서 --map 을 환경변수로 먼저 넣어야 nav 가 그 맵을 읽음)

REALMAP_DIR = Path(
    os.environ.get("M6_REALMAP_DIR", ROOT_DIR / "realmap")
)  # 인식팀 모듈 폴더 (저장소에 없음, 받은 그대로 둠)
sys.path.append(str(REALMAP_DIR))  # 맨 뒤에 넣어 표준 모듈을 가리지 않게

PORT = int(os.environ.get("M6_PORT", 5000))
DIAG_STAMP = datetime.now().strftime("%m%d_%H%M%S")
VIEW_PORT = int(os.environ.get("M6_VIEW_PORT", vw.PORT))
TIME_LIMIT = float(os.environ.get("M6_TIME_LIMIT", 240))
STUCK_TICKS, STUCK_MOVE, BACK_SEC = 3, 0.4, 1.5
STUCK_TURN = 3.0  # 셀50-9: 제자리 회전 3틱에 이만큼도 못 돌면 끼임
LIDAR_SEE = float(
    os.environ.get("M6_LIDAR_SEE", 35)
)  # 셀50-14: 25 -> 35 (사용자 2026-12-30). 점 4배 설정 판 1230_162941 에서 장애물 처음 잡힌 거리 중앙값 52 m, 늦은 10% 36 m
#   셀50-9: lidar 판 속도 한도용 '장애물을 믿고 잡는 거리'. 실제 판 1229_120830 에서 장애물 칸이 처음 잡힌 거리 중앙값 27 m (가짜 35 m),
#   나무 (116,124) 는 17 m 앞에서야 잡혀 18 m/s 에서 급정지 -> 나무에 닿음. 언덕과 상관없이 이 거리 안에서 설 수 있는 속도로 달림
FREE_MODE = (
    os.environ.get("M6_FREE", "1") != "0"
)  # 셀50-14: 1 = 속도 한도를 '확인된 빈 길' 거리로 (0 이면 예전처럼 LIDAR_SEE 고정)
HILL_CAP = os.environ.get("M6_HILL_CAP", "1") != "0"  # 0 이면 언덕 감속 끔 (비교 시험용)
FIRST_SCAN_WAIT = 5.0  # lidar: 첫 라이다 지도가 올 때까지 서서 기다리는 최대 시간 (초)
OUT = LOGS_DIR / "M6"
app = Flask(__name__)
MODE = "known"
TRUE = nav.true_boxes()
KNOWN = nav.make_route(nav.START, nav.FINISH, TRUE)  # 비교 기준 (모드와 상관없이 항상 계산)
R = None
RUN_NO = 0


def count_runs(mode, yolo):
    """셀50-13: 이 맵·모드(·yolo)로 끝까지 돈 실제 판 수. 가짜 판은 M6_PORT 가 5000 이 아니라 res['port'] 로 거름"""
    n = 0
    for f in OUT.glob(f"m6_{mode}_{nav.MAP_NAME}_*.json"):
        try:
            r = json.loads(f.read_text(encoding="utf-8"))
        except Exception:
            continue
        if (
            r.get("port") == 5000
            and bool(r.get("yolo")) == yolo
            and bool(r.get("free_mode")) == (FREE_MODE and mode == "lidar")
        ):
            n += 1
    return n


def say(msg):
    print(msg, flush=True)


DIAG = {}


def diag(kind, data):
    """셀50-8: 시뮬레이터가 보낸 /info, /get_action 첫 3개를 logs/M6/diag_<시각>.txt 에 그대로 남김 (안 움직일 때 원인 찾기)"""
    n = DIAG.get(kind, 0)
    if n >= 3:
        return
    DIAG[kind] = n + 1
    try:
        OUT.mkdir(parents=True, exist_ok=True)
        with open(OUT / f"diag_{DIAG_STAMP}.txt", "a", encoding="utf-8") as f:
            f.write(
                f"--- {kind} #{n + 1} {datetime.now():%H:%M:%S.%f}\n{json.dumps(data, ensure_ascii=False)[:3000]}\n"
            )
    except Exception:
        pass


class Run:
    def __init__(self):
        self.t0 = None
        self.info = None  # (받은 시각, x, z, 방향, 속도, sim_time)
        self.rows, self.events = [], []
        self.collisions = 0
        self.done = False
        self.replans = 0
        self.plan_lock = threading.Lock()
        self.planning = False
        self.ver = -1  # 마지막으로 반영한 지도 버전
        self.cells = []  # 지금 아는 장애물 상자 (lidar)
        self.field = None
        self.mapper = None
        self.map_ok = None
        self.stamp = datetime.now().strftime("%m%d_%H%M%S")
        self.vis = self.cap = None
        self.n_capped = 0
        self.seen_guard = 0
        self.T = get_terrain()
        self.stuck = 0
        self.short_run = 0  # 셀50-10: 앞이 짧게 보여 한도를 크게 넘은 틱이 몇 번 연속인지
        self.back_until = None
        self.back_cmd = None
        if MODE == "known":
            self.f = nav.FollowerM6(KNOWN.route, TRUE, finish=nav.finish_dict())
            self.route = KNOWN.route
            self.cells = TRUE
        else:
            from mapper import Mapper

            self.mapper = Mapper(OUT / f"realmap_{self.stamp}").start()
            self.f = None  # 첫 지도가 오면 만듦
            self.route = None
        self.first_route = self.route
        self.snap = None
        self.why_cap = ""
        self.scan, self.scan_seq, self.sent_scan, self.sent_map = None, 0, 0, None
        if (
            self.mapper
        ):  # 화면용: 인식팀 지도에 들어가는 라이다 한 번을 옆에서 받아 둠 (인식팀 코드는 안 고침)
            gm, orig = self.mapper.map, self.mapper.map.update

            def update(origin, end, hit, tank):
                self.scan, self.scan_seq = (origin, end, hit), self.scan_seq + 1
                return orig(origin, end, hit, tank)

            gm.update = update
        self.view = vw.Writer(
            {
                "mode": MODE,
                "map": nav.MAP_NAME,
                "start": list(nav.START),
                "finish": list(nav.FINISH),
                "finish_r": nav.FINISH_R,
                "stamp": self.stamp,
                "boxes": [
                    [
                        round(b.x_min, 1),
                        round(b.x_max, 1),
                        round(b.z_min, 1),
                        round(b.z_max, 1),
                        b.name.split("_")[0],
                    ]
                    for b in TRUE
                ],
                "known": vw.route_list(KNOWN.route.pts),
                "known_len": round(KNOWN.route.length, 1),
                "see_max": nav.SEE_MAX,
            },
            MODE,
            self.stamp,
        )

    def say(self, msg):
        self.note = msg.strip()
        say(msg)

    note = ""

    # ---------- 입력 ----------
    def on_info(self, data):
        diag("info", data)
        try:
            p = data["playerPos"]
            self.info = (
                wall.time(),
                float(p["x"]),
                float(p["z"]),
                float(data["playerBodyX"]) % 360,
                abs(float(data.get("playerSpeed") or 0.0)),
                float(data.get("time") or 0.0),
            )
        except (KeyError, TypeError, ValueError) as ex:
            self.bad_info = getattr(self, "bad_info", 0) + 1
            if self.bad_info in (
                1,
                20,
            ):  # 셀50-8: 위치를 못 읽으면 왜 그런지 터미널에 알림 (전차가 안 움직일 때 원인 찾기)
                say(
                    f"[진단] /info 에서 우리 위치를 못 읽음 ({self.bad_info}번째, {ex!r}) | 받은 키: {sorted(data)[:25]}"
                )
            return
        self.info_src = "info"
        if not getattr(self, "_info_ok", False):
            self._info_ok = True
            say(
                f"[진단] /info 처음 받음: 위치 ({self.info[1]:.1f}, {self.info[2]:.1f}) 방향 {self.info[3]:.0f}° 속도 {self.info[4]:.1f}"
            )
        if self.mapper:
            self.mapper.on_info(data)

    def on_action(self, data):
        """셀50-8: /get_action 몸통의 position·turret 으로도 위치를 받음 (M4 서버와 같은 방식)
        왜: 사용자 실제 판 (11:50~11:57) 에서 /init 은 왔는데 /info 로 위치를 한 번도 못 읽어 STOP 만 보냄.
            /info 가 위치를 주면 그걸 쓰고, 1.5초 넘게 안 오면 이쪽을 씀. M6 은 포탑을 안 돌리므로 포탑 방향 = 차체 방향"""
        diag("get_action", data)
        try:
            x, z = float(data["position"]["x"]), float(data["position"]["z"])
            h = float(data["turret"]["x"]) % 360
        except (KeyError, TypeError, ValueError):
            return
        now = wall.time()
        if (
            self.info is not None
            and getattr(self, "info_src", "") == "info"
            and now - self.info[0] < 1.5
        ):
            return
        v = 0.0
        pa = getattr(self, "_act_prev", None)
        if pa is not None and 0.05 < now - pa[0] < 3 and math.dist(pa[1:], (x, z)) < 30:
            v = math.dist(pa[1:], (x, z)) / (now - pa[0])
            v = 0.5 * v + 0.5 * getattr(self, "_act_v", v)
        self._act_prev, self._act_v = (now, x, z), v
        if getattr(self, "info_src", "") != "get_action":
            say(
                f"[진단] /info 에 위치가 없어 /get_action 의 position·turret 으로 위치를 받음: ({x:.1f}, {z:.1f}) 방향 {h:.0f}°"
            )
        self.info_src = "get_action"
        self.info = (now, x, z, h, v, now - (self.t0 or now))

    # ---------- lidar: 지도 반영 / 다시 찍기 ----------
    def sense(self, pos):
        s = self.mapper.get_snapshot()
        self.snap = s
        if s["timestamp"] is None or s["map_version"] == self.ver and self.f is not None:
            return s
        self.ver = s["map_version"]
        self.cells = nav.cell_boxes(s["grid"])
        self.field = nav.Field(self.cells)
        if self.f is not None:
            self.f.set_boxes(self.cells)
        return s

    def replan(self, pos, why, sync=False):
        if not self.mapper:
            return self.replan_known(pos, why)
        if self.planning:
            return
        self.planning = True
        cells, field, at = self.cells, self.field, wall.time()
        lead = None
        if (
            not sync and self.info is not None and self.info[4] >= 3.0 and self.f is not None
        ):  # 셀50-11: 달리는 중이면 몇 m 앞에서 새 길 시작
            lead = nav.lead_point(pos, self.info[3], self.info[4], field)
        if lead is not None:
            why = f"{why} | 새 길은 {math.dist(pos, lead):.0f} m 앞 ({lead[0]:.0f},{lead[1]:.0f}) 에서 시작 (서지 않고 달리며 꺾기)"

        def work():
            try:
                p = nav.make_route(pos, nav.FINISH, cells, field, lead=lead)
                if p is None and lead is not None:  # 앞 점에서 길이 안 나오면 지금 자리에서
                    p = nav.make_route(pos, nav.FINISH, cells, field)
                with self.plan_lock:
                    self.pending = (p, pos, why, at, len(cells))
            finally:
                self.planning = False

        if sync:
            work()
        else:
            threading.Thread(target=work, daemon=True).start()

    pending = None

    def take(self, t):
        with self.plan_lock:
            got, self.pending = self.pending, None
        if not got:
            return
        p, pos, why, at, n = got
        if p is None:
            self.say(
                f"[다시 찍기 실패] {t:5.1f}초 ({pos[0]:.0f},{pos[1]:.0f}) 에서 도착까지 길 없음 (장애물 상자 {n}개) -> 지금 길 그대로"
            )
            self.events.append(dict(t=round(t, 1), kind="fail", pos=pos, why=why))
            return
        first = self.f is None
        if first:
            self.f = nav.FollowerM6(p.route, self.cells, finish=nav.finish_dict())
            self.first_route = p.route
        else:
            last = self.f.last
            if (
                self.info[4] < 2.0
            ):  # 셀50-3: 서 있으면 방향부터 맞춤 ('drive' 로 시작하면 나무 쪽으로 다시 출발 -> 또 섬, 가짜 판 1229_105722 에서 12번 되풀이)
                self.f = nav.FollowerM6(p.route, self.cells, finish=nav.finish_dict())
            else:
                self.f = nav.FollowerM6(
                    p.route, self.cells, finish=nav.finish_dict(), start="drive", last=last
                )
                self.f.turning = self.f._turn_left(pos, self.info[3]) > 45
            self.replans += 1
        self.seen_guard = 0  # 새 추종기는 안전장치 횟수가 0 부터
        old = (
            self.route.length - self.route.s[min(getattr(self, "_i_at", 0), len(self.route.s) - 1)]
            if self.route is not None
            else None
        )
        self.route = p.route
        self.events.append(
            dict(
                t=round(t, 1),
                kind="first" if first else "replan",
                pos=[round(pos[0], 1), round(pos[1], 1)],
                why=why,
                new_len=round(p.route.length, 1),
                old_left=None if old is None else round(old, 1),
                ms=round(p.ms),
                boxes=n,
                raw=[[round(a, 1), round(b, 1)] for a, b in p.raw],
            )
        )
        self.say(
            f"[{'첫 길' if first else f'다시 찍음 {self.replans}번'}] {t:5.1f}초 ({pos[0]:.0f},{pos[1]:.0f}) | 이유: {why} | "
            f"새 길 {p.route.length:.0f} m"
            + ("" if old is None else f" (원래 길 남은 {old:.0f} m)")
            + f" | 계산 {p.ms:.0f} ms, 장애물 상자 {n}개"
        )

    # ---------- 한 틱 ----------
    def act(self):
        stop = ("STOP", 1.0, "", 0.0)
        if self.info is None or self.done:
            return stop
        now = wall.time()
        if self.t0 is None:
            self.t0 = now
            self.say(
                f"[시작] 모드 {MODE} / 출발 ({self.info[1]:.1f}, {self.info[2]:.1f}) 방향 {self.info[3]:.0f}°"
            )
        t = now - self.t0
        _, x, z, h, v, _ = self.info
        pos = (x, z)
        snap = None
        if self.mapper:
            snap = self.sense(pos)
            self.take(t)
            if self.f is None:
                if snap["timestamp"] is None and t < FIRST_SCAN_WAIT:
                    return self.log(t, pos, h, v, stop, "첫 라이다 지도 기다림")
                if not self.planning and self.pending is None:
                    self.field = self.field or nav.Field(self.cells)
                    self.replan(
                        pos,
                        f"출발 (아는 장애물 칸 {sum((o.x_max - o.x_min) for o in self.cells):.0f}개)",
                        sync=True,
                    )
                    self.take(t)
                if self.f is None:
                    return self.log(t, pos, h, v, stop, "길 없음")
            elif (
                not self.planning
                and self.pending is None
                and self.f.phase not in ("arrive", "done")
            ):
                self._i_at = self.f.i
                hit = nav.blocked_ahead(self.route, self.f.i, self.field)
                if self.f.guard_stops > self.seen_guard:
                    self.seen_guard = self.f.guard_stops
                    self.replan(pos, "이대로 가면 박을 것 같아 섬 (추종기 안전장치)")
                elif hit:
                    self.replan(
                        pos,
                        f"남은 길 {hit[0]:.0f} m 앞 ({hit[1][0]:.0f},{hit[1][1]:.0f}) 이 새 장애물에 {nav.BLOCK_NEAR} m 안",
                    )
        if self.back_until is not None:
            if t < self.back_until:
                return self.log(t, pos, h, v, self.back_cmd, "끼임 풀기")
            self.back_until = None
            self.replan(pos, "끼인 뒤 빠져나옴", sync=True)
            self.take(t)
        if self.is_stuck(pos, h):
            self.stuck += 1
            self.back_cmd = nav.escape(pos, h, self.cells)
            self.back_until = t + BACK_SEC
            self.say(
                f"[끼임] {t:5.1f}초 ({pos[0]:.0f},{pos[1]:.0f}) 명령을 주는데 {STUCK_TICKS}틱 동안 못 움직임 (거리 {STUCK_MOVE} m·회전 {STUCK_TURN}° 미만) -> "
                f"{'뒤로' if self.back_cmd[0] == 'S' else '앞으로'}{dict(A=' 왼쪽', D=' 오른쪽').get(self.back_cmd[2], '')} {BACK_SEC}초 빠진 뒤 길 다시 찍음 (누적 {self.stuck}번)"
            )
            self.events.append(
                dict(t=round(t, 1), kind="stuck", pos=[round(pos[0], 1), round(pos[1], 1)])
            )
            return self.log(t, pos, h, v, self.back_cmd, "끼임 풀기")
        cmd = self.f.step(pos, h, v)
        if self.mapper and HILL_CAP and self.f.phase == "drive" and cmd[0] == "W":
            cmd = self.limit(t, pos, v, cmd)
        if self.f.phase == "done" or t > TIME_LIMIT:
            self.log(t, pos, h, v, stop, self.f.phase)
            self.finish(t, self.f.phase == "done")
            return stop
        return self.log(t, pos, h, v, cmd, self.f.phase)

    def is_stuck(self, pos, h):
        """끼임: 최근 STUCK_TICKS 틱 동안
        (가) 페달(W/S 0.3 이상)을 밟았는데 STUCK_MOVE m 도 못 감, 또는
        (나) 셀50-9: 제자리 회전(핸들 0.5 이상)을 하는데 몸통이 STUCK_TURN° 도 못 돎 (실제 판 1229_120830: 나무에 앞이 닿아 40초 넘게 회전만 시도)"""
        if len(self.rows) < STUCK_TICKS or self.f is None or self.f.phase in ("arrive", "done"):
            return False
        last = self.rows[-STUCK_TICKS:]
        if any(r[9] == "끼임 풀기" for r in last):
            return False
        moved = math.dist((last[0][1], last[0][2]), pos)
        pressed = all(r[5] in ("W", "S") and r[6] >= 0.3 for r in last)
        turning = all(r[7] in ("A", "D") and r[8] >= 0.5 for r in last)
        turned = abs(d.adiff(h, last[0][3]))
        return (pressed and moved < STUCK_MOVE) or (
            turning and turned < STUCK_TURN and moved < STUCK_MOVE
        )

    def replan_known(self, pos, why):
        p = nav.make_route(pos, nav.FINISH, TRUE)
        if p is not None:
            self.f = nav.FollowerM6(p.route, TRUE, finish=nav.finish_dict())
            self.route = p.route
            self.replans += 1
            self.say(
                f"[다시 찍음 {self.replans}번] ({pos[0]:.0f},{pos[1]:.0f}) | 이유: {why} | 새 길 {p.route.length:.0f} m"
            )

    def limit(self, t, pos, v, cmd):
        """언덕 너머 감속: 보이는 거리 안에서 설 수 있는 속도까지. 많이 빠르면 핸들은 그대로 두고 브레이크 한 번"""
        hill = nav.visible_ahead(self.route, self.f.i, self.T)
        if self.snap is not None and FREE_MODE:  # 셀50-14: 고정 믿는 거리 대신 '확인된 빈 길' 거리
            free = nav.free_ahead(self.route, self.f.i, self.snap["grid"])
            self.vis, self.why_cap = (
                (hill, "언덕")
                if hill < free
                else (free, f"확인된 빈 길, 그 앞 {nav.free_ahead.why} {nav.free_ahead.at}")
            )
        else:
            self.vis, self.why_cap = (
                (hill, "언덕") if hill < LIDAR_SEE else (LIDAR_SEE, "라이다 거리")
            )
        self.cap = nav.safe_speed(self.vis)
        # 셀50-15 (사용자 2026-12-30: 맵에 안 묶이게): 앞 경로의 꺾임을 따라갈 수 있는 속도. 경로 속도 계획(d._speeds)은
        #   전차 회전 속도(YAW_PLAN 26°/s)와 페달 뗄 때 감속(DECEL 1.2 m/s²)으로 만든 것 -> 맵 숫자 없음
        #   실제 판 1230_165235 27초: 집을 도는 새 길(78° -> 27°)을 20 m/s 로 들어가 모서리를 스침 (내리막에서 24 m/s 까지 빨라짐)
        j = self.f.i
        k = min(
            len(self.route.s) - 1,
            int(np.searchsorted(self.route.s, self.route.s[j] + max(10.0, v * d.TICK * 2))),
        )
        curve = min(float(self.route.v[j : k + 1].min()), d.V_MAX)
        if curve < self.cap:
            self.cap, self.why_cap = curve, "앞 꺾임" if curve < d.V_MAX - 0.5 else "최고 속도"
        elif self.cap >= d.V_MAX and v > d.V_MAX + 1.0:  # 내리막에서 전차 최고 속도를 넘음
            self.cap, self.why_cap = d.V_MAX, "최고 속도"
        if self.cap >= d.V_MAX and v <= d.V_MAX + 1.0:
            self.short_run = 0
            return cmd
        sure = self.why_cap in (
            "앞 꺾임",
            "최고 속도",
        )  # 경로·전차 성능으로 정해진 한도 -> 흔들리지 않으니 바로 브레이크
        short = v > self.cap + (3.0 if sure else 4.0)
        self.short_run = self.short_run + 1 if short else 0
        if short and (
            sure or self.short_run >= 2
        ):  # 셀50-10: 언덕·빈 길은 두 틱 연속일 때만 (보이는 거리 추정이 한 틱씩 튐)
            out = ("STOP", 1.0, cmd[2], cmd[3])
        elif short:  # 한 틱뿐이면 페달만 뗌 (실제 판 1229_122741 32.9초: 한 틱 13 m -> 브레이크로 0.4 m/s 까지 섬, 다음 틱엔 다시 25 m)
            out = ("W", 0.0, cmd[2], cmd[3])
        elif cmd[1] > d.Follower._gas(v, self.cap):
            out = ("W", d.Follower._gas(v, self.cap), cmd[2], cmd[3])
        else:
            return cmd
        self.n_capped += 1
        if self.n_capped == 1 or self.n_capped % 10 == 0:
            self.say(
                f"[감속] {t:5.1f}초 ({pos[0]:.0f},{pos[1]:.0f}) {'앞 경로 꺾임' if self.why_cap == '앞 꺾임' else ('최고 속도 넘음' if self.why_cap == '최고 속도' else f'앞 {self.vis:.0f} m 까지만 믿을 수 있음 ({self.why_cap})')} -> {self.cap:.1f} m/s 까지 (지금 {v:.1f}) 누적 {self.n_capped}틱"
            )
        self.f.last = out
        return out

    def log(self, t, pos, h, v, cmd, phase):
        self.rows.append(
            (
                round(t, 2),
                round(pos[0], 2),
                round(pos[1], 2),
                round(h, 1),
                round(v, 2),
                cmd[0],
                cmd[1],
                cmd[2],
                cmd[3],
                phase,
                self.ver,
                self.replans,
                len(self.cells),
                self.collisions,
                "" if self.vis is None else round(self.vis, 1),
                "" if self.cap is None else round(self.cap, 1),
            )
        )
        self.push_view(t, pos, h, v, cmd, phase)
        if len(self.rows) % 10 == 0:
            say(
                f"  {t:5.1f}초 ({pos[0]:.0f},{pos[1]:.0f}) {v:4.1f} m/s {phase} | 다시 찍음 {self.replans}번 | 충돌 {self.collisions}"
            )
        return cmd

    def push_view(self, t, pos, h, v, cmd, phase):
        fr = {
            "t": round(t, 2),
            "us": [round(pos[0], 2), round(pos[1], 2), round(h, 1)],
            "v": round(v, 1),
            "cmd": [cmd[0], round(cmd[1], 2), cmd[2], round(cmd[3], 2)],
            "phase": phase,
            "replans": self.replans,
            "coll": self.collisions,
            "stuck": self.stuck,
            "capped": self.n_capped,
            "note": self.note,
            "vis": None if self.vis is None else round(self.vis, 1),
            "cap": None if self.cap is None else round(self.cap, 1),
            "ver": self.ver,
            "nbox": len(self.cells),
            "dodges": nav.DODGES["n"],
            "why_cap": self.why_cap,
            "yolo": None if Y is None else Y.last,
        }
        if self.mapper:
            if self.scan is not None and self.scan_seq != self.sent_scan:
                self.sent_scan = self.scan_seq
                o, e, k = self.scan
                fr["scan"] = vw.scan_b64(o, e, k, self.mapper.map.t.height)
            s = self.snap
            if s is not None and s["timestamp"] is not None and s["timestamp"] != self.sent_map:
                self.sent_map = s["timestamp"]
                g = np.asarray(s["grid"])
                fr["occ"], fr["seen"] = vw.bits_b64(g == 2), vw.bits_b64(g >= 1)
        try:
            self.view.push(fr, self.route.pts if self.route is not None else None, id(self.route))
        except Exception as ex:  # 화면 기록이 틀려도 주행은 계속
            if not getattr(self, "_view_err", False):
                self._view_err = True
                say(f"[화면 기록 오류] {ex!r}")

    # ---------- 끝 ----------
    def finish(self, t, arrived):
        if self.done:
            return
        self.done = True
        if self.mapper:
            self.mapper.shutdown()
        OUT.mkdir(parents=True, exist_ok=True)
        base = OUT / f"m6_{MODE}_{nav.MAP_NAME}_{self.stamp}"
        track = np.array([(r[1], r[2]) for r in self.rows])
        moved = track[np.r_[True, np.hypot(*np.diff(track, axis=0).T) > 0.05]]
        true_field = nav.Field(TRUE)
        res = dict(
            port=PORT,
            mode=MODE,
            hill_cap=HILL_CAP if MODE == "lidar" else None,
            free_mode=FREE_MODE if MODE == "lidar" else None,
            lidar_see=LIDAR_SEE,
            map=nav.MAP_NAME,
            start=nav.START,
            finish=nav.FINISH,
            arrived=arrived,
            time=round(t, 1),
            length=round(nav.track_length(moved), 1),
            known_plan=round(KNOWN.route.length, 1),
            collisions=self.collisions,
            guard_stops=self.f.guard_stops if self.f else None,
            dodges=nav.DODGES["n"],
            dodge_list=nav.DODGES["list"][:60],
            replans=self.replans,
            capped_ticks=self.n_capped,
            min_clear_true=round(float(true_field(moved).min()), 2),
            dev_known_plan=[round(a, 2) for a in nav.deviation(moved, KNOWN.route.pts)],
            events=self.events,
        )
        if Y is not None:  # 셀50-11
            res["yolo"] = dict(
                images=Y.n,
                mean_ms=round(float(np.mean(Y.ms)), 1) if Y.ms else None,
                boxes=Y.count,
                imgsz=YOLO_SZ,
                conf=YOLO_CONF,
            )
            say(f"[YOLO] 사진 {Y.n}장 검사, 평균 {res['yolo']['mean_ms']} ms, 찾은 상자 {Y.count}")
        other = None
        if MODE == "lidar":
            ks = sorted(OUT.glob(f"m6_known_{nav.MAP_NAME}_*.json"))
            if not ks and nav.MAP_NAME == "NewMap":  # 셀50-13 전 기록 (이름에 맵 없음)
                ks = sorted(OUT.glob("m6_known_1*.json"))
            if ks:
                other = json.loads(ks[-1].read_text(encoding="utf-8"))
                kt = np.array(other["track"])
                res["vs_known_run"] = dict(
                    file=ks[-1].name,
                    time_diff=round(t - other["time"], 1),
                    length_diff=round(res["length"] - other["length"], 1),
                    dev=[round(a, 2) for a in nav.deviation(moved, kt)],
                )
        res["run_no"] = RUN_NO
        res["track"] = moved.round(2).tolist()
        base.with_suffix(".json").write_text(
            json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8"
        )
        with open(base.with_suffix(".csv"), "w", encoding="utf-8") as fh:
            fh.write(
                "t,x,z,heading,speed,ws,ww,ad,aw,phase,map_version,replans,boxes,collisions,visible_m,speed_cap\n"
            )
            fh.writelines(",".join(str(v) for v in r) + "\n" for r in self.rows)
        self.plot(base.with_suffix(".png"), moved, res, other)
        self.say(
            f"\n[결과] {MODE} | {'도착' if arrived else '도착 못 함'} {t:.1f}초 | 실제 길이 {res['length']} m (다 아는 A* 계획 {res['known_plan']} m) | "
            f"충돌 {self.collisions} | 다시 찍음 {self.replans}번 | 언덕 감속 {self.n_capped}틱 | 장애물과 가장 가까이 {res['min_clear_true']} m"
        )
        a, b, c = res["dev_known_plan"]
        say(f"  다 아는 A* 계획 경로와 떨어진 거리: 평균 {a:.1f} m, 95% {b:.1f} m, 최대 {c:.1f} m")
        if "vs_known_run" in res:
            k = res["vs_known_run"]
            say(
                f"  최근 known 판({k['file']})과: 시간 {k['time_diff']:+.1f}초, 길이 {k['length_diff']:+.1f} m, "
                f"주행 자국 차이 평균 {k['dev'][0]:.1f} m / 95% {k['dev'][1]:.1f} m / 최대 {k['dev'][2]:.1f} m"
            )
        self.say(
            f"[저장] {base.with_suffix('.json').relative_to(ROOT_DIR)} (.csv, .png)  | {nav.MAP_NAME} {MODE}{' + yolo' if Y is not None else ''} {RUN_NO}번째 판"
            f"  (맵별 요약: python -m experiments.planning.m6.m6_summary)"
        )

    def plot(self, path, track, res, other):
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        plt.rcParams["font.family"] = "Malgun Gothic"
        T = get_terrain()
        H = T.heights(*np.meshgrid(np.arange(300) + 0.5, np.arange(300) + 0.5))
        fig, ax = plt.subplots(figsize=(9, 9))
        ax.imshow(H, origin="lower", cmap="Greys", extent=(0, 300, 0, 300), alpha=0.35)
        for o in TRUE:
            ax.add_patch(
                plt.Rectangle(
                    (o.x_min, o.z_min), o.x_max - o.x_min, o.z_max - o.z_min, color="0.35"
                )
            )
        if MODE == "lidar":
            for o in self.cells:
                ax.add_patch(
                    plt.Rectangle(
                        (o.x_min, o.z_min), o.x_max - o.x_min, 1, color="tab:orange", lw=0
                    )
                )
            for e in self.events:
                if e["kind"] == "replan":
                    ax.plot(*e["pos"], "kx", ms=9, mew=2)
                    ax.annotate(
                        f"{e['t']}s",
                        e["pos"],
                        xytext=(4, 4),
                        textcoords="offset points",
                        fontsize=8,
                    )
            fr = self.first_route
            if fr is not None:
                ax.plot(
                    fr.pts[:, 0],
                    fr.pts[:, 1],
                    ":",
                    color="tab:purple",
                    lw=1.5,
                    label="출발 때 계획 (모르는 칸 = 빈 곳)",
                )
        ax.plot(
            KNOWN.route.pts[:, 0],
            KNOWN.route.pts[:, 1],
            "--",
            color="tab:blue",
            lw=2,
            label=f"다 아는 A* 계획 {KNOWN.route.length:.0f} m",
        )
        if other is not None:
            kt = np.array(other["track"])
            ax.plot(
                kt[:, 0],
                kt[:, 1],
                color="tab:green",
                lw=2,
                alpha=0.8,
                label=f"known 판 실제 {other['length']:.0f} m / {other['time']:.0f}초",
            )
        ax.plot(
            track[:, 0],
            track[:, 1],
            color="tab:red",
            lw=2,
            label=f"{MODE} 판 실제 {res['length']:.0f} m / {res['time']:.0f}초",
        )
        for p, c, s in ((nav.START, "g", "START"), (nav.FINISH, "m", "FINISH")):
            ax.add_patch(plt.Circle(p, nav.FINISH_R, fill=False, color=c, lw=2))
            ax.text(p[0] + 9, p[1], s, color=c, weight="bold")
        ax.set_xlim(0, 300), ax.set_ylim(0, 300), ax.set_aspect("equal")
        ax.legend(loc="lower right", fontsize=9)
        ax.set_title(
            f"M6 {MODE} {self.stamp} | {'도착' if res['arrived'] else '도착 못 함'} | 다시 찍음 {res['replans']}번 | 충돌 {res['collisions']}"
            + (
                "\n회색 = 실제 장애물, 주황 = 라이다가 찾은 장애물 칸, x = 다시 찍은 자리"
                if MODE == "lidar"
                else ""
            )
        )
        fig.savefig(path, dpi=100, bbox_inches="tight")
        plt.close(fig)


@app.route("/init", methods=["GET"])
def init():
    global R
    if R is not None and R.mapper and not R.done:
        R.mapper.shutdown()
    R = Run()
    T = get_terrain()
    sx, sz = nav.START
    say(
        f"[init] M6 {MODE} / 출발 ({sx}, {sz}) -> 도착 ({nav.FINISH[0]}, {nav.FINISH[1]}) 반지름 {nav.FINISH_R} m"
    )
    return jsonify(
        {
            "startMode": "start",
            "blStartX": sx,
            "blStartY": round(T.height(sx, sz) + 2.0, 2),
            "blStartZ": sz,
            "trackingMode": True,
            "detectMode": Y is not None,
            "logMode": True,  # 셀50-8: True 여야 시뮬레이터가 /info 를 보냄 (인식팀 README·M5 와 같게)
            "stereoCameraMode": False,
            "enemyTracking": False,
            "saveSnapshot": False,
            "saveLog": False,
            "saveLidarData": MODE == "lidar",
            "lux": 30000,
            "destoryObstaclesOnHit": False,
        }
    )


@app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": "start"})  # 셀50-8: M4 서버와 같게


@app.route("/info", methods=["POST"])
def info():
    if R is not None:
        R.on_info(request.get_json(force=True, silent=True) or {})
    return jsonify({"status": "success", "control": ""})


@app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    data = request.get_json(force=True, silent=True) or {}
    n = len(data.get("obstacles", data if isinstance(data, list) else []))
    ok = n == len(TRUE)
    if R is not None and R.map_ok is None:
        R.map_ok = ok
        say(
            f"[맵 확인] 시뮬레이터 장애물 {n}개 / {nav.MAP_NAME}.map {len(TRUE)}개 -> {'맞음' if ok else nav.MAP_NAME + '.map 을 열어 주세요'}"
            + (" (lidar 모드는 이 목록을 경로에 안 씀)" if MODE == "lidar" else "")
        )
    return jsonify({"status": "success", "message": "Obstacle data received"})


@app.route("/collision", methods=["POST"])
def collision():
    if R is not None and not R.done:
        R.collisions += 1
        hit = request.get_json(force=True, silent=True) or {}
        say(f"[충돌] {R.collisions}번째: {str(hit)[:120]}")
    return jsonify({"status": "success", "message": "Collision data received"})


N_ACT = 0


# ---------------- 셀50-11: YOLO (--yolo) ----------------
#  사용자 (2026-12-29): 인식팀 말대로 YOLO 를 서버에 넣어 시뮬레이터 화면에서 보이게.
#  /init 에 detectMode true -> 시뮬레이터가 카메라 사진을 /detect 로 보냄 -> 인식팀 모델(realmap/assets/best.pt)로 검사해
#  상자 목록을 돌려주면 시뮬레이터가 화면에 그림. 주행 판단에는 안 씀 (장애물은 라이다만).
#  이 PC 는 GPU 없음 -> CPU. 실측 (M4 카메라 사진 1920x1057): 사진 크기 640 에 0.13초, 1280 에 0.48초
Y = None
YOLO_SZ = int(os.environ.get("M6_YOLO_SZ", 640))
YOLO_CONF = float(os.environ.get("M6_YOLO_CONF", 0.4))
YOLO_COLOR = {"tank": "#FF0000", "rock": "#0000FF", "tree": "#00FF00", "house": "#FFFF00"}
#   셀50-12: 처음엔 #FF3030 등 섞은 색 -> 사용자 실제 판 (13:18) 에서 상자가 다 검게 보임.
#   공식 예제(server_sample v2.3.10.py)와 같은 형식(#RRGGBB)으로 원색만 씀. 나무는 예제와 똑같은 '#00FF00'
#   (나무까지 검으면 시뮬레이터가 color 를 안 쓰는 것 -> 형식 문제 아님)


class Yolo:
    def __init__(self):
        import time
        from ultralytics import YOLO

        t0 = time.perf_counter()
        self.m = YOLO(str(REALMAP_DIR / "assets" / "best.pt"))
        self.m(
            np.zeros((360, 640, 3), np.uint8), imgsz=YOLO_SZ, verbose=False
        )  # 첫 실행이 느려서 미리 한 번
        self.lock = threading.Lock()
        self.n, self.ms, self.last, self.count = 0, [], "", {}
        say(
            f"[YOLO] 모델 {list(self.m.names.values())} 불러옴 {time.perf_counter() - t0:.1f}초 | 사진 크기 {YOLO_SZ}, 확률 {YOLO_CONF} 이상 | 장치 {self.m.device}"
        )

    def __call__(self, raw):
        import time
        import cv2

        im = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if im is None:
            return []
        t0 = time.perf_counter()
        with self.lock:
            r = self.m(im, imgsz=YOLO_SZ, conf=YOLO_CONF, verbose=False)[0]
        ms = (time.perf_counter() - t0) * 1000
        out = []
        for b in r.boxes.data.cpu().numpy():
            name = self.m.names[int(b[5])]
            out.append(
                {
                    "className": name,
                    "bbox": [float(v) for v in b[:4]],
                    "confidence": round(float(b[4]), 3),
                    "color": YOLO_COLOR.get(name, "#FFFFFF"),
                    "filled": True,
                    "updateBoxWhileMoving": False,
                }
            )
        self.n += 1
        self.ms.append(ms)
        c = {}
        for o in out:
            c[o["className"]] = c.get(o["className"], 0) + 1
            self.count[o["className"]] = self.count.get(o["className"], 0) + 1
        self.last = ", ".join(f"{k} {v}" for k, v in sorted(c.items())) or "없음"
        if self.n == 1 or self.n % 50 == 0:
            say(
                f"[YOLO] 사진 {self.n}장째 ({im.shape[1]}x{im.shape[0]}) {ms:.0f} ms | 이번 사진: {self.last} | 평균 {np.mean(self.ms[-50:]):.0f} ms"
            )
        return out


@app.route("/detect", methods=["POST"])
def detect():
    if Y is None:
        return jsonify([])
    f = next(iter(request.files.values()), None)
    raw = f.read() if f is not None else request.get_data()
    try:
        out = Y(raw)
        diag("detect_reply", out[:6])  # 셀50-12: 시뮬레이터에 실제로 돌려준 상자 (색 확인용)
        return jsonify(out)
    except Exception as ex:  # YOLO 가 틀려도 주행은 계속
        say(f"[YOLO 오류] {ex!r}")
        return jsonify([])


@app.route("/get_action", methods=["POST"])
def get_action():
    global N_ACT
    N_ACT += 1
    if N_ACT == 1:
        say(
            f"[진단] /get_action 처음 받음 (그때까지 /info 받음: {'예' if R is not None and R.info is not None else '아니오'})"
        )
    data = request.get_json(force=True, silent=True) or {}
    if R is not None:
        R.on_action(data)
    try:
        cmd = R.act() if R is not None else ("STOP", 1.0, "", 0.0)
    except Exception:  # 셀50-8: 오류가 나면 서지 말고 이유를 남김
        import traceback

        say("[오류] act 에서 예외:\n" + traceback.format_exc())
        cmd = ("STOP", 1.0, "", 0.0)
    ws, ww, ad, aw = cmd
    return jsonify(
        {
            "moveWS": {"command": ws, "weight": ww},
            "moveAD": {"command": ad, "weight": aw},
            "turretQE": {"command": "", "weight": 0.0},
            "turretRF": {"command": "", "weight": 0.0},
            "fire": False,
        }
    )


@app.route("/m6_end", methods=["GET"])
def m6_end():
    """시험용: 지금까지 기록을 저장하고 끝냄 (Ctrl+C 와 같음)"""
    end_now()
    return jsonify({"status": "ok"})


def end_now():
    if R is not None and not R.done and R.t0 is not None:
        R.finish(wall.time() - R.t0, False)


@app.route("/<path:_any>", methods=["GET", "POST"])
def other(_any):
    return jsonify({"status": "success", "control": ""})


if __name__ == "__main__":
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    _skip = {i + 1 for i, a in enumerate(sys.argv) if a in ("--map", "--start", "--finish")}
    args = [
        a for i, a in enumerate(sys.argv) if i >= 1 and i not in _skip and not a.startswith("--")
    ]
    MODE = args[0] if args else "known"
    if MODE not in ("known", "lidar"):
        sys.exit("모드는 known 또는 lidar  (YOLO 상자 표시: --yolo)")
    if "--yolo" in sys.argv:
        # 셀50-11: torch 와 numpy/scipy 가 OpenMP(libiomp5md.dll) 를 따로 불러 서버가 죽음 (OMP Error #15) -> 겹쳐도 되게 함
        os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")
        Y = Yolo()
    RUN_NO = count_runs(MODE, Y is not None) + 1
    say(
        f"[M6 우리 서버: {MODE}] port {PORT} / {nav.MAP_NAME} 출발 {nav.START} -> 도착 {nav.FINISH}\n"
        f"  다 아는 A* 계획 {KNOWN.route.length:.0f} m (직선 {math.dist(nav.START, nav.FINISH):.0f} m)\n"
        f"  이 맵·모드 {RUN_NO}번째 판\n"
        f"  시뮬레이터: 일반 모드 -> Load Map({nav.MAP_NAME}.map) -> Start"
        + (
            "  / LiDAR 설정 확인 (Channel 32, Max Distance 150, Y Position 1)"
            if MODE == "lidar"
            else ""
        )
    )
    started = vw.ensure(VIEW_PORT)
    say(
        f"[화면] http://127.0.0.1:{VIEW_PORT}  ({'화면 프로그램 새로 띄움' if started else '이미 떠 있는 화면 사용'}, 가장 새 판을 자동으로 따라감)"
    )
    try:
        app.run(host="0.0.0.0", port=PORT, threaded=True)
    except KeyboardInterrupt:
        pass
    finally:
        end_now()  # Ctrl+C 로 끊어도 기록·그림 저장
