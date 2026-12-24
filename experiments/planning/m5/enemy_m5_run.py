# ============================================================
# 셀47-5: experiments/planning/m5/enemy_m5_run.py  (M5 적: 팀원 코드 '복사본' experiments/planning/m5/enemy_m5 실행)
#  - 실행: python -m experiments.planning.m5.enemy_m5_run [--seed N] [--drive shortest|stay] [--speed 0.6]     시뮬레이터: Mode = Versus -> Load Map(m5_far.map) -> Start
#  - 셀49-4 케이스 실험: --case c1 [--drive shortest|static]  시뮬레이터: Load Map(far_map.map = 팀 공유 맵)
#      적 영역 = 맵 가운데 원 (150,150) r 55, 적은 그 안을 고르게 돌아다님. 우리 경로 = experiments/planning/m5/lab 과 같은 길 (기본 static)
#      --drive watch (셀49-6, 핵심): 적이 바라보는 방향(차체)을 보고 길을 바꿈 / 서서 기다림 (tank_autonomy/decide/planning/m5/watcher.GunWatch). 제한 시간 = 최단 x 1.5. 판단 이유를 찍음
#      터미널: 우리 입장에서 적 상태(보임/가려짐, 거리, 포신이 우리에게서 몇 °), 위험 단계와 이유, 판단 (상태가 바뀔 때 + 5초마다)
#  - enemy_far_run.py 와 같고, 복사본(서쪽 시작, 새 맵, hide_pass 시간표)을 씀. 원본 experiments/planning/m5/enemy_far 는 그대로
#  - 우리 전차 (5000 의 /get_action): --drive shortest (기본) = 위험을 무시한 순수 최단경로 (tank_autonomy/decide/planning/m5/baseline, M5-6 비교 기준)
#                                      --drive stay = 팀원 코드 그대로 (원거리는 제자리에 서 있음 = 처음 실행에서 안 움직인 이유)
#    포탑은 적 쪽으로 가장 짧게 돌림. 기록: logs/M5/m5_2_drive_<시각>.csv (우리 위치, 적 위치, 거리, 우리 화면에 적이 보이나)
#    M5-4 에서 위험을 보는 주행으로 바꿈
#  - 아래는 enemy_far_run.py 설명 그대로: 적 상태를 읽는 곳만 바꿈
#    원본은 적의 위치·차체 방향·포탑을 /info 에서 읽음. 적 서버를 같이 켜면 Versus 모드이고 이때 /info 는 기본값 고정 (셀23-6)
#    -> 첫 실행: 차체 방향이 180° 에서 안 변하는 것으로 읽혀 제자리에서 계속 돎
#    여기서는 /get_action 의 position, turret 으로 구한 값을 씀. /info 는 시각만 씀
#    M5: 차체 방향 추정은 tank_autonomy/decide/planning/m5/pose.PoseM5 (M4 Pose 는 포탑을 계속 돌리면 추정이 틀어짐: 첫 실제 주행에서 적 30°, 우리 180° 까지)
# ============================================================
import math
import os
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
for p in (str(ROOT), str(ROOT / "experiments" / "planning" / "m5" / "enemy_m5")):
    if p not in sys.path:
        sys.path.insert(0, p)
os.environ["TANK_SCENARIO"] = "far"
if (
    "--case" in sys.argv
):  # 셀49-4: 케이스 실험 (tank_autonomy/decide/planning/m5/world 가 이 값을 읽음 -> 맵·적 영역·적 시작이 바뀜)
    os.environ["M5_CASE"] = sys.argv[sys.argv.index("--case") + 1]
if "--seed" in sys.argv:  # 적 무작위 순서 고정 (같은 판 다시 돌리기)
    os.environ["TANK_ENEMY_SEED"] = sys.argv[sys.argv.index("--seed") + 1]

import threading

import enemy_scenarios as es
import numpy as np
from flask import request

from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m5 import baseline as bl
from tank_autonomy.decide.planning.m5 import world as w5
from tank_autonomy.decide.planning.m5.cautious import Cautious
from tank_autonomy.decide.planning.m5.follow import (
    FollowerM5,
)  # 셀49-18: 실제 차체 크기로 장애물 피하는 추종기
from tank_autonomy.decide.planning.m5.follow import away as away_cmd
from tank_autonomy.decide.planning.m5.pose import PoseM5 as Pose
from tank_autonomy.decide.planning.m5.risk import RiskMap
from tank_autonomy.decide.planning.m5.sight import Sight, load_objects

TEAM_ON = (
    "--own-risk" not in sys.argv
)  # 셀49-10: watch 는 위험감지팀 위험도 지도를 씀 (사용자 2026-12-23 '팀 모델을 무조건 써야 함'). 예전 우리 위험 지도는 --own-risk
DRIVE = (
    sys.argv[sys.argv.index("--drive") + 1]
    if "--drive" in sys.argv
    else ("static" if w5.CASE else "cautious")
)  # cautious (조심해서, 기본) / shortest (순수 최단경로, 비교 기준) / stay
SPEED = (
    float(sys.argv[sys.argv.index("--speed") + 1]) if "--speed" in sys.argv else None
)  # 우리 최고 속도 세기 (기본 tank_autonomy/decide/planning/m5/baseline.SPEED_CAP)


class Link:
    """적: /get_action 으로 구한 상태. 우리: 위치만"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.pose, self.y, self.us = Pose(), None, None
        self.cam_info = None  # 셀49-15: /info playerTurretX (점검용)
        self.cam_act = None  # 셀49-17: /get_action turret.x (팀 모델에 카메라 방위로 넘김)
        self.forward = (
            True  # 적이 마지막에 앞으로 가라는 명령을 받았나 (뒤로 갈 땐 방향 보정 안 함)
        )


LINK = Link()
_enemy, _info, _player, _init = (
    es.enemy.view_functions["enemy_action"],
    es.player.view_functions["info"],
    es.player.view_functions["player_action"],
    es.player.view_functions["init"],
)


def enemy_action():
    data = request.get_json(force=True, silent=True) or {}
    p = LINK.pose
    with es.S.lock:
        if p.update(data, time.time(), forward=LINK.forward):
            LINK.y = data["position"].get("y")
            es.S.enemy_xz, es.S.enemy_body, es.S.enemy_turret_raw = p.pos, p.heading, p.view
    if TEAM is not None:
        TEAM.action("enemy", data)
        TEAM.hull(p.heading)  # 팀 연동의 '적 차체 방위 추정' 자리 (팀 drive.py 대신 우리 추정값)
    out = _enemy()
    js = out.get_json()
    q = js["turretQE"]
    p.turret_cmds[1] = q["weight"] * {"E": 1, "Q": -1}.get(q["command"], 0)
    LINK.forward = js["moveWS"]["command"] != "S"
    return out


class RiskRecorder:
    """M5-3: 우리 전차가 본 적 포신 상태로 위험 지도(tank_autonomy/decide/planning/m5/risk)를 계속 계산해서 모아 두고, 끝나면 그림 (experiments/planning/m5/risk_report)
    보일 때 = 적 서버의 실제 위치·포신, 가려졌을 때 = 마지막으로 본 값 + 가려진 시간으로 예측 (실제 값은 그림에 회색 점으로만)
    처음 보기 전에는 시작 위치(시나리오가 알려 줌)를 '0초에 마지막으로 본 자리' 로 봄. 계산은 따로 도는 스레드 (주행 틱을 안 막음)"""

    EVERY = 0.5

    def __init__(self, save=False):
        if w5.CASE:  # 셀49-5: 케이스(가운데 원) -> 가려졌을 때 후보도 원 둘레에서
            xs, zs = zip(*w5.AREA_POLY)
            pd = w5.AREA_PAD
            self.R = RiskMap(
                load_objects(w5.MAP_NAME),
                cand_box=(min(xs) - pd, max(xs) + pd, min(zs) - pd, max(zs) + pd),
            )
        else:
            self.R = RiskMap(load_objects(w5.MAP_NAME))
        self.save_on = save  # 그림 저장 (사용자 요청으로 기본은 끔, --risk 로 켬). 조심 주행은 저장 없이 latest 만 씀
        self.latest = None  # (계산한 시각, 위험 지도, 그때 보였나, 가려진 초)
        self.snap, self.rows, self.alive = None, [], True
        self.last_seen = None
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def reset(self):
        self.snap, self.rows, self.last_seen, self.latest = None, [], None, None

    def push(self, t, us, enemy, gun, seen):
        self.snap = (t, us, enemy, gun, seen)
        if seen and enemy is not None and gun is not None:
            self.last_seen = (t, enemy, gun)

    def _loop(self):
        done_t = -1.0
        while self.alive:
            s = self.snap
            if s is None or s[0] - done_t < self.EVERY:
                time.sleep(0.05)
                continue
            t, us, enemy, gun, seen = s
            done_t = t
            if (
                DRIVE == "watch" and seen
            ):  # 셀49-7: 보일 때는 주행 틱에서 바로 계산함 -> 여기선 안 함 (GIL 을 덜 씀)
                continue
            if seen and enemy is not None and gun is not None:
                used, g, dt = enemy, gun, 0.0
            else:
                lt, le, lg = self.last_seen or (
                    0.0,
                    w5.ENEMY_START,
                    gun if gun is not None else 0.0,
                )
                used, g, dt = le, lg, max(0.0, t - lt)
            if (
                DRIVE == "watch"
            ):  # 셀49-6: 우리는 적이 바라보는 방향(차체)만 앎. 2초 넘게 가려지면 None (방향 모름)
                lv = self.R.levels_facing(used, g, seen=dt == 0.0, dt=dt)
            else:
                lv = self.R.levels(used, g, seen=dt == 0.0, dt=dt)
            our = self.R.at(lv, us) if (us is not None and lv is not None) else 0
            if (
                self.latest is None or t >= self.latest[0]
            ):  # 셀49-7: 주행 틱에서 먼저 계산한 더 새 값은 안 덮음
                self.latest = (t, lv, seen, dt)
            if self.save_on:
                self.rows.append((t, lv, us, used, g, seen, dt, our, enemy))

    def save(self, folder=None):
        self.alive = False
        self.th.join(timeout=3)
        rows = list(self.rows)
        if not self.save_on or not rows:
            return None
        from datetime import datetime

        folder = folder or ROOT / "logs" / "M5" / f"risk_{datetime.now():%m%d_%H%M%S}"
        folder.mkdir(parents=True, exist_ok=True)
        nan2 = (np.nan, np.nan)
        np.savez_compressed(
            folder / "risk.npz",
            lv=np.array([r[1] for r in rows]),
            t=np.array([r[0] for r in rows]),
            us=np.array([r[2] or nan2 for r in rows], float),
            used=np.array([r[3] for r in rows], float),
            gun=np.array([r[4] for r in rows], float),
            seen=np.array([r[5] for r in rows]),
            dt=np.array([r[6] for r in rows]),
            our=np.array([r[7] for r in rows]),
            true=np.array([r[8] or nan2 for r in rows], float),
            H=self.R.H,
            block=self.R.block,
        )
        from experiments.planning.m5 import risk_report

        t_at = risk_report.render(folder / "risk.npz")
        if t_at:
            print(
                f"[위험] 우리 자리: L1 {t_at[3]:.1f}초, L2 {t_at[2]:.1f}초, L3 {t_at[1]:.1f}초, 안전 {t_at[0]:.1f}초 / 그림 {folder}",
                flush=True,
            )
        return folder


class Ours:
    """우리 전차: cautious = 조심해서 가기 (tank_autonomy/decide/planning/m5/cautious) / shortest = 순수 최단경로. 포탑은 적 쪽 (가려지면 마지막으로 본 자리)"""

    def __init__(self):
        self.B = bl.boxes(w5.MAP_NAME)
        self.L = None
        if w5.CASE:  # 셀49-4: 케이스 실험 -> 경로는 experiments/planning/m5/lab 과 같은 방법 (적 영역 + 10 m 피함)
            from experiments.planning.m5 import lab

            self.L = lab.Lab(lab.CASES[w5.CASE])
            self.C = None
            self.G = None
            if DRIVE == "watch":
                from tank_autonomy.decide.planning.m5.watcher import GunWatch

                self.G = GunWatch(
                    self.L, lab.STATIC_W, lab.OUR_V
                )  # 셀49-9: 적 방향 모를 땐 엄격하게 = 고정 노출을 피하는 길 (L1 0 이 목표, 사용자 2026-12-23)
                self.G.reset(w5.START)
                cells = self.G.path
            else:
                cells = self.L.plan(
                    w5.START, lab.STATIC_W * self.L.static if DRIVE == "static" else None
                )
            self.route = self.route0 = self.make_route(cells, round_it=True)
            base = self.L.plan(w5.START)
            if self.G is not None:
                self.route_note_extra = f" / 제한 시간 {self.G.limit:.0f}초 (순수 최단경로 {lab._length(base):.0f} m ÷ 실측 {lab.OUR_V} m/s x 1.5)"
            self.route_note = {
                "shortest": "적 영역(+5 m)만 피하는 최단경로. 적을 봐도 길을 안 바꿈",
                "static": f"출발 전에 '맞힐 수 있는 적 자리가 많은 칸'을 피해 최단보다 {lab._length(cells) - lab._length(base):.0f} m 더 돎. 적을 봐도 길을 안 바꿈",
                "watch": (
                    "위험 = 위험감지팀 원거리 위험도 지도 (L1급 >= 0.6, L2급 >= 0.35, 아직 못 봤으면 방향 모름). "
                    if TEAM_ON
                    else ""
                )
                + f"목표 = L1 0초. 적 방향을 모를 땐(아직 못 봄·2초 넘게 가려짐) 적 영역 어디서든 보이고 닿는 칸을 피하는 길 (최단보다 {lab._length(cells) - lab._length(base):.0f} m 더) + 노출 구간 앞 엄폐 칸에서 적이 보일 때까지 최대 6초 기다림. 적이 보이면 사거리 밖이어도 남은 길 전체에서 L1(바라보는 방향 ±60° + 보임 + 사거리, 다가올 자리 포함)을 보고 길을 바꾸거나 L1 앞 마지막 엄폐 칸에서 기다림",
            }[DRIVE] + getattr(self, "route_note_extra", "")
        else:
            self.C = Cautious(self.B) if DRIVE == "cautious" else None
            self.route = (
                self.C.route if self.C else bl.make_route(self.B, speed_cap=SPEED or bl.SPEED_CAP)
            )
        self.S = Sight(load_objects(w5.MAP_NAME))
        self.reset()

    def _score_tick(self, now, p, enemy, level):
        """셀49-14: 판 점수 (experiments/planning/m5/score). 실제 L1 = 실제 포신 ±10° + 서로 보임 + 사거리 안"""
        G = getattr(self, "G", None)
        if G is None or self.L is None or self.t0 is None:
            return
        if getattr(self, "SC", None) is None:
            from experiments.planning.m5.score import TRUE_L1_DEG, Score

            self.SC, self.TRUE_L1_DEG = Score(G.limit), TRUE_L1_DEG
        gun = LINK.pose.view if LINK.pose is not None else None
        true_l1 = False
        if enemy is not None and gun is not None:
            brg = math.degrees(math.atan2(p.pos[0] - enemy[0], p.pos[1] - enemy[1])) % 360
            if abs((gun - brg + 180) % 360 - 180) <= self.TRUE_L1_DEG and self.S.exposed(
                p.pos, enemy
            ):
                true_l1 = bool(self.L.reach_point(enemy, p.pos)[0])
        self.true_l1_now = true_l1
        dt = now - getattr(self, "t_score", now)
        self.t_score = now
        lv = int(level) if str(level).isdigit() else 0
        self.SC.stuck = getattr(self, "n_stuck", 0)
        self.SC.tick(dt, lv if lv <= 3 else 0, true_l1)
        if self.f.phase == "done" and not self.SC.done:
            self.SC.arrive(now - self.t0)
            print(self.SC.line(), flush=True)

    START_HOLD = 3.5  # 셀49-13: 출발 전 팀 지도 기다리는 최대 시간 (실제 두 판 모두 2.3초에 옴)
    ALIGN_MAX = 10.0  # 제자리 회전이 이보다 길면 끼임으로 봄 (보통 180° 도는 데 5초 안, 실제 바위에 박혀 30초)
    STUCK_SEC, STUCK_M, BACK_SEC = (
        4.0,
        3.0,
        1.5,
    )  # 셀49-12: 이 시간 동안 이만큼도 못 움직이면 (서서 기다리는 중 말고) 뒤로 빠지고 길 다시
    #   셀49-18: STUCK_M 1.5 -> 3.0 (실제 1223_130017: 바위에 대고 옆으로 0.35 m/틱씩 밀려 1.5 m 기준을 못 넘어 20초 갇힘)
    PIVOT_STUCK_SEC, PIVOT_STUCK_DEG = (
        2.5,
        6.0,
    )  # 셀49-18: 제자리 회전 명령을 이 시간 동안 줬는데 차체가 이만큼도 안 돌면 끼임

    def _unstick(self, now, p, state, cmd):
        """셀49-12: 실제 1223_105011: 바위(77~92, 260~264)에 박힌 채 제자리 회전만 30초 (방향 맞추는 중) -> 뒤로 1.5초 빠지고 지금 자리에서 길 다시 찾음"""
        if getattr(self, "back_until", 0.0) > now:
            c = getattr(
                self, "back_cmd", ("S", 0.6, "", 0.0)
            )  # 셀49-18: 장애물 반대쪽으로 빠짐 (늘 뒤로가 아님)
            self.f.last = c
            return c
        if getattr(self, "back_until", 0.0) > 0.0:  # 다 빠짐 -> 지금 자리에서 길 다시
            self.back_until = 0.0
            G = getattr(self, "G", None)
            cells = G.L.plan(p.pos, G.base_cost) if G is not None else None
            if cells is not None and len(cells) > 2:
                G.path, G.k = cells, 0
                self.route = self.make_route(cells)
                self.f = FollowerM5(self.route, self.B, finish=bl.finish_area())
                if VIEW is not None:
                    VIEW.set_route(self.route.pts)
            self.hist = []
            print(
                f"[끼임 풀림] 뒤로 빠짐 ({p.pos[0]:.0f}, {p.pos[1]:.0f}) -> 지금 자리에서 길 다시 찾음",
                flush=True,
            )
            return "STOP", 1.0, "", 0.0
        h = getattr(self, "hist", [])
        # 셀49-19: 출발 전 대기도 끼임 기록에서 뺌 (c2 가짜 시험: 출발 대기 3.5초 + 0.5초를 끼임으로 봐서 뒤로 빠짐, -5점)
        if (
            state == "wait"
            or self.f.phase in ("done", "arrive")
            or not getattr(self, "started", True)
        ):
            self.hist = []
            return cmd
        h.append((now, p.pos))
        while h and now - h[0][0] > self.STUCK_SEC + 0.5:
            h.pop(0)
        self.hist = h
        if (
            self.f.phase == "align"
        ):  # 제자리 회전은 원래 안 움직임 -> ALIGN_MAX 초 넘게 계속 돌 때만 끼임
            self.align_since = getattr(self, "align_since", None) or now
            # 셀49-18: 회전 명령을 주는데 차체가 안 돎 = 모서리가 장애물에 걸림 -> 바로 빠짐 (실제 1223_130017: 13초 동안 184.7° 그대로)
            ph = getattr(self, "pivot_hist", [])
            if cmd[0] == "STOP" and cmd[2] in ("A", "D") and p.heading is not None:
                ph.append((now, p.heading))
                while ph and now - ph[0][0] > self.PIVOT_STUCK_SEC + 0.3:
                    ph.pop(0)
                turned = max(abs(d.adiff(q, p.heading)) for _, q in ph)
                if now - ph[0][0] >= self.PIVOT_STUCK_SEC and turned < self.PIVOT_STUCK_DEG:
                    self.pivot_hist = []
                    return self._go_back(
                        now,
                        p,
                        f"제자리 회전을 {self.PIVOT_STUCK_SEC}초 줬는데 {turned:.0f}° 만 돎 (모서리가 장애물에 걸림)",
                    )
            else:
                ph = []
            self.pivot_hist = ph
        else:
            self.align_since = None
            self.pivot_hist = []
        long_align = self.align_since is not None and now - self.align_since > self.ALIGN_MAX
        if (
            self.f.phase == "align" and not long_align
        ):  # 셀49-12 고침: 제자리 회전 동안 쌓인 '안 움직임' 기록은 버림
            self.hist = [
                (now, p.pos)
            ]  #   (실제 1223_110830: 회전이 끝난 첫 틱에 바로 끼임으로 봐서 두 번 뒤로 빠짐, 10초 손해)
            return cmd
        if (
            now - h[0][0] >= self.STUCK_SEC
            and max(math.dist(q, p.pos) for _, q in h) < self.STUCK_M
            and (self.f.phase != "align" or long_align)
        ):
            return self._go_back(
                now,
                p,
                f"{self.STUCK_SEC:.0f}초 동안 {self.STUCK_M} m 도 못 움직임, 단계 {self.f.phase}",
            )
        return cmd

    def _go_back(self, now, p, why):
        """셀49-18: 끼임 -> 장애물 반대쪽(앞이 막히면 뒤, 뒤가 막히면 앞)으로 BACK_SEC 초 빠진 뒤 지금 자리에서 길 다시"""
        self.align_since = None
        self.back_until = now + self.BACK_SEC
        self.back_cmd = away_cmd(p.pos, p.heading if p.heading is not None else 0.0, self.B, 0.6)
        self.n_stuck = getattr(self, "n_stuck", 0) + 1
        self.hist = []
        print(
            f"[끼임] {why} ({p.pos[0]:.0f}, {p.pos[1]:.0f}) -> {self.BACK_SEC}초 {'뒤로' if self.back_cmd[0] == 'S' else '앞으로'} 빠짐 "
            f"({self.n_stuck}번째)",
            flush=True,
        )
        self.f.last = self.back_cmd
        return self.back_cmd

    def make_route(self, cells, round_it=False):
        """칸 경로 -> 주행 경로 (1 m 간격, 속도 계획). round_it: 꺾인 곳을 둥글게 (오래 걸려서 처음 길만)"""
        pts = d._resample([tuple(q) for q in cells])
        if round_it:
            old, d.CLEAR = d.CLEAR, bl.ROUND_CLEAR
            try:
                pts = d._round(pts, self.B)
            finally:
                d.CLEAR = old
        s_, v_ = d._speeds(pts)
        return d.Route(pts, s_, np.minimum(v_, d.V_MAX * (SPEED or bl.SPEED_CAP)))

    def reset(self):
        if getattr(
            self, "G", None
        ):  # 셀49-7: 처음 길은 시작할 때 만든 것을 다시 씀 (/init 이 4초 -> 바로)
            self.G.reset(w5.START)
            self.route = self.route0
        if self.C:
            self.C.reset()
        self.pose, self.f = (
            Pose(),
            (self.C.f if self.C else FollowerM5(self.route, self.B, finish=bl.finish_area())),
        )
        self.why_prev, self.t_prev = None, None
        self.t0 = self.f_csv = None
        self.SC, self.n_stuck, self.true_l1_now = None, 0, False  # 셀49-14: 판 점수도 처음부터
        self.pivot_hist = []
        self.started, self.hist, self.back_until, self.align_since = (
            False,
            [],
            0.0,
            None,
        )  # 셀49-13: 재시작 때 출발 대기·끼임 기록도 처음부터
        self.seen_prev = None
        self.done_said = False
        self.last_seen, self.ex_key, self.ex_t = None, None, -99.0
        if RISK is not None:
            RISK.reset()
        V = globals().get("VIEW")
        if V is not None:
            V.reset()
            V.set_route(self.route.pts)

    def log(self, row):
        if self.f_csv is None:
            from datetime import datetime

            path = ROOT / "logs" / "M5" / f"m5_2_drive_{datetime.now():%m%d_%H%M%S}.csv"
            path.parent.mkdir(parents=True, exist_ok=True)
            self.f_csv = open(path, "w", encoding="utf-8", newline="")  # noqa: SIM115
            self.f_csv.write(
                "t,x,z,heading,speed,ws,ww,ad,aw,view,enemy_x,enemy_z,dist,seen,phase,state,level,reason\n"
            )
            print(f"[우리] 기록 {path}", flush=True)
        self.f_csv.write(",".join(str(v) for v in row) + "\n")
        self.f_csv.flush()

    SCAN_RATE = 20.0  # 사주경계: 훑을 때 이 °/s
    LAST_LOOK = 3.0  # 가려진 지 이 초 안이면 마지막으로 본 자리를 봄
    AIM_DT = 3.0  # E18 예측 중 이 초 안의 자리를 봄 (가까운 미래)
    HALF_FOV = 24.35  # 카메라 시야 반폭 (48.7°/2)
    AIM_FIT = 20.0  # 예측 범위가 이 반폭 안이면 가운데를 그대로 봄 (여유 4°), 넘으면 그 범위만 훑음

    def _sweep(self, p, mid, half, now):
        per = 4 * half / self.SCAN_RATE
        ph = ((now - self.t0) % per) / per
        tri = 4 * ph - 1 if ph < 0.5 else 3 - 4 * ph  # -1 -> 1 -> -1
        return mid + half * tri

    def _e18_span(self, p):
        """셀49-20: 팀 E18 예측 자리(AIM_DT 초 안)를 우리 자리에서 본 방위 범위 -> (가운데, 반폭, 쓴 점 수) / 없으면 None"""
        if TEAM is None or os.environ.get("M5_AIM_AREA"):  # 시험 비교용: 예전 방식(영역 전체 훑기)
            return None
        r = TEAM.result or {}
        pts = [q for q in (r.get("e18_points") or []) if q[0] <= self.AIM_DT] or (
            r.get("e18_points") or []
        )[:1]
        if not pts:
            return None
        lo = hi = None
        ref = math.degrees(math.atan2(pts[0][1] - p.pos[0], pts[0][2] - p.pos[1]))
        for _, x, z, r95 in pts:
            d = math.hypot(x - p.pos[0], z - p.pos[1])
            b = (math.degrees(math.atan2(x - p.pos[0], z - p.pos[1])) - ref + 180) % 360 - 180
            w = 90.0 if d <= r95 else math.degrees(math.asin(min(1.0, r95 / max(d, 1e-6))))
            lo = b - w if lo is None else min(lo, b - w)
            hi = b + w if hi is None else max(hi, b + w)
        return (ref + (lo + hi) / 2) % 360, (hi - lo) / 2, len(pts)

    def _turret(self, p, enemy, seen, now):
        """포탑: 보이면 적 / 막 가려졌으면 마지막으로 본 자리 / 그 뒤엔 팀 E18이 예측한 자리 (범위가 시야보다 넓으면 그 범위만 훑음)
        / E18 예측이 없을 때만 적 영역 전체를 훑음 (실제 위치는 안 봄)"""

        def at(az, mode):
            self.aim = {"mode": mode, "az": round(az % 360, 1)}
            a = math.radians(az)
            return bl.turret_cmd(
                p.pos, p.view, (p.pos[0] + 100 * math.sin(a), p.pos[1] + 100 * math.cos(a))
            )

        if seen:
            self.aim = {
                "mode": "적 (보임)",
                "az": round(
                    math.degrees(math.atan2(enemy[0] - p.pos[0], enemy[1] - p.pos[1])) % 360, 1
                ),
            }
            return bl.turret_cmd(p.pos, p.view, enemy)
        ls = RISK.last_seen if RISK else None
        if (
            TEAM is not None and self.last_seen
        ):  # 셀49-10: 팀 모드는 우리 위험 지도를 안 돌림 -> 마지막으로 본 자리는 explain 기록
            ls = (self.last_seen[2], self.last_seen[0])
        if ls and now - self.t0 - ls[0] <= self.LAST_LOOK:
            return at(
                math.degrees(math.atan2(ls[1][0] - p.pos[0], ls[1][1] - p.pos[1])),
                "마지막으로 본 자리",
            )
        sp = self._e18_span(p)
        if sp is not None:
            mid, half, n = sp
            if half <= self.AIM_FIT:
                return at(
                    mid, f"E18 예측 자리 가운데 ({self.AIM_DT:.0f}초 안 {n}개, 범위 ±{half:.0f}°)"
                )
            return at(
                self._sweep(p, mid, half + 5.0, now),
                f"E18 예측 범위만 훑음 ({self.AIM_DT:.0f}초 안 {n}개, 범위 ±{half:.0f}°)",
            )
        b = [math.degrees(math.atan2(x - p.pos[0], z - p.pos[1])) for x, z in w5.AREA_POLY]
        mid = math.degrees(
            math.atan2(
                sum(math.sin(math.radians(a)) for a in b), sum(math.cos(math.radians(a)) for a in b)
            )
        )
        half = max(abs((a - mid + 180) % 360 - 180) for a in b) + 5.0
        return at(self._sweep(p, mid, half, now), "적 영역 전체 훑음 (E18 예측 없음)")

    STATUS_SEC = 5.0

    def view_push(self, now, p, enemy, seen, level, state, why):
        """셀49-11: 실시간 화면 한 틱 (experiments/planning/m5/viewer)"""
        t = now - self.t0
        G = getattr(self, "G", None)
        tm, msg = {}, None
        if TEAM is not None:
            msg = TEAM.latest()
            r = TEAM.result or {}
            obs = r.get("obs")
            tm = {
                "status": None if msg is None else msg["status"],
                "mode": r.get("muzzle_mode"),
                "own": None
                if msg is None
                else round(
                    float(
                        msg["risk"][
                            int(min(max(p.pos[1], 0), 299)), int(min(max(p.pos[0], 0), 299))
                        ]
                    ),
                    3,
                ),
                "vis": r.get("visible"),
                "why": r.get("reason"),
                "obs": None
                if not obs
                else [
                    round(obs["x"], 1),
                    round(obs["z"], 1),
                    None if obs.get("muzzle_az") is None else round(obs["muzzle_az"], 1),
                ],
                "e18": [
                    [round(q[1], 1), round(q[2], 1), round(q[3], 1)]
                    for q in (r.get("e18_points") or [])
                ],
                "cam": None if r.get("cam_az") is None else round(r["cam_az"], 1),
                "cam_src": r.get("cam_source"),
                "cam_info": LINK.cam_info,
            }  # 셀49-15: /info 의 playerTurretX 그대로 (점검용)
        gun = LINK.pose.view if LINK.pose is not None else None
        VIEW.push(
            {
                "t": round(t, 2),
                "us": [round(p.pos[0], 1), round(p.pos[1], 1), round(p.heading, 1)],
                "view": None if p.view is None else round(p.view, 1),
                "seen": bool(seen),
                "enemy": None
                if enemy is None
                else [
                    round(enemy[0], 1),
                    round(enemy[1], 1),
                    None if es.S.enemy_body is None else round(es.S.enemy_body, 1),
                    None if gun is None else round(gun, 1),
                ],
                "team": tm,
                "level": level,
                "decision": (G.why if G is not None else why),
                "slack": None if G is None else round(G.limit - t - G.remain(), 1),
                "limit": None if G is None else G.limit,
                "wait": state == "wait",
                "phase": self.f.phase,
                "aim": getattr(self, "aim", None),
                "score": None
                if getattr(self, "SC", None) is None
                else {
                    "total": round(self.SC.total(), 1),
                    "true_l1": round(self.SC.true_l1, 1),
                    "team_l1": round(self.SC.team_l1, 1),
                    "team_l2": round(self.SC.team_l2, 1),
                    "stuck": self.SC.stuck,
                    "true_now": bool(getattr(self, "true_l1_now", False)),
                    "done": self.SC.done,
                },
            },
            msg,
        )

    def explain(self, t, p, enemy, seen):
        """셀49-4: 우리 입장에서 적 상태 + 위험 단계와 이유 + 판단 (상태가 바뀔 때 + STATUS_SEC 초마다 한 줄)"""
        if self.L is None or enemy is None or LINK.pose is None or LINK.pose.view is None:
            return
        from tank_autonomy.decide.planning.m5 import risk as rk

        gun = LINK.pose.view  # 적 포탑 방위 (월드, 적 서버 /get_action 의 turret)
        body = es.S.enemy_body if es.S.enemy_body is not None else gun
        if seen:
            self.last_seen = (enemy, body, t)
        los = self.S.exposed(p.pos, enemy)
        lat = RISK.latest if (RISK is not None and DRIVE == "watch") else None
        team_note = ""
        if TEAM is not None:  # 셀49-10: 판단과 같은 팀 위험도 지도에서 읽음
            tlv, _ = TEAM.levels()
            lv = -1 if tlv is None else (RISK_AT(tlv, p.pos))
            team_note = " | " + TEAM.note(p.pos)
        elif lat is not None:  # 셀49-7: 판단과 같은 위험 지도에서 읽음
            lv = RISK.R.at(lat[1], p.pos) if lat[1] is not None else -1  # -1 = 방향 모름
            lv = 0 if lv == rk.AREA_CODE else lv
        else:
            lv = self.L.face_level(enemy, body, p.pos, los) if seen else 0
        ph = {"align": "방향 맞추는 중", "arrive": "도착 앞 감속", "done": "도착"}.get(
            self.f.phase, ""
        )
        if getattr(self, "G", None) is not None:
            decision = (
                (self.G.why or "위험 지도 계산 기다림") + (f", {ph}" if ph else "") + team_note
            )
        else:
            decision = (
                "정한 최단경로 그대로 (위험 무시)"
                if DRIVE == "shortest"
                else "출발 전 정한 우회 경로 그대로"
            ) + (f", {ph}" if ph else "")
        watching = bool(es._WATCH.get("on"))
        key = (seen, lv, re.sub(r"[0-9.]+", "#", decision), watching)
        if key != self.ex_key or t - self.ex_t >= self.STATUS_SEC:
            last = self.last_seen or (w5.ENEMY_START, body, -99.0)
            line = self.L.describe(t, p.pos, enemy, body, gun, seen, lv, last, watching, decision)
            if TEAM is not None:  # 셀49-10: '위험' 칸은 팀 위험도 값으로 (우리 예전 계산 문장 대신)
                m = TEAM.latest()
                v = (
                    None
                    if m is None
                    else float(
                        m["risk"][int(min(max(p.pos[1], 0), 299)), int(min(max(p.pos[0], 0), 299))]
                    )
                )
                name = (
                    "모름 (팀 지도: 적 아직 못 봄)"
                    if lv == -1 or v is None
                    else f"{('없음', 'L3급', 'L2급', 'L1급')[lv]} (팀 위험도 {v:.2f}, L1급 >= {_tr.T1}, L2급 >= {_tr.T2})"
                )
                line = re.sub(r"\| 위험 .*? \| 판단:", f"| 위험 {name} | 판단:", line, count=1)
            aim = getattr(self, "aim", None)  # 셀49-20: 포탑이 어디를 왜 보는지
            if aim:
                tag = f" | 포탑: {aim['mode']} -> {aim['az']:.0f}°"
                line = (
                    line.replace(" | [실제]", tag + " | [실제]", 1)
                    if " | [실제]" in line
                    else line + tag
                )
            print(line, flush=True)
            self.ex_key, self.ex_t = key, t

    def act(self, data):
        now = time.time()
        p = self.pose
        if not p.update(data, now, forward=self.f.last[0] != "S") or p.heading is None:
            return es.stop_cmd()
        self.t0 = self.t0 or now
        dt_tick = now - self.t_prev if self.t_prev else 0.6
        self.t_prev = now
        enemy = es.S.enemy_xz
        seen = bool(
            enemy is not None
            and self.S.in_view(p.pos, p.view, enemy)
            and self.S.exposed(p.pos, enemy)
        )
        level, state, why = "", "", ""
        if self.C:
            lat = RISK.latest if RISK else None
            lv = lat[1] if lat else None
            (ws, ww, ad, aw), why = self.C.step(
                now,
                p.pos,
                p.heading,
                p.speed or 0.0,
                lv=lv,
                level_at=(lambda q: RISK.R.at(lv, q)) if lv is not None else None,
                seen=seen,
                dt_tick=dt_tick,
            )
            state, level = self.C.state, (RISK.R.at(lv, p.pos) if lv is not None else "")
            key = re.sub(r"[0-9.]+", "#", why)  # 숫자만 바뀐 같은 판단은 다시 안 찍음
            if key != self.why_prev:
                print(
                    f"[판단] {now - self.t0:5.1f}초 ({p.pos[0]:.0f}, {p.pos[1]:.0f}) {why}",
                    flush=True,
                )
                self.why_prev = key
        elif getattr(self, "G", None) is not None and (
            TEAM is not None or (RISK is not None and (RISK.latest is not None or seen))
        ):
            if (
                TEAM is not None
            ):  # 셀49-10: 팀 위험도 지도 -> L1급/L2급/L3급 (tank_autonomy/decide/planning/m5/team_risk)
                tlv, _ = TEAM.levels()
                tvis = bool(
                    (TEAM.result or {}).get("visible")
                )  # 셀49-21: 팀 가상 인식이 적을 새로 봄 -> 경로 재탐색
                fresh = tvis and not getattr(self, "tvis_prev", False)
                self.tvis_prev = tvis
                changed, wait, why = self.G.step(now - self.t0, p.pos, tlv, dt_tick, fresh=fresh)
                if fresh and tlv is not None:
                    print(
                        f"[적 발견] {now - self.t0:5.1f}초 ({p.pos[0]:.0f}, {p.pos[1]:.0f}) 팀 인식이 적을 새로 봄 -> {why}",
                        flush=True,
                    )
            elif (
                seen and enemy is not None and es.S.enemy_body is not None
            ):  # 셀49-7: 보이면 이 틱에서 바로 계산 (0.05초) -> 판단이 한 박자 안 늦음
                RISK.push(now - self.t0, p.pos, enemy, es.S.enemy_body, True)
                RISK.latest = (
                    now - self.t0,
                    RISK.R.levels_facing(enemy, es.S.enemy_body, seen=True),
                    True,
                    0.0,
                )
                changed, wait, why = self.G.step(now - self.t0, p.pos, RISK.latest[1], dt_tick)
            else:
                changed, wait, why = self.G.step(now - self.t0, p.pos, RISK.latest[1], dt_tick)
            if changed:  # 적 포신 때문에 길을 바꿈 -> 새 길로 따라가기 다시
                self.route = self.make_route(self.G.path)
                self.f = FollowerM5(self.route, self.B, finish=bl.finish_area())
                if VIEW is not None:
                    VIEW.set_route(self.route.pts)
            ws, ww, ad, aw = self.f.step(p.pos, p.heading, p.speed or 0.0)
            if TEAM is not None and not getattr(self, "started", False):
                # 셀49-13: 출발 전 팀 지도 기다림. 실제 1223_105011·110830: 0초에 '방향 모름' 길(서쪽 269°)로 돌기 시작 -> 2.3초에 팀 지도가 와서
                #   동쪽(70°) 길로 바뀜 -> 다시 160° 돌아 출발까지 7~8초. 팀 지도가 올 때까지(최대 START_HOLD 초) 서서 기다렸다가 한 번만 돎
                m0 = TEAM.latest()
                ready = m0 is not None and m0["status"] not in ("NO_KNOWN_THREAT", "NO_INPUT")
                if (
                    ready
                    or now - self.t0 >= self.START_HOLD
                    or math.dist(p.pos, self.route.pts[0]) > 2.0
                ):
                    self.started = True
                    print(
                        f"[출발] {now - self.t0:.1f}초: "
                        + (
                            "팀 위험도 지도 받음 -> 그 지도로 정한 길로 돌기 시작"
                            if ready
                            else f"{self.START_HOLD:.1f}초 기다려도 팀 지도 없음 (적 아직 못 봄) -> '방향 모름' 길로 출발"
                        ),
                        flush=True,
                    )
                    if ready:
                        self.f = FollowerM5(
                            self.route, self.B, finish=bl.finish_area()
                        )  # 기다리는 동안 바뀐 길로 처음부터
                        ws, ww, ad, aw = self.f.step(p.pos, p.heading, p.speed or 0.0)
                else:
                    ws, ww, ad, aw = "STOP", 1.0, "", 0.0
                    self.f.last = ("STOP", 1.0, "", 0.0)
                    self.G.why = f"출발 전 팀 위험도 지도 기다림 ({now - self.t0:.1f}/{self.START_HOLD:.1f}초, 적이 보이면 바로 출발)"
            if wait:
                ws, ww, ad, aw = "STOP", 1.0, "", 0.0
                self.f.last = ("STOP", 1.0, "", 0.0)
            state = "wait" if wait else "go"
            if TEAM is not None:
                level = "" if tlv is None else RISK_AT(tlv, p.pos)
            else:
                level = RISK.R.at(RISK.latest[1], p.pos) if RISK.latest[1] is not None else ""
            t_run = now - self.t0
            if (
                t_run > self.G.limit
                and self.f.phase != "done"
                and not getattr(self, "late_said", False)
            ):
                print(
                    f"[제한 시간] {self.G.limit:.0f}초 넘음 (최단경로 시간 x 1.5) -> 실패로 기록, 그래도 끝까지 감",
                    flush=True,
                )
                self.late_said = True
        else:
            ws, ww, ad, aw = self.f.step(p.pos, p.heading, p.speed or 0.0)
        ws, ww, ad, aw = self._unstick(now, p, state, (ws, ww, ad, aw))
        self._score_tick(now, p, enemy, level)
        qe, qw = self._turret(p, enemy, seen, now)
        standing = (
            ws == "STOP"
            and (p.speed or 0.0) < 0.5
            and (self.f.phase == "drive" or not getattr(self, "started", True))
        )  # 관측·기다리는 중 (제자리 회전 아님)
        # 셀49-15: 출발 전 기다리는 동안에도 포탑을 적 영역으로 돌림 (실제 1223_114810: 기다리는 3.5초 동안 카메라가 0° 그대로라 팀 지도가 안 옴)
        if not standing and (self.f.phase != "drive" or (p.speed or 0.0) < 3.0 or ws != "W"):
            qe, qw = (
                "",
                0.0,
            )  # 제자리 회전·느릴 때는 포탑을 안 돌림 -> 차체 방향 추정이 정확 (tank_autonomy/decide/planning/m5/pose.py)
        p.turret_cmds[1] = qw * {"E": 1, "Q": -1}.get(qe, 0)
        self.explain(now - self.t0, p, enemy, seen)
        if seen != self.seen_prev and enemy is not None and self.L is None:
            print(
                f"[우리] {now - self.t0:5.1f}초 ({p.pos[0]:.0f}, {p.pos[1]:.0f}): 적 ({enemy[0]:.0f}, {enemy[1]:.0f}) "
                f"{'보임' if seen else '안 보임'} (거리 {math.dist(p.pos, enemy):.0f} m)",
                flush=True,
            )
            self.seen_prev = seen
        if RISK is not None:
            face = (
                es.S.enemy_body if DRIVE == "watch" else LINK.pose.view
            )  # watch: 포신 대신 바라보는 방향(차체)
            RISK.push(now - self.t0, p.pos, enemy, face, seen)
        if self.C and self.f.phase == "done" and not self.done_said:
            print(
                f"[조심 주행] 관측·기다림 {self.C.waits}번, 기다린 시간 {self.C.wait_total:.1f}초",
                flush=True,
            )
        if self.f.phase == "done" and not self.done_said:
            lim = getattr(self, "G", None)
            res = (
                ""
                if lim is None
                else (
                    f" / 제한 {lim.limit:.0f}초 -> "
                    + ("성공" if now - self.t0 <= lim.limit else "실패 (시간 넘음)")
                    + f", 길 바꿈 {lim.n_replan}번, 기다림 {lim.n_wait}번 ({lim.wait_total:.1f}초)"
                )
            )
            print(
                f"[우리] 도착 {now - self.t0:.1f}초 ({p.pos[0]:.0f}, {p.pos[1]:.0f}){res}",
                flush=True,
            )
            self.done_said = True
        ex, ez, dist = (
            (round(enemy[0], 2), round(enemy[1], 2), round(math.dist(p.pos, enemy), 1))
            if enemy
            else ("", "", "")
        )
        if VIEW is not None:
            self.view_push(now, p, enemy, seen, level, state, why)
        self.log(
            [
                round(now - self.t0, 2),
                round(p.pos[0], 2),
                round(p.pos[1], 2),
                round(p.heading, 1),
                round(p.speed or 0, 2),
                ws,
                ww,
                ad,
                aw,
                round(p.view, 1),
                ex,
                ez,
                dist,
                int(seen),
                self.f.phase,
                state,
                level,
                '"' + why.replace('"', "'") + '"',
            ]
        )
        return {
            "moveWS": {"command": ws, "weight": ww},
            "moveAD": {"command": ad, "weight": aw},
            "turretQE": {"command": qe, "weight": qw},
            "turretRF": {"command": "", "weight": 0.0},
            "fire": False,
        }


TEAM = None
if DRIVE == "watch" and TEAM_ON and w5.CASE:
    from tank_autonomy.decide.planning.m5 import team_risk as _tr

    _rect = _tr.area_rect(w5)
    _cfg = _tr.make_config(w5.MAP_NAME, _rect)
    _miss, _tot = _tr.missing_anchors(_cfg)
    if _miss:
        print(
            f"[팀 위험도] {w5.MAP_NAME} 적 영역 {_rect}: 미리 계산할 적 자리 {_miss}/{_tot}개 -> 지금 계산 (처음 한 번, 약 30초)",
            flush=True,
        )
        _tr.build_cache(_cfg)
    _mask = np.array([[w5.in_area(ix + 0.5, iz + 0.5) for iz in range(300)] for ix in range(300)])
    TEAM = _tr.TeamRisk(w5.MAP_NAME, _rect, _mask)
    print(
        f"[팀 위험도] 위험감지팀 원거리 위험도 지도 v0.1 (복사본 team_risk) 사용: 맵 {w5.MAP_NAME}, 예측 영역 {_rect}, "
        f"카메라 시야각 48.7°, L1급 >= {_tr.T1}, L2급 >= {_tr.T2}",
        flush=True,
    )


def RISK_AT(lv, q):
    i, j = int(min(max(q[0], 0), 299)), int(min(max(q[1], 0), 299))
    v = int(lv[i, j])
    return 0 if v == 4 else v


RISK = (
    RiskRecorder(save="--risk" in sys.argv)
    if (DRIVE == "cautious" and not w5.CASE)
    or (DRIVE == "watch" and TEAM is None)
    or (DRIVE == "shortest" and "--risk" in sys.argv)
    else None
)
#   위험 지도 그림 저장: 사용자 요청으로 꺼 둠 (2026-12-22), 켜려면 --risk. 조심 주행은 판단에 위험 지도를 쓰므로 계산만 함
OURS = Ours() if DRIVE in ("shortest", "cautious", "static", "watch") else None
VIEW = None
if (
    OURS is not None and OURS.L is not None and "--no-view" not in sys.argv
):  # 셀49-11: 실시간 화면 (끄려면 --no-view)
    from experiments.planning.m5.viewer import Viewer

    _kind = lambda n: (
        "Tree" if n.startswith("Tree") else "House" if n.startswith("House") else "Rock"
    )
    VIEW = Viewer(
        {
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
                    _kind(b.name),
                ]
                for b in OURS.B
            ],
            "start": list(w5.START),
            "finish": list(w5.FINISH),
            "hfov": 48.7,
            "T1": _tr.T1 if TEAM is not None else 0.6,
            "T2": _tr.T2 if TEAM is not None else 0.35,
            "T3": _tr.T3 if TEAM is not None else 0.01,
        },
        port=int(os.environ.get("TANK_VIEW_PORT", "5070")),
        save_dir=os.environ.get("TANK_VIEW_DIR"),
    )  # 셀49-16: 시험용 기록 폴더 따로
    VIEW.set_route(OURS.route.pts)


def player_action():
    data = request.get_json(force=True, silent=True) or {}
    if TEAM is not None:
        TEAM.action("player", data)
    LINK.us = data.get("position") or LINK.us
    try:
        LINK.cam_act = (
            float(data["turret"]["x"]) % 360.0
        )  # 셀49-17: 우리 카메라(포탑) 방위 = /get_action turret.x
    except (KeyError, TypeError, ValueError):
        pass
    if LINK.us:
        es.S.us_xz = (float(LINK.us["x"]), float(LINK.us["z"]))  # 적 견제(_watch_us)가 씀
    if OURS is None:
        return _player()
    _player()  # 팀원 코드의 기록·상태는 그대로 돌리고, 명령만 우리 것으로
    with es.S.lock:
        return es.jsonify(OURS.act(data))


def info():
    """고정된 값을 /get_action 값으로 바꿔서 원본에 넘김"""
    d = dict(request.get_json(force=True, silent=True) or {})
    LINK.cam_info = d.get("playerTurretX")  # 셀49-15: 점검용 (/info 원래 값)
    if LINK.cam_act is not None:
        # 셀49-17: 실제 1223_121821: /info playerTurretX 가 판 내내 0.0 고정 (Versus). 팀 모델의 '멈춤 감지'는 우리가 playerPos 를
        #   /get_action 위치로 바꿔 넣어서 매 틱 위치가 달라 보여 작동 안 함 -> 팀 가상 인식이 카메라를 늘 0° 로 보고 158틱 중 3틱만 '보임'
        #   -> 팀에 넘기는 /info 의 playerTurretX 를 /get_action turret.x 로 바꿈 (팀 코드는 안 고침)
        d["playerTurretX"] = LINK.cam_act
    p = LINK.pose
    for k in ("enemyPos", "enemyBodyX", "enemyTurretX", "enemySpeed", "playerPos", "playerBodyX"):
        d.pop(k, None)
    if LINK.us:
        d["playerPos"] = LINK.us
    if p.pos is not None:
        d.update(
            enemyPos={"x": p.pos[0], "y": LINK.y, "z": p.pos[1]},
            enemyBodyX=p.heading,
            enemyTurretX=p.view,
            enemySpeed=p.speed,
        )
    request._cached_json = (d, d)
    if TEAM is not None:
        TEAM.info(d)  # 고친 /info (적 위치·포탑 = 적 /get_action 값) 를 팀 가상 인식에 넣음
    return _info()


def init():
    """새 판: 보정과 행동을 처음부터"""
    with es.S.lock:
        LINK.reset()
        es.S.drv, es.S.ctrl, es.S.e_sign, es.S.fallen, es.S.cover_t = (
            es.Driver(),
            None,
            None,
            False,
            None,
        )
        es.S.enemy_xz = es.S.enemy_body = es.S.enemy_turret_raw = es.S.avoid_dir = None
        es.S.next_hide = None  # M5: hide_pass 시간표도 처음부터
        es.S.us_xz = None
        es._WATCH.update(since=None, last=None, last_t=-99.0, on=False)
        if OURS is not None:
            OURS.reset()
    if TEAM is not None:
        TEAM.init()
    return _init()


_ok = es.player.view_functions["ok"]


def ok():
    if TEAM is not None and request.path == "/update_obstacle":
        TEAM.obstacles(request.get_json(force=True, silent=True) or {})
    return _ok()


es.player.view_functions["ok"] = ok
es.enemy.view_functions["enemy_action"] = enemy_action
es.player.view_functions.update(info=info, player_action=player_action, init=init)


def main():
    es.warm_up()
    servers = [es.serve(es.player, es.PLAYER_PORT), es.serve(es.enemy, es.ENEMY_PORT)]
    print(
        f"[M5 적 복사본] 적 시작 {es.ENEMY_START}, 가림 길 {es.HIDE_LANE}, 첫 hide_pass {es.HIDE_FIRST}초 뒤, 이후 {es.HIDE_EVERY}초마다"
        + (f", seed {os.environ['TANK_ENEMY_SEED']}" if os.environ.get("TANK_ENEMY_SEED") else ""),
        flush=True,
    )
    if OURS and OURS.C:
        C = OURS.C
        print(
            f"[M5 우리] 조심 주행: 길 {C.route.length:.0f} m (순수 최단경로), 위험 구간 {C.s_in:.0f} ~ {C.s_out:.0f} m (세기 {C.f.r.v.max() / d.V_MAX:.1f} -> 안에서 0.3), "
            f"관측 자리 {C.obs_s:.0f} m ({C.route.pts[C.obs_i][0]:.0f}, {C.route.pts[C.obs_i][1]:.0f})",
            flush=True,
        )
    else:
        if OURS and OURS.L:
            print(
                f"[M5 케이스 {w5.CASE}] 맵 {w5.MAP_NAME}.map, 적 영역 = {('가운데 ' + str(w5.AREA_C) + f' 반지름 {w5.AREA_R:.0f} m 원') if getattr(w5, 'AREA_R', None) else f'다각형 꼭짓점 {len(w5.AREA_POLY)}개 (x {min(p[0] for p in w5.AREA_POLY):.0f}~{max(p[0] for p in w5.AREA_POLY):.0f}, z {min(p[1] for p in w5.AREA_POLY):.0f}~{max(p[1] for p in w5.AREA_POLY):.0f})'}, 우리 {w5.START} -> {w5.FINISH}, 적 시작 {w5.ENEMY_START}, "
                f"적은 영역 안 덜 간 칸을 골라 고르게 돌아다님",
                flush=True,
            )
            print(f"[길] {DRIVE}: {OURS.route.length:.0f} m - {OURS.route_note}", flush=True)
        else:
            print(
                f"[M5 우리] {'순수 최단경로 ' + str(round(OURS.route.length)) + ' m, 포탑은 적 쪽' if OURS else '팀원 코드 그대로 (제자리)'}",
                flush=True,
            )
    print(
        f"[M5 적] 우리 서버 {es.PLAYER_PORT}, 적 서버 {es.ENEMY_PORT} / 적 상태는 /get_action 에서 읽음 / 기록: {es.RUN_DIR}",
        flush=True,
    )
    print(
        f"  시뮬레이터: Mode = Versus -> Load Map({w5.MAP_NAME}.map) -> Start. 끄기: Ctrl+C",
        flush=True,
    )
    if (
        VIEW is not None
    ):  # 셀49-16: 화면은 따로 된 프로그램 (서버를 꺼도 안 꺼짐, 가장 새 판을 자동으로 따라감)
        from experiments.planning.m5.viewer import ensure_viewer

        started = ensure_viewer(VIEW.port)
        print(
            f"[화면] http://127.0.0.1:{VIEW.port}  ({'화면 프로그램 새로 띄움' if started else '이미 떠 있는 화면 사용'}, 이 판 기록 {VIEW.path.name})",
            flush=True,
        )
    try:
        last = t_start = time.time()
        stop_after = float(
            os.environ.get("TANK_RUN_SECS", "0")
        )  # 시험용: 이 초가 지나면 스스로 끝냄 (0 = Ctrl+C 까지)
        while not stop_after or time.time() - t_start < stop_after:
            time.sleep(1)
            if time.time() - last >= 10:
                last = time.time()
                with es.S.lock:
                    print(es.status_line(), flush=True)
                    es.TRUTH_F.flush()
    except KeyboardInterrupt:
        pass
    finally:
        with es.S.lock:
            for f in (es.TRUTH_F, es.OBS_F, es.PRED_F, es.PRED_PF_F):
                f.flush()
        for s in servers:
            s.shutdown()
        print(f"[저장] {es.RUN_DIR}", flush=True)
        if RISK is not None:
            RISK.save()
        if OURS is not None and getattr(OURS, "SC", None) is not None and not OURS.SC.done:
            print(OURS.SC.line() + "  (서버를 끌 때까지 도착 못 함)", flush=True)
        if TEAM is not None:
            TEAM.stop()


if __name__ == "__main__":
    main()
