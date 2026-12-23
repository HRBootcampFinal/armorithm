"""Versus 모드 주행 보조: 차체 방위 추정, 팀 서버로 가는 /info 보정, 아군 자동 순찰.

Versus에서는 /info의 위치·차체·포탑이 처음 값에서 멈춘다. 팀 적 서버는 /info의 차체 방위로 조향하므로 그대로 두면
적이 제자리에서 계속 돈다. 차체 방위는 어디서도 오지 않아 포탑 방위 변화로 추정한다.
  포탑 월드 방위 변화 = 차체 회전 + 포탑 명령 회전(40 × weight °/s)
  [실측] W 주행 중 차체 회전 weight당 40°/s (aim_race 기록 13,670구간 중앙값), 제자리 회전 40°/s (far_20261216_143621),
  D = 시계 방향, 시작할 때 포탑 방위 = 차체 방위.
"""
from __future__ import annotations

import json
import math
import time
from collections import deque

YAW_DPS = 40.0
SIGN = {"D": 1.0, "A": -1.0, "E": 1.0, "Q": -1.0}


def wrap(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def bearing(a, b) -> float:
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360.0


def _signed(cmd: dict, key: str) -> float:
    c = cmd.get(key) or {}
    return SIGN.get(c.get("command"), 0.0) * float(c.get("weight") or 0.0)


class HullEstimator:
    def __init__(self):
        self.h = None                # 차체 방위 (도). 처음에는 포탑 방위로 둔다 (회전량은 맞고 기준만 틀릴 수 있음)
        self.sure = False            # 기준까지 확인됨 (시작 직후이거나 이동 방향으로 확인)
        self.prev = None             # (t, pos, turret, cmd)
        self.track = deque(maxlen=40)     # 같은 방향으로 곧게 가는 동안의 위치

    def update(self, t: float, pos: tuple, turret: float, fresh: bool = False) -> None:
        """/get_action 요청이 올 때. fresh = 에피소드 시작 직후 (포탑 = 차체)."""
        if self.prev is None:
            self.h, self.sure = turret % 360.0, fresh
            return
        t0, p0, tur0, cmd = self.prev
        dt = t - t0
        ad, ws = _signed(cmd, "moveAD"), (cmd.get("moveWS") or {}).get("command")
        if dt > 1.5 or math.hypot(pos[0] - p0[0], pos[1] - p0[1]) > 40.0:       # 끊겼거나 순간이동
            self.track.clear()
            return
        turn = wrap(turret - tur0 - YAW_DPS * _signed(cmd, "turretQE") * dt)
        if (ad or abs(turn) > 6.0):       # 명령이 없는데 크게 돌면 충돌로 돌아간 것
            self.h = (self.h + turn) % 360.0
        if ws not in ("W", "S") or abs(ad) > 0.35:
            self.track.clear()
            return
        if self.track and self.track[0][1] != ws:
            self.track.clear()
        self.track.append((p0, ws))
        if math.hypot(pos[0] - self.track[0][0][0], pos[1] - self.track[0][0][1]) >= 1.5:
            m = (bearing(self.track[0][0], pos) + (180.0 if ws == "S" else 0.0)) % 360.0
            self.h = (self.h + 0.4 * wrap(m - self.h)) % 360.0 if self.sure else m
            self.sure = True
            while len(self.track) > 1 and math.hypot(pos[0] - self.track[0][0][0], pos[1] - self.track[0][0][1]) >= 1.5:
                self.track.popleft()

    @property
    def known(self):
        """확인된 차체 방위. 아직 확인 전이면 None."""
        return self.h if self.sure else None

    def sent(self, t: float, pos: tuple, turret: float, cmd: dict) -> None:
        self.prev = (t, pos, turret, cmd)


class OwnPatrol:
    """아군 순찰. 적 정답 위치는 쓰지 않는다: 보이면 관측 위치, 안 보이면 E18 1초 뒤 위치 주변을 훑는다.

    경로는 적 구역(x 100 이하) 밖의 열린 땅이다. 장애물과 9.9 m 이상, 경사 8° 이하, 물(높이 6 m 미만) 밖 (2026-12-22 지형 확인).
    """
    ROUTE = ((148.0, 110.0), (122.0, 118.0), (114.0, 85.0), (116.0, 50.0), (128.0, 25.0), (152.0, 35.0), (160.0, 80.0))
    AREA_CENTER = (50.0, 75.0)
    SPEED = 0.3                      # 최고 약 6 m/s
    ARRIVE_M = 9.0

    def __init__(self):
        self.i = None
        self.hist = deque(maxlen=60)
        self.back_until, self.fwd_since = -1.0, None
        self.last_t, self.dt, self.lost_t, self.aim = None, 0.5, None, None

    def _move(self, t, pos, hull) -> tuple:
        if self.i is None:
            self.i = min(range(len(self.ROUTE)), key=lambda k: math.dist(pos, self.ROUTE[k]))
        if math.dist(pos, self.ROUTE[self.i]) < self.ARRIVE_M:
            self.i = (self.i + 1) % len(self.ROUTE)
        self.hist.append((t, pos))
        if t < self.back_until:
            return "S", 0.5, 0.5
        old = next((p for u, p in reversed(self.hist) if t - u >= 3.0), None)
        if self.fwd_since is not None and t - self.fwd_since > 4.0 and old is not None and math.dist(old, pos) < 0.7:
            self.back_until, self.fwd_since = t + 2.0, None      # 막힘 → 2초 후진하고 다음 지점으로
            self.i = (self.i + 1) % len(self.ROUTE)
            return "S", 0.5, 0.5
        self.fwd_since = t if self.fwd_since is None else self.fwd_since
        if hull is None:
            return "W", self.SPEED, 0.0                          # 곧게 가면서 차체 방위를 알아낸다
        err = wrap(bearing(pos, self.ROUTE[self.i]) - hull)
        ad = 0.0 if abs(err) < 4.0 else math.copysign(min(max(abs(err) / 60.0, 0.1), 1.0), err)
        return "W", self.SPEED if abs(err) < 35.0 else 0.15, ad

    def _look(self, t, pos, view) -> float:
        if view["obs"] is not None:
            self.lost_t, self.aim = None, bearing(pos, view["obs"])
            return self.aim
        if self.aim is not None:
            self.lost_t = t if self.lost_t is None else self.lost_t
            if t - self.lost_t < 1.5:
                return self.aim
        c = view["pred"]
        c = self.AREA_CENTER if c is None else c
        amp = 45.0 if view["pred"] is None else 30.0
        return (bearing(pos, c) + amp * math.sin(2 * math.pi * t / 10.0)) % 360.0

    def command(self, t: float, pos: tuple, turret: float, hull, view: dict) -> dict:
        """view = {"obs": (x, z) 또는 None, "pred": (x, z) 또는 None}. 사격하지 않는다."""
        if self.last_t is not None and 0.0 < t - self.last_t < 1.5:
            self.dt += 0.3 * (t - self.last_t - self.dt)
        self.last_t = t
        ws, w, ad = self._move(t, pos, hull)
        q = wrap(self._look(t, pos, view) - turret) / (1.3 * max(self.dt, 0.1) * YAW_DPS) - ad     # 차체 회전만큼 반대로
        q = max(-1.0, min(1.0, q))
        key = lambda v, p, n: {"command": p if v > 0 else n, "weight": round(abs(v), 3)} if abs(v) >= 0.02 else {"command": "", "weight": 0.0}  # noqa: E731,E501
        return {"moveWS": {"command": ws, "weight": w}, "moveAD": key(ad, "D", "A"), "turretQE": key(q, "E", "Q"),
                "turretRF": {"command": "", "weight": 0.0}, "fire": False}


class Pilot:
    """중계 안에서 요청·응답을 고치는 부분. 팀 서버 파일은 그대로 둔다."""

    def __init__(self, session, own_auto: bool = True):
        self.s, self.own_auto = session, own_auto
        self.ep = None
        self._reset()

    def _reset(self):
        self.hull = {"player": HullEstimator(), "enemy": HullEstimator()}
        self.act, self.patrol = {}, OwnPatrol()

    def _episode(self):
        ep = self.s.e18.episode_id
        if ep != self.ep:
            self.ep = ep
            self._reset()

    def edit_info(self, data: bytes) -> bytes:
        """팀 서버로 보내는 /info: 멈춘 쪽의 위치·포탑·차체를 /get_action 값과 추정값으로 바꾼다. 멈추지 않았으면 원본 그대로."""
        frz = {k: v["frozen"] for k, v in list(self.s.frz.items())}
        wait = "enemy" not in self.act
        if not any(frz.values()) and not wait:
            return data
        d = json.loads(data)
        if wait:        # 적 /get_action이 오기 전의 차체·포탑은 멈춘 값일 수 있다. 섞이면 팀 서버가 회전 방향을 거꾸로 보정한다
            d["enemyBodyX"] = d["enemyTurretX"] = None
        for side, name in (("player", "player"), ("enemy", "enemy")):
            a = self.act.get(side)
            if frz.get(side) and a:
                d[f"{name}Pos"], d[f"{name}TurretX"], d[f"{name}BodyX"] = a[0], a[1], self.hull[side].h
        return json.dumps(d).encode()

    def on_response(self, side: str, data: bytes, body: bytes) -> bytes:
        """/get_action 응답이 나가기 직전. 아군 자동 주행이면 응답을 순찰 명령으로 바꾼다."""
        self._episode()
        d, cmd, t = json.loads(data), json.loads(body), time.monotonic()
        p = d["position"]
        pos, tur = (float(p["x"]), float(p["z"])), float(d["turret"]["x"]) % 360.0
        f, now = self.s.frame, self.s.info_t
        est = self.hull[side]
        est.update(t, pos, tur, fresh=now is not None and now < 3.0)
        self.act[side] = (p, tur)
        self.s.hull[side] = est.known
        if side == "player" and self.own_auto:
            obs = f["obs"] if f else None
            r = self.s.result
            pts = r["e18_points"] if r and r["episode_id"] == self.ep else []
            cmd = self.patrol.command(t, pos, tur, est.known, {"obs": (obs["x"], obs["z"]) if obs else None,
                                                           "pred": (pts[0][1], pts[0][2]) if pts else None})
            body = json.dumps(cmd).encode()
        est.sent(t, pos, tur, cmd)
        return body
