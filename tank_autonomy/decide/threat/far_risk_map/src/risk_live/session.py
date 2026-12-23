"""실시간 세션. HTTP와 무관하게 시험할 수 있다.

on_info(/info 본문)마다: 시각 검사 → 정답 프레임 → 시야 판정·가상 인식 → 보일 때만 추적기 입력.
worker 스레드: 항상 가장 새 프레임으로 E18·위험도 지도를 계산한다 (밀린 프레임은 건너뛴다).

Versus 모드에서는 /info의 위치가 멈춘다(B안 3-4). /info가 멈춘 쪽은 /get_action 값을 쓴다
(적 차체 방위는 drive.py가 추정한 값이 있을 때만 가상 인식에 넣는다).
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import replace
from typing import Callable, Optional

import numpy as np

from evaluation.fake_perception import FakePerception
from evaluation.ground_truth import gt_from_info
from evaluation.los import EvalTerrain
from evaluation.visibility import VISIBLE, TerrainVisibility
from risk_engine.inputs.sim_adapter import parse_action, parse_obstacles
from risk_map import export as EX
from risk_map.config import resolve
from risk_map.context import load_obstacle_boxes
from risk_map.engine import RiskMapEngine

from .e18_source import E18Source
from .sight import DEFAULT_HFOV_DEG, SightGate

RESTART_BACK_S = 5.0        # 시각이 이만큼 되돌아가면 재시작 (예측팀 RESTART_BACK과 같음)
MAP_SAME_FRAC = 0.8         # 상자의 80% 이상이 저장값과 같으면 같은 맵. 물리 효과로 집(House)은 실행마다 최대 수 m 움직인다
FROZEN_MOVE = 1.0           # /info가 그대로인데 /get_action과 이만큼(m 또는 도) 넘게 다르면 /info 정지로 본다
FROZEN_JUMP_M = 15.0        # 이보다 크게 다르면 바로 /info 정지 (최고 속력 약 20 m/s × 수신 간격 0.5 s보다 큼)


class LiveSession:
    def __init__(self, rm_cfg: dict, engine: Optional[RiskMapEngine] = None, hfov_deg: float = DEFAULT_HFOV_DEG,
                 seed: int = 0, on_result: Optional[Callable] = None, warmup: int = 4):
        self.cfg = rm_cfg
        self.eng = engine or RiskMapEngine(rm_cfg)
        tl = self.eng.ctx.cfg["terrain_local"]
        ter = EvalTerrain(np.load(resolve(tl["heightmap"])), tl["heightmap_size_m"], tl["height_scale_m"])
        self.boxes = load_obstacle_boxes(rm_cfg["map"]["obstacle_capture"])
        self.gate = SightGate(TerrainVisibility(ter, self.boxes, source="Terrain006 + longdist2 상자 (원본 좌표)"), hfov_deg)
        self.seed, self.on_result = seed, on_result
        self.warmup = warmup         # 에피소드 시작 때 양쪽 /get_action을 기다리는 최대 /info 수 (멈춘 위치를 관측으로 넣지 않으려고)
        self.e18 = E18Source(float(rm_cfg["e18"]["cells_m"]))
        self.cv = threading.Condition()
        self.events = deque(maxlen=40)
        self.warn: dict = {}
        self.counts = {"info": 0, "dropped": 0, "bad": 0, "maps": 0, "errors": 0}
        self.act: dict = {}
        self.frz: dict = {}
        self.hull: dict = {}         # drive.Pilot이 추정한 차체 방위 {side: 도 또는 None}
        self.info_t: Optional[float] = None      # 마지막으로 받은 /info 시각
        self.init_pending = False
        self.enemy_called = False
        self.result: Optional[dict] = None       # 화면용
        self.stop_flag, self.thread = False, None
        self._reset_episode()

    # ------------------------------------------------------------ 상태
    def _reset_episode(self):
        self.fake = FakePerception(seed=self.seed, visibility=self.gate)
        self.frame = None            # 가장 새 프레임 {t, wall, own, cam_az, vis, why, obs, truth}
        self.last_obs = None
        self.n_frame, self.n_done, self.n_wait = 0, 0, 0
        self.latest_msg = None       # 재시작 전 지도를 경로팀이 받아 가지 않게 비운다

    def _event(self, t, text):
        self.events.append({"t": None if t is None else round(t, 1), "text": text})

    def on_init(self):
        with self.cv:
            self.init_pending = True

    def on_obstacles(self, body) -> None:
        boxes, _ = parse_obstacles(body)
        if not boxes:
            return
        diff = [min(max(abs(p - q) for p, q in zip(b, s)) for s in self.boxes) for b in boxes]
        moved = [d for d in diff if d > 0.1]
        with self.cv:
            self.gate.terrain.set_boxes(boxes)
            if len(boxes) == len(self.boxes) and len(moved) <= (1.0 - MAP_SAME_FRAC) * len(boxes):
                self.warn.pop("map", None)
                if moved:
                    self._event(None, f"longdist2 확인. 집 등 {len(moved)}개는 저장 위치와 최대 {max(moved):.1f} m 차이")
            else:
                self.warn["map"] = f"시뮬레이터 장애물({len(boxes)}개)이 longdist2({len(self.boxes)}개)와 다릅니다. 맵을 확인하세요."

    def on_action(self, side: str, body) -> None:
        a, _, _ = parse_action(body)
        if a:
            with self.cv:
                if side == "enemy":
                    self.enemy_called = True
                    self.warn.pop("enemy", None)
                self.act[side] = (time.monotonic(), a["position"], a["turret_az"], a["gun_pitch"])

    def _frozen(self, side: str, pos: tuple, az: float) -> bool:
        """/info 값이 멈췄는가 (Versus). 전차가 서 있어도 알아채도록 움직임이 아니라 /get_action과의 차이로 판단한다.

        - 차이가 FROZEN_JUMP_M를 넘으면 바로 멈춤 (수신 시차로는 생길 수 없는 거리)
        - /info가 세 번 이상 똑같은데 /get_action과 FROZEN_MOVE 넘게 다르면 멈춤
        """
        a, f = self.act.get(side), self.frz.get(side)
        if f is None or f["info"] != (pos, az):
            f = self.frz[side] = {"info": (pos, az), "n": 0, "frozen": False}
        f["n"] += 1
        if a is None:
            return False
        d = math.hypot(a[1][0] - pos[0], a[1][2] - pos[1])
        if d > FROZEN_JUMP_M or (f["n"] >= 3 and (d > FROZEN_MOVE or abs((a[2] - az + 180) % 360 - 180) > FROZEN_MOVE)):
            f["frozen"] = True
        return f["frozen"]

    def on_info(self, body) -> bool:
        """/info 한 건. 반환: 새 프레임으로 받아들였는지."""
        wall = time.monotonic()
        g = gt_from_info(body, wall)
        with self.cv:
            self.counts["info"] += 1
            if g is None:
                self.counts["bad"] += 1
                self.warn["info"] = "/info에 필요한 값이 없습니다 (Log Mode와 적 전차 설정 확인)."
                return False
            self.warn.pop("info", None)
            self.info_t = g.t
            if not self.enemy_called and self.counts["info"] >= 10:
                self.warn["enemy"] = ("시뮬레이터가 적 서버(5100)를 부르지 않아 적이 움직이지 않습니다. Mode를 Versus로, "
                                      "Red Url을 http://127.0.0.1:5100으로 저장한 뒤 다시 시작하세요.")
            if self.frame is not None and g.t <= self.frame["t"]:
                if self.frame["t"] - g.t > RESTART_BACK_S or (self.init_pending and g.t < self.frame["t"]):
                    self.e18.new_episode()
                    self._reset_episode()
                    self.act, self.frz, self.hull = {}, {}, {}
                    self._event(g.t, "시뮬레이터 재시작: 이전 정보 삭제")
                else:
                    self.counts["dropped"] += 1        # 순서가 뒤바뀌어 온 메시지
                    return False
            self.init_pending = False
            cam = body.get("playerTurretX")
            cam = float(cam) % 360.0 if isinstance(cam, (int, float)) else None
            # 멈춤 판정은 대기 중에도 한다. 늦으면 그동안 Pilot.edit_info가 멈춘 값을 팀 서버에 그대로 넘긴다
            own_frozen = cam is not None and self._frozen("player", (g.px, g.pz), cam)
            enemy_frozen = self._frozen("enemy", (g.ex, g.ez), g.e_turret_az)
            if self.frame is None and len(self.act) < 2 and self.n_wait < self.warmup:
                self.n_wait += 1
                return False
            src = "info"
            if own_frozen:
                p, cam, src = self.act["player"][1], self.act["player"][2], "get_action"
                g = replace(g, px=p[0], py=p[1], pz=p[2])
            if enemy_frozen:
                p = self.act["enemy"][1]
                g = replace(g, ex=p[0], ey=p[1], ez=p[2], e_turret_az=self.act["enemy"][2], e_body_az=self.hull.get("enemy"),
                            anomaly="enemyPos.y < 0 (V-17)" if p[1] < 0 else None)
                src = "get_action"
            self.gate.cam_az = cam
            msg = self.fake.step(g)
            tr = next((x for x in msg["tracks"] if x["state"] == "OBSERVED"), None)
            obs = None
            if tr is not None:                         # 보일 때만 관측 전달. PREDICTED/LOST 트랙은 쓰지 않는다 (E18이 담당)
                obs = {"t": g.t, "x": tr["position"]["x"], "z": tr["position"]["z"],
                       "muzzle_az": tr["muzzle_az_deg"], "muzzle_sigma": tr["muzzle_sigma_deg"]}
                ack = self.e18.observe(dict(tr, body_sigma_deg=msg["noise"]["sigma_body_deg"]), g.t)
                self.last_obs = obs
                if ack["accepted"]:
                    self.warn.pop("e18", None)
                else:
                    self.warn["e18"] = f"E18이 관측을 거부: {ack['reason']}"
            before = self.frame["vis"] if self.frame else None
            vis = msg["visibility"]
            if vis != before and (before is not None or vis == VISIBLE):
                self._event(g.t, "적 관측 시작" if vis == VISIBLE else f"관측 끊김: {msg['visibility_reason']}")
            self.frame = {"t": g.t, "wall": wall, "own": (g.px, g.pz), "cam_az": cam, "source": src, "vis": vis,
                          "why": msg["visibility_reason"], "obs": obs,
                          "truth": {"x": g.ex, "z": g.ez, "muzzle": g.e_turret_az}}     # 화면 비교용. 계산에는 안 씀
            self.n_frame += 1
            self.cv.notify_all()
            return True

    # ------------------------------------------------------------ 지도 계산
    def compute_once(self) -> Optional[dict]:
        """가장 새 프레임으로 한 번 계산. 새 프레임이 없으면 None."""
        with self.cv:
            if self.frame is None or self.n_frame == self.n_done:
                return None
            fr, last_obs, self.n_done = dict(self.frame), self.last_obs, self.n_frame
            t0 = time.perf_counter()
            msg18 = self.e18.message(fr["t"])
            e18_ms = (time.perf_counter() - t0) * 1e3
        if last_obs is not None:
            self.eng.note_obs(last_obs, msg18["episode_id"])       # 계산하는 동안 지나간 관측도 반영
        r = self.eng.update(fr["t"], fr["obs"], msg18, own_xz=fr["own"])
        r.basis["own_source"] = "simulator:" + fr["source"]
        r.basis["perception"] = {"source": "FakePerception/terrain_los", "synthetic": True, "visible": fr["vis"] == VISIBLE,
                                 "reason": fr["why"], "hfov_deg": self.gate.hfov}
        r.basis["e18_source"] = "C1.03 EnemyTracker/particle"
        msg = EX.encode(r, self.cfg, self.eng.ctx.map_sha256)
        txt = EX.dumps(msg)
        now = time.monotonic()
        ox, oz = fr["own"]
        own_risk = None
        if r.status != "NO_KNOWN_THREAT" and self.eng.cache.in_map(ox, oz):
            own_risk = float(r.risk[int(oz), int(ox)])
        res = {"seq": r.seq, "episode_id": r.episode_id, "t": fr["t"], "status": r.status, "degraded": r.degraded,
               "visible": fr["vis"] == VISIBLE, "reason": fr["why"], "own": [ox, oz], "own_risk": own_risk, "obs": fr["obs"],
               "t_last_obs": msg18["t_last"], "e18_status": msg18["status"],
               "e18_points": [[p["dt"], p["x"], p["z"], p["radius95"]] for p in msg18["points"] or []],
               "muzzle_mode": r.basis.get("muzzle_mode"), "muzzle_az": r.basis.get("muzzle_az_deg"),
               "e18_mode": r.basis.get("e18_mode"),
               "slices": [[dt, [[round(v, 3) for v in q] for q in reps]] for dt, reps in r.slices],
               "risk": msg["risk"]["data"], "hold": msg["masks"]["hold"]["data"],
               "e18_ms": e18_ms, "map_ms": r.timing_ms["total"], "latency_ms": (now - fr["wall"]) * 1e3}
        with self.cv:
            if msg18["episode_id"] != self.e18.episode_id:      # 계산 중에 재시작됨 → 버린다
                return None
            self.latest_msg, self.result = txt, res
            self.counts["maps"] += 1
        if self.on_result:
            self.on_result(res, txt, fr)
        return res

    def _loop(self):
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.stop_flag or self.n_frame != self.n_done)
                if self.stop_flag:
                    return
            try:
                self.compute_once()
                self.warn.pop("calc", None)
            except Exception as e:  # noqa: BLE001  한 프레임 실패로 시연 전체가 멈추지 않게 하고 화면에 표시
                import traceback
                traceback.print_exc()
                with self.cv:
                    self.counts["errors"] += 1
                    self.warn["calc"] = f"지도 계산 오류: {type(e).__name__}: {e}"

    def start(self):
        self.thread = threading.Thread(target=self._loop, daemon=True, name="risk-map")
        self.thread.start()
        return self

    def stop(self):
        with self.cv:
            self.stop_flag = True
            self.cv.notify_all()
        if self.thread:
            self.thread.join(5.0)

    def state(self, have_seq: int = -1) -> dict:
        """화면용 상태. 지도 배열은 화면이 가진 seq와 다를 때만 보낸다."""
        with self.cv:
            f, now = self.frame, time.monotonic()
            live = None if f is None else {"t": f["t"], "age_s": now - f["wall"], "own": f["own"], "cam_az": f["cam_az"],
                                           "visible": f["vis"] == VISIBLE, "reason": f["why"], "obs": f["obs"],
                                           "last_obs": self.last_obs, "truth": f["truth"], "source": f["source"]}
            res = self.result
            if f is None or (res is not None and res["episode_id"] != self.e18.episode_id):
                res = None                                 # 재시작 직후 이전 에피소드 지도는 보이지 않게
            if res is not None and res["seq"] == have_seq:
                res = {k: v for k, v in res.items() if k not in ("risk", "hold")}
            return {"live": live, "map": res, "warn": list(self.warn.values()), "events": list(self.events)[-8:],
                    "counts": dict(self.counts), "hfov": self.gate.hfov, "valid_s": self.cfg["output"]["valid_s"]}
