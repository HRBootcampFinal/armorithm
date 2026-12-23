"""입력 수신기: 메시지를 받아 세션·순서 규칙과 품질 판정을 적용하고, 판단 1회분 InputFrame을 만든다.

메시지 봉투 Msg(kind, body, t_recv, channel="player")
  kind: init | info | action | obstacles | bullet | tracks | terrain | turret | 그 밖(무시하고 기록)
        action = 시뮬레이터가 우리 서버에 보내는 /get_action 요청 본문 (아군 position·turret)
  body: 파싱된 JSON (dict) 또는 None
  t_recv: 수신 시각 (초, 단조 증가하는 수신 측 시계)
  channel: "player"만 받는다. 적 서버(5100) 메시지는 적의 실제 값(GT)이므로 본문을 보지 않고 거부한다.
process()는 어떤 입력에도 예외를 내지 않는다. 처리 기록 dict를 돌려준다.

아군 상태 (입력 모드: config input.mode, 가용표: availability.py)
  필드마다 출처(/info, /get_action, 계산, 없음)를 가용표로 정하고, 필드별 품질을 매긴다.
  품질이 Q_OK가 아닌 필드는 OwnState에 **None**으로 넣는다. 값이 메시지에 있어도, 갱신이 멈췄어도 값이 나가지 않는다.
  quality.own       아군 /info 수신 흐름 상태 (시각 기준 신선도). 값을 써도 되는지는 아래 own_pose를 본다.
  quality.own_pose  위치·포탑·포신이 모두 Q_OK일 때만 Q_OK. 판단 모듈은 이것과 own_fields만 본다.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any, Optional

import numpy as np

from .. import config as _config
from ..quality import Q
from . import availability, perception_adapter, sim_adapter, terrain_adapter, turret_adapter
from .freeze import CrossSource, ExactRepeat, IdenticalSpan
from .model import InputFrame, InputQuality, OwnState
from .session import ACCEPT, CROSS_EPISODE, DUPLICATE, OUT_OF_ORDER, SessionTracker

_ACTION_Q = {DUPLICATE: Q.DUPLICATE, OUT_OF_ORDER: Q.OUT_OF_ORDER, CROSS_EPISODE: Q.CROSS_EPISODE}


@dataclass(frozen=True)
class Msg:
    kind: str
    body: Any
    t_recv: float
    channel: str = "player"


# 품질이 여러 개일 때 대표로 보일 순서 (앞일수록 심각)
_SEVERITY = (Q.FROZEN, Q.MISSING, Q.INVALID, Q.STALE, Q.NOT_AVAILABLE, Q.INIT_PENDING, Q.NOT_RECEIVED, Q.OK)


def worst(qs) -> Q:
    qs = set(qs)
    for q in _SEVERITY:
        if q in qs:
            return q
    return Q.OK


class InputReceiver:
    def __init__(self, cfg: dict, use_local_terrain: bool = True):
        self.cfg = cfg
        self.session = SessionTracker.from_config(cfg)
        self.turret, issues = turret_adapter.spec_from_config(cfg)
        self.turret_q = Q.OK if self.turret else Q.INVALID
        self._hm = None
        if use_local_terrain and cfg.get("terrain_local"):
            p = _config.project_path(cfg["terrain_local"]["heightmap"])
            try:
                self._hm = np.load(p)
            except OSError:
                self._hm = None
        self.terrain = None
        self.terrain_q = Q.NOT_RECEIVED
        self.boxes = None
        # 장애물 수신 근거 (v8 P-2): 미수신·빈 목록·있음을 구분해 기록한다. 품질 판정 규칙은 바꾸지 않는다
        self.obstacle_log = {"state": "NOT_RECEIVED", "count": None, "t_recv": None, "episode": None, "messages": 0,
                             "empty_messages": 0, "last_nonempty_t_recv": None}
        self.stream = {"init_recv": None, "info_msgs": 0, "action_msgs": 0, "last_info_recv": None, "last_action_recv": None}
        # 설정 미정이라 대신 쓰는 값 (A-2): 키 없음(MISSING)과 null(NULL)을 구분해 늘 기록한다
        ov = cfg.get("own_vehicle", {})
        self.config_fallbacks = []
        if ov.get("max_speed_fwd_m_s_per_weight") is None:
            self.config_fallbacks.append({
                "key": "own_vehicle.max_speed_fwd_m_s_per_weight",
                "configured": "MISSING" if "max_speed_fwd_m_s_per_weight" not in ov else "NULL",
                "used": 0.0, "used_by": ["F6 시작 위치 확인", "F1c /info–/get_action 교차 확인"],
                "effect": "이동 여유 0 → 허용 거리가 start_tol_m만 남아 FROZEN 판정이 늘 수 있음 (보수적)"})
        inp = cfg["input"]
        self.mode = inp["mode"]
        if self.mode not in availability.MODES + (None,):
            # 실행 중 덮어쓴 설정은 config.validate를 거치지 않으므로 여기서 막는다 (v8 P-4). null은 설계상 허용(전부 판단 보류)
            raise _config.ConfigError(f"input.mode는 {availability.MODES} 또는 null (받은 값: {self.mode!r})")
        fr = inp["freeze"]
        self.info_fields = tuple(f for f in availability.OWN_FIELDS if availability.source(self.mode, f)[0] == "info")
        self.f_info_pos = ExactRepeat(fr["info_pos_repeat_n"])
        self.f_info_pos_x = CrossSource(fr["cross_info_n"], fr["pos_tol_m"])
        self.f_info_tur_x = CrossSource(fr["cross_info_n"], fr["turret_tol_deg"], angular=True)
        self.f_action = IdenticalSpan(fr["action_identical_max_s"])
        self._init_recv = None
        self.start_xz = None
        self.start_checked = {"info": True, "action": True}
        self._reset_episode_state()

    def _start_mismatch(self, stream: str, x: float, z: float, t_recv: float) -> Optional[str]:
        """F6: /init 뒤 첫 값이 시작 위치(blStart)에서 (start_tol_m + 최고 속도×경과 시간)보다 멀면 이전 에피소드 값이다."""
        if self.start_checked.get(stream, True) or self.start_xz is None:
            return None
        self.start_checked[stream] = True
        fr = self.cfg["input"]["freeze"]
        vmax, note = self._vmax()
        lim = fr["start_tol_m"] + vmax * max(0.0, t_recv - self._init_recv)
        d = ((x - self.start_xz[0]) ** 2 + (z - self.start_xz[1]) ** 2) ** 0.5
        return f"F6 재시작 뒤 첫 {stream} 위치가 시작 위치에서 {d:.1f} m (허용 {lim:.1f} m{note})" if d > lim else None

    def _vmax(self):
        """최고 속도. 설정이 없거나 null이면 이동 여유 0으로 계산하고(더 엄격한 쪽) 사유에 그 사실을 적는다 (v8 P-5).
        이전 코드도 같은 수치(or 0.0)였으나 null을 조용히 0으로 바꿨다."""
        v = self.cfg.get("own_vehicle", {}).get("max_speed_fwd_m_s_per_weight")
        return (0.0, ", 최고 속도 설정 없음 → 이동 여유 0") if v is None else (float(v), "")

    def _reset_episode_state(self):
        self.own = None                 # 마지막 수용 /info 판독값 (dict: t, 가용 필드)
        self.own_recv = None
        self.info_frozen = {}           # 필드 → 사유 (마지막 수용 /info 기준)
        self.info_latched = None        # F6로 잡은 /info 위치 (값이 바뀔 때까지 멈춤 유지)
        self.info_problem = {}          # 마지막 /info가 거부됐을 때 필드 → MISSING/INVALID (수용되면 비움)
        self.info_problem_recv = None
        keep = self._init_recv is not None and getattr(self, "action_recv", None) is not None \
            and self.action_recv >= self._init_recv
        if not keep:                    # /init 뒤에 받은 /get_action은 새 에피소드 것이므로 남긴다
            self.action = None
            self.action_recv = None
            self.action_prev = None     # (값, 수신 시각) 속도 계산용
            self.action_problem = None
            self.action_frozen_reason = None
            self.action_latched = None
            self.cmd = None
            self.f_action.reset()
        for d in (self.f_info_pos, self.f_info_pos_x, self.f_info_tur_x):
            d.reset()
        self.track_obs: dict = {}       # track_id → (t_last_obs, 반복 횟수)
        self.tracks: dict = {}
        self.track_last_gen: dict = {}
        self.shots: list = []
        self.notes: list = []

    # ── 진입점 ──
    def process(self, msg: Msg) -> dict:
        rec = {"kind": msg.kind, "t_recv": msg.t_recv, "episode": self.session.episode}
        try:
            if getattr(msg, "channel", "player") != "player":
                # 적 서버 메시지(적의 실제 위치·포탑 = GT)는 본문을 읽지 않는다
                rec.update(action="REJECT", reason="channel", channel=str(msg.channel))
                rec["episode"] = self.session.episode
                return rec
            h = getattr(self, f"_on_{msg.kind}", None)
            if h is None:
                rec["action"] = "IGNORED"
            else:
                h(msg, rec)
        except Exception as e:            # 수신기 자체 오류도 멈추지 않고 기록
            rec.update(action="ERROR", error=f"{type(e).__name__}: {e}")
        rec["episode"] = self.session.episode
        return rec

    def _on_init(self, msg, rec):
        self.session.on_init()
        self._init_recv = msg.t_recv
        self.stream = {"init_recv": msg.t_recv, "info_msgs": 0, "action_msgs": 0, "last_info_recv": None,
                       "last_action_recv": None}
        b = msg.body if isinstance(msg.body, dict) else {}
        try:
            self.start_xz = (float(b["blStartX"]), float(b["blStartZ"]))   # 아군 시작 위치만 읽는다 (rdStart* = 적, 읽지 않음)
        except (KeyError, TypeError, ValueError):
            self.start_xz = None
        self.start_checked = {"info": False, "action": False}
        # 이전 에피소드의 /get_action 값은 버린다 (시각 필드가 없어 나중에 가릴 수 없음)
        self.action = self.action_recv = self.action_prev = self.action_problem = self.action_frozen_reason = None
        self.action_latched = None
        self.cmd = None
        self.f_action.reset()
        rec["action"] = "INIT"

    def _on_info(self, msg, rec):
        self.stream["info_msgs"] += 1
        self.stream["last_info_recv"] = msg.t_recv
        own, q, probs, ignored = sim_adapter.parse_info_mode(msg.body, self.cfg["bounds"], self.info_fields)
        rec["ignored_fields"] = ignored
        if own is None:
            rec.update(action="REJECT", quality=q.value, issues=[f"{k}: {v.value}" for k, v in probs.items()])
            if "time" not in probs:             # 시각은 정상 → 이 필드들이 지금 없다/틀리다는 뜻
                self.info_problem, self.info_problem_recv = probs, msg.t_recv
            return
        d = self.session.on_info(own["t"], msg.t_recv)
        rec["time"] = own["t"]
        if d.action != ACCEPT:
            rec.update(action="DROP", quality=_ACTION_Q[d.action].value)
            return
        if d.new_episode_reason:
            self._reset_episode_state()
            rec["new_episode"] = d.new_episode_reason
        self.own, self.own_recv = own, msg.t_recv
        self.info_problem, self.info_problem_recv = {}, None
        self.info_frozen = self._detect_info_frozen(own)
        rec.update(action="ACCEPT", quality=Q.OK.value)
        if self.info_frozen:
            rec["frozen"] = sorted(self.info_frozen)

    def _detect_info_frozen(self, own: dict) -> dict:
        """F1·F1b·F3·F6. 반환: {필드: 사유}."""
        out = {}
        if "position" in own:
            pos = own["position"]
            f6 = self._start_mismatch("info", pos[0], pos[2], self.own_recv)
            if f6:
                self.info_latched = pos
            if self.info_latched is not None and pos == self.info_latched:
                out["position"] = f6 or "F6 이전 에피소드 값이 그대로"
                self.f_info_pos.update(pos)
            elif self.f_info_pos.update(pos):
                out["position"] = f"F1 /info 위치가 {self.f_info_pos.count}번 연속 완전히 같음"
            elif self._info_action_gap(pos):
                out["position"] = self._info_action_gap(pos)
            elif self.f_info_pos_x.on_info((pos[0], pos[2])):
                out["position"] = "F1b /info 위치는 그대로인데 /get_action 위치는 움직임"
        if "turret_az" in own and "gun_pitch" in own:
            if self.f_info_tur_x.on_info((own["turret_az"], own["gun_pitch"])):
                out["turret_az"] = out["gun_pitch"] = "F3 /info 포탑은 그대로인데 /get_action 포탑은 움직임"
        if "position" in out:                   # 같은 /info 흐름의 다른 값도 믿지 않는다
            for f in self.info_fields:
                out.setdefault(f, "같은 /info 흐름의 위치가 멈춤")
        return out

    def _info_action_gap(self, pos) -> Optional[str]:
        """F1c: /info 위치와 가장 최근 /get_action 위치의 거리가 (최고 속도 × 수신 시각 차 + start_tol_m)보다 크면
        둘 중 하나가 갱신되지 않은 것이다 → /info 위치를 쓰지 않는다 (첫 프레임에서도 잡힘)."""
        if self.action is None or self.own_recv is None:
            return None
        lag = abs(self.own_recv - self.action_recv)
        if lag > self.cfg["input"]["action_stale_after_s"]:
            return None
        vmax, note = self._vmax()
        lim = vmax * (lag + 0.1) + self.cfg["input"]["freeze"]["start_tol_m"]
        a = self.action["position"]
        d = ((pos[0] - a[0]) ** 2 + (pos[2] - a[2]) ** 2) ** 0.5
        return f"F1c /info 위치가 /get_action 위치와 {d:.1f} m 다름 (허용 {lim:.1f} m{note})" if d > lim else None

    def _on_action(self, msg, rec):
        """/get_action 요청 본문 (아군 position·turret). 허용 키만 읽는다."""
        self.stream["action_msgs"] += 1
        self.stream["last_action_recv"] = msg.t_recv
        act, q, issues = sim_adapter.parse_action(msg.body, self.cfg["bounds"])
        if act is None:
            rec.update(action="REJECT", quality=q.value, issues=issues)
            self.action_problem = (q, msg.t_recv)
            return
        if self.action_recv is not None and msg.t_recv < self.action_recv:
            rec.update(action="DROP", quality=Q.OUT_OF_ORDER.value)
            return
        rec["ignored_fields"] = act.pop("ignored")
        val = (act["position"], act["turret_az"], act["gun_pitch"])
        f5 = self._start_mismatch("action", act["position"][0], act["position"][2], msg.t_recv) \
            or self._command_mismatch(act, msg.t_recv) or self._coast_mismatch(act, msg.t_recv)
        if f5:
            self.action_latched = (val, f5)
        elif self.action_latched is not None and self.action_latched[0] == val:
            f5 = self.action_latched[1] + " (감지 뒤 값 변화 없음)"
        else:
            self.action_latched = None
        if self.action is not None:
            self.action_prev = (self.action, self.action_recv)
        self.action, self.action_recv, self.action_problem = act, msg.t_recv, None
        f2, span = self.f_action.update(val, msg.t_recv)
        self.action_unchanged_s = span
        if f5:
            self.action_frozen_reason = f5
        elif f2:
            self.action_frozen_reason = f"F2 /get_action 값이 {span:.2f} s 그대로"
        else:
            self.action_frozen_reason = None
        self.f_info_pos_x.on_action((act["position"][0], act["position"][2]))
        self.f_info_tur_x.on_action((act["turret_az"], act["gun_pitch"]))
        frozen = self.action_frozen_reason is not None
        rec.update(action="ACCEPT", quality=(Q.FROZEN if frozen else Q.OK).value, unchanged_s=round(span, 3))
        if frozen:
            rec["frozen_reason"] = self.action_frozen_reason

    def _on_command(self, msg, rec):
        """우리가 /get_action 응답으로 보낸 명령 (모델 자신의 출력, GT 아님). F5 명령-변화 일치 확인에만 쓴다."""
        b = msg.body if isinstance(msg.body, dict) else {}

        def part(k, allowed):
            v = b.get(k)
            if not isinstance(v, dict) or v.get("command") not in allowed:
                return None, 0.0
            w = v.get("weight")
            return v["command"], (float(w) if isinstance(w, (int, float)) and not isinstance(w, bool) else 0.0)

        mv, mw = part("moveWS", ("W", "S"))
        yc, yw = part("turretQE", ("Q", "E"))
        pc, pw = part("turretRF", ("R", "F"))
        prev = self.cmd
        since = prev["move_since"] if prev and mv and prev["move"] == mv and prev["move_w"] == mw else msg.t_recv
        self.cmd = {"t_recv": msg.t_recv, "move": mv, "move_w": mw if mv else 0.0, "move_since": since,
                    "yaw_w": yw if yc else 0.0, "pitch_w": pw if pc else 0.0, "pitch_dir": pc}
        rec["action"] = "ACCEPT"

    def _command_mismatch(self, act: dict, t_recv: float) -> Optional[str]:
        """F5: 직전 /get_action에 응답으로 보낸 명령대로라면 값이 바뀌어야 하는데 그대로면 멈춤.

        포탑 선회(Q·E)는 한계가 없어 예상 변화가 확실하다: 40×weight×Δt가 turret_tol_deg×4 이상일 때만 본다.
        이동(W·S)은 같은 명령이 move_settle_s 넘게 이어지고 weight ≥ move_min_weight일 때만 본다.
        (장애물에 막혀 정말 못 움직인 경우도 FROZEN이 된다 → 판단 보류 쪽 오탐이며 안전 쪽이다)
        고저(R·F)는 한계에 닿으면 정말로 멈춘다. versus에서는 차체 기울기를 받을 수 없으므로, 지형 격자에서 구한
        주변 최대 경사 s로 월드 고각 한계의 범위 [한계 − s, 한계 + s]를 잡고, 현재 고각이 그 범위에서
        pitch_limit_margin_deg 넘게 떨어져 있을 때만 본다 (지형이 없으면 보지 않음 → F2가 맡는다).
        """
        c, prev = self.cmd, self.action
        if c is None or prev is None or c["t_recv"] < self.action_recv:
            return None
        fr = self.cfg["input"]["freeze"]
        dt = t_recv - self.action_recv
        if c["yaw_w"] > 0 and self.turret is not None:
            expect = self.turret.yaw_rate_deg_s_per_weight * c["yaw_w"] * dt
            moved = abs((act["turret_az"] - prev["turret_az"] + 180.0) % 360.0 - 180.0)
            if expect >= 4 * fr["turret_tol_deg"] and moved < fr["turret_tol_deg"]:
                return f"F5 선회 명령(예상 {expect:.1f}°)에도 포탑 방위 {moved:.2f}° 변화"
        if c["pitch_w"] > 0 and self.turret is not None:
            expect = self.turret.pitch_rate_deg_s * c["pitch_w"] * dt
            moved = abs(act["gun_pitch"] - prev["gun_pitch"])
            slope = self._max_slope_deg(act["position"][0], act["position"][2])
            if slope is not None and expect >= 4 * fr["turret_tol_deg"] and moved < fr["turret_tol_deg"]:
                gp, m = act["gun_pitch"], fr["pitch_limit_margin_deg"]
                far_up = c["pitch_dir"] == "R" and gp < self.turret.pitch_max_deg - slope - m
                far_dn = c["pitch_dir"] == "F" and gp > self.turret.pitch_min_deg + slope + m
                if far_up or far_dn:
                    return (f"F5 고저 명령 {c['pitch_dir']}(예상 {expect:.1f}°)에도 포신 {moved:.2f}° 변화, "
                            f"한계까지 여유 있음 (고각 {gp:.1f}°, 주변 경사 {slope:.1f}°)")
        if c["move"] and c["move_w"] >= fr["move_min_weight"] and c["t_recv"] - c["move_since"] >= fr["move_settle_s"]:
            p0, p1 = prev["position"], act["position"]
            moved = max(abs(p1[0] - p0[0]), abs(p1[2] - p0[2]))
            if moved < fr["pos_tol_m"]:
                return f"F5 이동 명령 {c['move']}({c['move_w']})에도 위치 변화 {moved:.3f} m"
        return None

    def _max_slope_deg(self, x: float, z: float) -> Optional[float]:
        """지형 격자에서 (x, z) 주변 반경 slope_window_m 안의 최대 경사(°). 차체 기울기의 상한으로 쓴다."""
        g = self.terrain
        if g is None:
            return None
        ij = g.index_of(x, z)
        if ij is None:
            return None
        h = np.asarray(g.heights, float)
        r = max(1, int(round(self.cfg["input"]["freeze"]["slope_window_m"] / g.cell_m)))
        i, j = ij
        sub = h[max(0, i - r - 1):i + r + 2, max(0, j - r - 1):j + r + 2]
        if sub.shape[0] < 2 or sub.shape[1] < 2:
            return None
        gz, gx = np.gradient(sub, g.cell_m)
        return float(np.degrees(np.arctan(np.nanmax(np.hypot(gx, gz)))))

    def _coast_mismatch(self, act: dict, t_recv: float) -> Optional[str]:
        """F7: 직전 두 /get_action으로 구한 평균 속도 v̄에서, 최대 제동 a로 줄었다고 해도 남는 속도
        v_end = v̄ − a·Δt₀/2 로 2×pos_tol_m 넘게 가야 하는데 위치가 그대로면 멈춤 (빠르게 달리던 중의 멈춤).
        평균 속도를 그대로 쓰면 앞 구간에서 이미 서던 경우를 잘못 잡는다 (실측 오탐 6건 → 이 식으로 0건)."""
        if self.action_prev is None or self.action is None:
            return None
        (a0, r0), a1, r1 = self.action_prev, self.action, self.action_recv
        if r1 <= r0:
            return None
        p0, p1, p2 = a0["position"], a1["position"], act["position"]
        v = ((p1[0] - p0[0]) ** 2 + (p1[2] - p0[2]) ** 2) ** 0.5 / (r1 - r0)
        fr = self.cfg["input"]["freeze"]
        a = fr["brake_decel_max_m_s2"]
        v_end = v - a * (r1 - r0) / 2.0
        stop_d = v_end * v_end / (2.0 * a) if v_end > 0 else 0.0
        moved = max(abs(p2[0] - p1[0]), abs(p2[2] - p1[2]))
        if stop_d > 2 * fr["pos_tol_m"] and moved < fr["pos_tol_m"]:
            return f"F7 직전 평균 속도 {v:.1f} m/s(제동 뒤 최소 {v_end:.1f})면 {stop_d:.2f} m 넘게 가야 하는데 위치 변화 {moved:.3f} m"
        return None

    def _on_tracks(self, msg, rec):
        t_gen, tracks, issues = perception_adapter.parse_tracks(msg.body, self.cfg["bounds"],
                                                                 self.cfg["perception"]["min_confidence"])
        rec["issues"] = issues
        if t_gen is None:
            rec.update(action="REJECT", quality=Q.INVALID.value)
            return
        # A-14: 에피소드 번호가 없으므로 sim_time으로 이전 에피소드 메시지를 가린다
        if self.own is not None and t_gen > self.own["t"] + self.cfg["session"]["max_sim_ahead_s"]:
            rec.update(action="DROP", quality=Q.CROSS_EPISODE.value)
            return
        kept = []
        for tr in tracks:
            last = self.track_last_gen.get(tr.track_id)
            if last is not None and t_gen < last:
                kept.append((tr.track_id, Q.OUT_OF_ORDER.value))
                continue
            if last is not None and t_gen == last:
                kept.append((tr.track_id, Q.DUPLICATE.value))
                continue
            self.track_last_gen[tr.track_id] = t_gen
            tr = self._track_frozen(tr)
            self.tracks[tr.track_id] = tr
            kept.append((tr.track_id, tr.quality.value))
        rec.update(action="ACCEPT", tracks=kept)

    def _track_frozen(self, tr):
        """F4: OBSERVED인데 t_last_obs가 그대로 반복되면 관측이 갱신되지 않는 것이다."""
        if tr.state != "OBSERVED" or tr.quality not in (Q.OK,):
            self.track_obs.pop(tr.track_id, None)
            return tr
        prev = self.track_obs.get(tr.track_id)
        n = prev[1] + 1 if prev and prev[0] == tr.t_last_obs else 1
        self.track_obs[tr.track_id] = (tr.t_last_obs, n)
        if n >= self.cfg["input"]["freeze"]["track_obs_repeat_n"]:
            return replace(tr, quality=Q.FROZEN, issues=tuple(tr.issues) + (f"F4 OBSERVED인데 t_last_obs {n}번 그대로",))
        return tr

    def _on_obstacles(self, msg, rec):
        boxes, issues = sim_adapter.parse_obstacles(msg.body)
        if boxes is None:
            rec.update(action="REJECT", quality=Q.INVALID.value, issues=issues)
            return
        self.boxes = boxes
        ol = self.obstacle_log
        ol.update(state="EMPTY" if not boxes else "PRESENT", count=len(boxes), t_recv=msg.t_recv,
                  episode=self.session.episode, messages=ol["messages"] + 1)
        if not boxes:
            ol["empty_messages"] += 1
        else:
            ol["last_nonempty_t_recv"] = msg.t_recv
        rec.update(action="ACCEPT", obstacle_count=len(boxes))
        if self._hm is not None and (self.terrain is None or self.terrain.source == "local"):
            tl = self.cfg["terrain_local"]
            self.terrain = terrain_adapter.grid_from_local(self._hm, tl["heightmap_size_m"], tl["height_scale_m"],
                                                           tl["cell_m"], boxes, thin_fill=tl.get("thin_box_fill"))
            self.terrain_q = Q.OK

    def _on_terrain(self, msg, rec):
        grid, issues = terrain_adapter.parse_grid(msg.body)
        rec["issues"] = issues
        if grid is None:
            rec.update(action="REJECT", quality=Q.INVALID.value)
            return
        self.terrain, self.terrain_q = grid, Q.OK
        rec["action"] = "ACCEPT"

    def _on_turret(self, msg, rec):
        spec, issues = turret_adapter.parse_spec(msg.body)
        rec["issues"] = issues
        if spec is None:
            rec.update(action="REJECT", quality=Q.INVALID.value)
            return
        self.turret, self.turret_q = spec, Q.OK
        rec["action"] = "ACCEPT"

    def _on_bullet(self, msg, rec):
        ev, issues = sim_adapter.parse_bullet(msg.body, msg.t_recv)
        if ev is None:
            rec.update(action="REJECT", quality=Q.INVALID.value, issues=issues)
            return
        self.shots.append(ev)
        rec["action"] = "ACCEPT"

    # ── 판단 1회분 입력 ──
    def _stream_q(self, recv, stale_s, now_recv) -> Q:
        if recv is None:
            return Q.INIT_PENDING if self.session.episode else Q.NOT_RECEIVED
        if now_recv is not None and now_recv - recv > stale_s:
            return Q.STALE
        return Q.OK

    def _own_fields(self, now_recv) -> tuple[dict, dict, dict]:
        """반환: ({필드: Q}, {필드: 사유}, {필드: 값}). 값은 Q_OK인 필드만 들어간다."""
        f = self.cfg["freshness"]
        inp = self.cfg["input"]
        qs, why, val = {}, {}, {}
        info_q = self._stream_q(self.own_recv, f["own_stale_after_s"], now_recv)
        act_q = self._stream_q(self.action_recv, inp["action_stale_after_s"], now_recv)
        if self.action_problem is not None and (self.action_recv is None or self.action_problem[1] > self.action_recv):
            act_q = self.action_problem[0]
        for fld in availability.OWN_FIELDS:
            src, note = availability.source(self.mode, fld)
            if src is None:
                qs[fld], why[fld] = Q.NOT_AVAILABLE, note
                continue
            if src == "info":
                q = info_q
                if self.info_problem and fld in self.info_problem:
                    q = self.info_problem[fld]
                    why[fld] = f"마지막 /info에서 {q.value}"
                elif q == Q.OK and fld in self.info_frozen:
                    q = Q.FROZEN
                    why[fld] = self.info_frozen[fld]
                if q == Q.OK:
                    val[fld] = self.own[fld]
            elif src == "action":
                q = act_q
                if q == Q.OK and self.action_frozen_reason is not None:
                    q = Q.FROZEN
                    why[fld] = self.action_frozen_reason
                if q == Q.OK:
                    val[fld] = self.action[fld]
            else:                                   # derived: versus 속도 = /get_action 위치 변화
                q = act_q
                if q == Q.OK and self.action_frozen_reason is not None:
                    q = Q.FROZEN
                    why[fld] = self.action_frozen_reason
                if q == Q.OK:
                    if self.action_prev is None:
                        q = Q.INIT_PENDING
                        why[fld] = "/get_action 두 번째 값 대기"
                    else:
                        (a0, r0), a1 = self.action_prev, self.action
                        dt = self.action_recv - r0
                        if dt < inp["speed_min_dt_s"]:
                            q = Q.INIT_PENDING
                            why[fld] = f"간격 {dt:.2f} s < speed_min_dt_s"
                        else:
                            p0, p1 = a0["position"], a1["position"]
                            val[fld] = ((p1[0] - p0[0]) ** 2 + (p1[2] - p0[2]) ** 2) ** 0.5 / dt
            if q not in (Q.OK,) and fld not in why:
                why[fld] = q.value
            qs[fld] = q
        return qs, why, val

    def frame(self, now_recv: Optional[float] = None) -> InputFrame:
        f = self.cfg["freshness"]
        qual = InputQuality(terrain=self.terrain_q, turret=self.turret_q, mode=self.mode)
        notes = []
        t = self.own["t"] if self.own else None
        if self.own is None:
            qual.own = Q.INIT_PENDING if self.session.episode else Q.NOT_RECEIVED
        elif now_recv is not None and now_recv - self.own_recv > f["own_stale_after_s"]:
            qual.own = Q.STALE
            notes.append(f"아군 상태가 수신 시각 기준 {now_recv - self.own_recv:.2f} s 지남")
        else:
            qual.own = Q.OK
        fq, why, val = self._own_fields(now_recv)
        qual.own_fields, qual.own_reasons = fq, why
        if self.mode == "versus" and self.action_recv is not None:
            qual.own_unchanged_s = round(getattr(self, "action_unchanged_s", 0.0), 3)
        qual.own_pose = worst(fq[k] for k in availability.POSE_FIELDS)
        own = None
        if self.own is not None:
            pos = val.get("position")
            bpr = val.get("body_pitch_roll")
            t_own, est = t, False
            if self.mode == "versus" and self.action_recv is not None and "position" in val:
                lag = self.action_recv - self.own_recv
                if lag > 0:
                    t_own, est = t + lag, True
            own = OwnState(t=t_own, x=pos[0] if pos else None, y=pos[1] if pos else None, z=pos[2] if pos else None,
                           speed=val.get("speed"), body_az_deg=val.get("body_az"),
                           body_pitch_deg=bpr[0] if bpr else None, body_roll_deg=bpr[1] if bpr else None,
                           turret_az_deg=val.get("turret_az"), gun_pitch_deg=val.get("gun_pitch"),
                           health=val.get("health"),
                           source="action" if self.mode == "versus" else "info", t_estimated=est)
        for k, q in fq.items():
            if q in (Q.FROZEN, Q.MISSING, Q.INVALID):
                notes.append(f"아군 {k}: {q.value} ({why.get(k, '')})")
        tracks = []
        for tid, tr in self.tracks.items():
            q = tr.quality
            if t is not None and q in (Q.OK, Q.PREDICTED) and t - tr.t_gen > f["track_stale_after_s"]:
                q = Q.STALE
            qual.tracks[tid] = q
            tracks.append(replace(tr, quality=q))
        qual.terrain_basis = self._terrain_basis()
        qual.config_fallbacks = [dict(x) for x in self.config_fallbacks]
        st = dict(self.stream)
        if now_recv is not None:
            for k in ("init", "last_info", "last_action"):
                v = st.get(f"{k}_recv")
                st[f"{k}_age_s"] = None if v is None else round(now_recv - v, 3)
        st["mode"] = self.mode
        qual.stream = st
        if self.mode == "versus" and st["init_recv"] is not None and st["info_msgs"] > 0 and st["action_msgs"] == 0:
            # 사실만 적는다. 판단 보류는 기존 품질 규칙(INIT_PENDING)이 그대로 맡는다
            notes.append(f"versus: /init 뒤 /info {st['info_msgs']}건 수신, /get_action 0건 (아군 위치 출처 없음)")
        if qual.terrain_basis.get("obstacle_state") == "EMPTY":
            notes.append("장애물 목록이 비어 있음 (빈 목록 수신). 맵에 장애물이 없는 상태인지, 전체 목록 직전의 빈 메시지인지는 이 값만으로 구분 못 함")
        return InputFrame(self.session.episode, t, own, tracks, self.terrain, self.turret,
                          list(self.shots), qual, notes)

    def _terrain_basis(self) -> dict:
        ol = self.obstacle_log
        src = None if self.terrain is None else getattr(self.terrain, "source", None)
        return {"terrain_source": src, "heightmap_loaded": self._hm is not None,
                "obstacle_state": ol["state"], "obstacle_count": ol["count"], "obstacle_t_recv": ol["t_recv"],
                "obstacle_received_in_episode": ol["episode"], "current_episode": self.session.episode,
                "obstacle_messages": ol["messages"], "obstacle_empty_messages": ol["empty_messages"],
                # 에피소드 번호는 /init 뒤 첫 /info에서 올라가므로, /init과 첫 /info 사이에 온 장애물은 이전 번호로 적힌다.
                # 세션이 섞였는지는 마지막 /init보다 뒤에 받았는지로 따로 본다 (None = /init 없음 또는 장애물 미수신)
                "obstacle_since_last_init": (None if ol["t_recv"] is None or self._init_recv is None
                                             else ol["t_recv"] >= self._init_recv)}
