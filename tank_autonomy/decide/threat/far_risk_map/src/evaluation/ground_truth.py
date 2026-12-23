"""정답 프레임 (GT). 적 실제 값을 읽는 유일한 모듈.

  simulation: /info의 player*·enemy* (gt_from_info)
  versus    : /info 값 대부분이 멈추므로 쓰지 않는다 (팀 B안 검증 문서 3-4). 대신
              아군 = 아군 서버 /get_action position·turret, 적 = 적 서버 /get_action position·turret,
              피격 = 적 서버 /update_bullet hit == "blue" (gt_versus)
              체력·적 차체 방향은 받을 수 없으므로 None.
엔진(risk_engine)은 이 모듈을 import하지 않는다 (tests/test_gt_separation.py).
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Optional

GT_FIELDS = ("distance", "enemyPos", "enemySpeed", "enemyHealth", "enemyTurretX", "enemyTurretY",
             "enemyBodyX", "enemyBodyY", "enemyBodyZ")


@dataclass(frozen=True)
class GTFrame:
    t: float
    t_recv: float
    px: float
    py: float
    pz: float
    p_health: Optional[float]           # versus: None (100 고정이라 쓰지 않음)
    ex: float
    ey: float
    ez: float
    e_speed: Optional[float]            # versus: 적 /get_action 위치 변화로 계산
    e_health: Optional[float]           # versus: None
    e_turret_az: float
    e_gun_pitch: float
    e_body_az: Optional[float]          # versus: None (제공 안 됨)
    distance_3d: float
    anomaly: Optional[str] = None       # V-17: enemyPos.y < 0 등
    hit_by_enemy: Optional[bool] = None  # versus: 직전 프레임 뒤 적 탄 hit == "blue" 보고가 있었는지. None = 이 신호 없음
    gt_source: str = "info"             # "info" | "versus"

    @property
    def d_h(self) -> float:
        return math.hypot(self.ex - self.px, self.ez - self.pz)

    def as_dict(self) -> dict:
        d = asdict(self)
        d["d_h"] = round(self.d_h, 4)
        return d


def _f(v):
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) else None


def gt_from_info(body: dict, t_recv: float) -> Optional[GTFrame]:
    if not isinstance(body, dict):
        return None
    try:
        p, e = body["playerPos"], body["enemyPos"]
        vals = [_f(body["time"]), _f(p["x"]), _f(p["y"]), _f(p["z"]), _f(body["playerHealth"]),
                _f(e["x"]), _f(e["y"]), _f(e["z"]), _f(body["enemySpeed"]), _f(body["enemyHealth"]),
                _f(body["enemyTurretX"]), _f(body["enemyTurretY"]), _f(body["enemyBodyX"]), _f(body["distance"])]
    except (KeyError, TypeError):
        return None
    if any(v is None for v in vals):
        return None
    t, px, py, pz, ph, ex, ey, ez, es, eh, eta, etp, eba, dist = vals
    anomaly = "enemyPos.y < 0 (V-17)" if ey < 0 else None
    return GTFrame(t, t_recv, px, py, pz, ph, ex, ey, ez, es, eh, eta % 360.0, etp, eba % 360.0, dist, anomaly)


def _action(body):
    try:
        p, t = body["position"], body["turret"]
        v = (_f(p["x"]), _f(p["y"]), _f(p["z"]), _f(t["x"]), _f(t["y"]))
    except (KeyError, TypeError):
        return None
    return None if any(x is None for x in v) else v


def gt_versus(player_recs: list, enemy_recs: list, pair_max_s: float = 1.0) -> tuple[list, dict]:
    """versus 모드 정답. 아군 /info의 time(정상)을 시각축으로, 가장 가까운 아군·적 /get_action을 짝짓는다.

    반환: (GTFrame 목록(도착 순서), 보조 정보). 짝이 pair_max_s 안에 없으면 그 프레임은 만들지 않는다
    (공백은 채점에서 max_gt_gap_s로 걸러짐). 적 서버 기록이 하나도 없으면 피격 신호가 없으므로 hit_by_enemy = None.
    """
    pa = [(r.t_recv, _action(r.body)) for r in player_recs if r.kind == "get_action"]
    ea = [(r.t_recv, _action(r.body)) for r in enemy_recs if r.kind == "get_action"]
    pa = [x for x in pa if x[1]]
    ea = [x for x in ea if x[1]]
    hits = sorted(r.t_recv for r in enemy_recs if r.kind == "bullet" and isinstance(r.body, dict)
                  and r.body.get("hit") == "blue")
    fires = sorted(r.t_recv for r in enemy_recs if r.kind == "get_action" and isinstance(r.response, dict)
                   and r.response.get("fire") is True)
    reports = sum(1 for r in enemy_recs if r.kind == "bullet")
    signal = bool(ea)

    def nearest(seq, t):
        best = min(seq, key=lambda x: abs(x[0] - t), default=None)
        return best if best and abs(best[0] - t) <= pair_max_s else None

    out, prev_recv, prev_e = [], None, None
    for r in player_recs:
        if r.kind != "info" or not isinstance(r.body, dict) or _f(r.body.get("time")) is None:
            continue
        p, e = nearest(pa, r.t_recv), nearest(ea, r.t_recv)
        if p is None or e is None:
            continue
        px, py, pz, _, _ = p[1]
        ex, ey, ez, eta, etp = e[1]
        es = None
        if prev_e is not None and e[0] > prev_e[0]:
            es = math.hypot(ex - prev_e[1][0], ez - prev_e[1][2]) / (e[0] - prev_e[0])
        hit = None
        if signal:
            lo = prev_recv if prev_recv is not None else -math.inf
            hit = any(lo < h <= r.t_recv for h in hits)
        out.append(GTFrame(float(r.body["time"]), r.t_recv, px, py, pz, None, ex, ey, ez, es, None, eta % 360.0, etp,
                           None, math.dist((px, py, pz), (ex, ey, ez)),
                           "enemyPos.y < 0 (V-17)" if ey < 0 else None, hit, "versus"))
        prev_recv, prev_e = r.t_recv, e
    info = {"hit_signal": "enemy /update_bullet hit == blue" if signal else None,
            "enemy_bullet_reports": reports, "enemy_hits_blue": len(hits), "enemy_fire_commands": len(fires),
            "player_actions": len(pa), "enemy_actions": len(ea)}
    return out, info
