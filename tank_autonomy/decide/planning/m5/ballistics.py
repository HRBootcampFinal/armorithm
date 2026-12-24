# ============================================================
# 셀46-2: tank_autonomy/decide/planning/m5/ballistics.py  (포탄 모델: 실측으로 맞추기 + 사거리·필요한 포신 각도)
#  - 왜: M5 의 L1·L2·L3 는 "적이 맞힐 수 있는가" 로 나눔 -> 거리와 높이 차이에 따른 사거리가 필요
#        적이 언덕에 오르면 사거리가 150 m 를 넘음 (팀원). M4 모델은 84 m 안 포탄으로만 맞춘 것 -> 원거리 실측으로 다시 맞춤
#  - 모델 (공기 저항 없음, M4 실제 포탄 8발에 0.4 m 안으로 맞았던 꼴)
#      포구 높이 = 서 있는 자리 y + MUZZLE_H, 수평 거리 x, 포신 각 θ (땅 기준 실제 각도 = /get_action turret.y)
#      높이 변화 dy(x) = x tanθ - K x² / cos²θ         K = g / (2 v²)
#      날아간 시간 t = x / (v cosθ) + LAG               LAG = 명령·통신 지연
#  - 맞추기 (둘 다 선형 최소제곱이라 반복 계산 없음)
#      1) dy - x tanθ = h0 - K x²/cos²θ   -> h0 (포구 높이 보정), K
#      2) t = (x / cosθ) (1/v) + LAG      -> v, LAG       -> g = 2 K v²
#  - 쓰는 곳: need_pitch(거리, 높이 차이) -> 맞히려면 필요한 포신 각 (못 닿으면 None)
#             max_range(높이 차이, 최대 포신) -> 그 높이 차이에서 닿는 가장 먼 수평 거리
#  - 기본값 = M4 맞춤 (experiments/planning/m4/fast_m4_5.py: v 60, 처짐 0.00136/m², 포구 2.2 m). 원거리 실측 뒤 fit 결과로 바꿈
#  - 단독 실행: python -m tank_autonomy.decide.planning.m5.ballistics  (가짜 실측으로 맞추기 확인 + 사거리 표)
# ============================================================
import json
import math
from dataclasses import asdict, dataclass

import numpy as np

from tank_autonomy.decide.planning.common.terrain import ROOT

FIT_PATH = ROOT / "data" / "m5_ballistics.json"  # 실측 맞춤 결과 (있으면 load() 가 씀)


@dataclass
class Shell:
    v: float = 60.0  # 포구 속도 (m/s)
    k: float = 0.00136  # g / (2 v²)  (1/m)
    muzzle_h: float = 2.2  # 서 있는 자리 기준 포구 높이 (m)
    lag: float = 0.10  # 시간 맞춤의 지연 (초)
    source: str = "M4 맞춤 (84 m 안)"

    @property
    def g(self):
        return 2 * self.k * self.v**2

    def drop(self, x, pitch_deg):
        """포구에서 수평 x m 갔을 때 높이 변화 (m, + = 위)"""
        th = math.radians(pitch_deg)
        return x * math.tan(th) - self.k * x * x / math.cos(th) ** 2

    def need_pitch(self, x, dh):
        """수평 x m, 높이 차이 dh m (과녁 - 포구) 를 맞히는 낮은 쪽 포신 각 (°). 아무 각도로도 못 닿으면 None
        dh = x u - K x² (1 + u²),  u = tanθ  ->  K x² u² - x u + (dh + K x²) = 0"""
        if x < 1e-6:
            return 90.0 if dh > 0 else -90.0
        a, b, c = self.k * x * x, -x, dh + self.k * x * x
        disc = b * b - 4 * a * c
        if disc < 0:
            return None
        return math.degrees(math.atan((x - math.sqrt(disc)) / (2 * a)))

    def max_range(self, dh, pitch_max=10.0, pitch_min=-5.0):
        """높이 차이 dh 에서 포신 [pitch_min, pitch_max] 로 닿는 가장 먼 수평 거리 (m)
        포신이 45° 아래면 높이 쓸수록 멀리 감 -> pitch_max 로 쏜 탄이 dh 높이를 내려가며 지나는 자리"""
        th = math.radians(min(max(pitch_max, pitch_min), 45.0))
        a, b, c = self.k / math.cos(th) ** 2, -math.tan(th), dh
        disc = b * b - 4 * a * c
        if disc < 0:
            return 0.0
        return (-b + math.sqrt(disc)) / (2 * a)

    def flight_time(self, x, pitch_deg):
        return x / (self.v * math.cos(math.radians(pitch_deg)))


G_UNITY = 9.81  # 셀46-4: 시뮬레이터(Unity) 기본 중력


def fit(shots, g=G_UNITY, late=0.3):
    """shots: dict(x=수평 거리, dy=떨어진 높이 - 쏜 자리 땅 높이, pitch=°, t=걸린 시간 초 또는 None) 목록 -> (Shell, 발마다 오차)
    셀46-4 (실제 M5-1 실측 1222_104902): 포탄 결과가 몇 초씩 늦게 오거나 안 오는 발이 많음 (23발 중 9발 안 옴, 6발은 2 ~ 5초 늦음)
      -> 시간으로 속도를 맞추면 v 24.6, 지연 -0.6 같은 엉뚱한 값. 떨어진 자리(높이)는 모든 발이 0.15 m 안으로 맞음
      -> g 를 주면 (기본 Unity 9.81) 속도는 자리에서만 구함: v = sqrt(g / 2K). 시간은 확인에만 쓰고, 예상보다 late 초 넘게 늦은 결과는 '늦게 온 결과'로 표시
      g=None 이면 예전처럼 시간으로 v 를 맞춤"""
    S = [s for s in shots if s.get("x", 0) > 3.0]
    if len(S) < 2:
        raise ValueError("포탄이 2발보다 적어서 맞출 수 없음")
    x = np.array([s["x"] for s in S])
    th = np.radians([s["pitch"] for s in S])
    dy = np.array([s["dy"] for s in S])
    A = np.c_[np.ones_like(x), -x * x / np.cos(th) ** 2]
    (h0, k), *_ = np.linalg.lstsq(A, dy - x * np.tan(th), rcond=None)
    T = [(xi / math.cos(ti), s["t"]) for xi, ti, s in zip(x, th, S) if s.get("t")]
    if g is not None:
        v = math.sqrt(g / (2 * k))
        gaps = sorted(t - q / v for q, t in T)
        lag = float(np.median([e for e in gaps if e - gaps[0] < late])) if gaps else 0.0
    elif len(T) >= 2:
        B = np.array([[q, 1.0] for q, _ in T])
        (inv_v, lag), *_ = np.linalg.lstsq(B, np.array([t for _, t in T]), rcond=None)
        v = 1.0 / inv_v if inv_v > 0 else math.nan
    else:
        v, lag = math.nan, math.nan
    sh = Shell(
        float(v),
        float(k),
        float(h0),
        float(lag),
        f"원거리 실측 {len(S)}발 (자리로 맞춤, g {g})" if g else f"원거리 실측 {len(S)}발",
    )
    res = []
    for i, (s, xi, ti) in enumerate(zip(S, x, th)):
        pred_dy = h0 + xi * math.tan(ti) - k * xi * xi / math.cos(ti) ** 2
        pred_t = xi / (v * math.cos(ti)) + lag if s.get("t") and v == v else None  # noqa: PLR0124
        t_err = None if pred_t is None else round(float(s["t"] - pred_t), 3)
        res.append(
            {
                "pitch": s["pitch"],
                "x": round(float(xi), 1),
                "dy_err": round(float(dy[i] - pred_dy), 2),
                "t_err": t_err,
                "late": bool(t_err is not None and t_err > late),
            }
        )
    return sh, res


def load():
    """실측 맞춤이 있으면 그것, 없으면 M4 기본값"""
    if FIT_PATH.exists():
        return Shell(**json.loads(FIT_PATH.read_text(encoding="utf-8"))["shell"])
    return Shell()


def save(sh, res, extra=None):
    FIT_PATH.write_text(
        json.dumps(
            dict(shell=asdict(sh), residuals=res, **(extra or {})), ensure_ascii=False, indent=1
        ),
        encoding="utf-8",
    )


def range_table(sh, pitch_max=10.0):
    """높이 차이별 최대 사거리 (적이 언덕 위 = 과녁이 낮음 = dh 음수)"""
    return [
        (dh, round(sh.max_range(dh - sh.muzzle_h + 1.2, pitch_max), 1))
        for dh in (10, 5, 0, -5, -10, -15, -20)
    ]


if __name__ == "__main__":
    true = Shell(58.0, 0.0015, 2.4, 0.12, "가짜")
    rng = np.random.default_rng(0)
    fake = []
    for p in (-2, 0, 2, 4, 6, 8, 10):
        for x in np.linspace(20, 300, 600):
            if true.muzzle_h + true.drop(x, p) <= 0:  # 평지에 떨어지는 자리
                break
        fake.append(
            {
                "x": float(x),
                "dy": float(true.muzzle_h + true.drop(x, p) + rng.normal(0, 0.1)),
                "pitch": p,
                "t": float(
                    x / (true.v * math.cos(math.radians(p))) + true.lag + rng.normal(0, 0.02)
                ),
            }
        )
    sh, res = fit(fake)
    print(
        f"[맞추기 확인] 정답 v 58.0 K 0.00150 포구 2.40 지연 0.12 -> 맞춤 v {sh.v:.1f} K {sh.k:.5f} 포구 {sh.muzzle_h:.2f} 지연 {sh.lag:.2f}"
    )
    cur = load()
    print(f"[지금 모델] {cur.source}: v {cur.v:.1f} m/s, g {cur.g:.2f}, 포구 {cur.muzzle_h:.2f} m")
    print("  높이 차이(우리 - 적 발밑, m) -> 포신 +10° 최대 사거리 (m)")
    for dh, r in range_table(cur):
        print(f"    {dh:+4d} -> {r:6.1f}")
