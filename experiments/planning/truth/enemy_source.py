# ============================================================
# 셀25: experiments/planning/truth/enemy_source.py  (적 정보 공급원: 정답지 / 정답+오차 / 모델)
#  - 왜 필요한가
#      1) 교체를 한 줄로: A*는 '적 정보(EnemyEstimate)'만 받고 출처는 모름
#         -> 지금은 정답지로 만들고, 팀원 모델이 오면 MODE만 'model'로 바꿈
#      2) 정답 사용 사고 방지: 'model' 모드에서는 /info의 적 정답을 아예 읽지 않음
#      3) 모델이 틀릴 때 미리 시험: 'noisy' 모드 = 정답 + 거리에 따라 커지는 오차,
#         장애물에 가려지면 '못 봄'(can_see 함수는 M3-1 시야 계산에서 넣어 줌)
#      4) 발표 때 구분: 결과마다 source(ground_truth / noisy / model)가 붙음
#  - 실제 완성본: 카메라 이미지 -> 팀원 모델(탐지·거리·포신 방향) -> set_model_output()으로 넣어 줌
#  - 단독 실행(자체 점검): python -m experiments.planning.truth.enemy_source
# ============================================================
import math
import random
import time
from dataclasses import dataclass

from experiments.planning.truth.info_state import InfoState

MODES = ("ground_truth", "noisy", "model")

# 'noisy' 모드 오차 설정 (거리 d에 따라 커짐) - 팀원 모델 성능을 알게 되면 맞춰서 조정
POS_NOISE_BASE = 1.0  # 위치 오차 기본 (표준편차, unit)
POS_NOISE_PER_100 = 4.0  # 거리 100마다 위치 오차 추가
YAW_NOISE_BASE = 3.0  # 포신 방향 오차 기본 (표준편차, °)
YAW_NOISE_PER_100 = 8.0  # 거리 100마다 포신 방향 오차 추가
CONF_FULL_RANGE = 80.0  # 이 거리까지는 신뢰도 1.0
CONF_ZERO_RANGE = 300.0  # 이 거리에서 신뢰도 0.2까지 떨어짐


@dataclass
class EnemyEstimate:
    """A*가 받는 적 정보 (출처와 상관없이 같은 모양)"""

    visible: bool = False  # 지금 적을 보고 있나 (못 보면 pos 등은 None)
    pos: tuple = None  # (x, z)
    turret_yaw: float = None  # 적 포신 방향 (지도 기준, 0° = +z, 시계방향)
    body_yaw: float = None  # 적 차체 방향
    speed: float = None
    distance: float = None  # 우리 전차와의 거리
    confidence: float = 0.0  # 0~1 (모델이 얼마나 확신하나)
    source: str = ""  # ground_truth / noisy / model
    t: float = 0.0  # 만든 시각 (time.time())

    def short(self):
        if not self.visible:
            return f"[{self.source}] 적 안 보임"
        ty = "-" if self.turret_yaw is None else f"{self.turret_yaw:.1f}°"
        return (
            f"[{self.source}] 적 ({self.pos[0]:.1f}, {self.pos[1]:.1f}) / 포신 {ty} / "
            f"거리 {self.distance:.1f} / 신뢰도 {self.confidence:.2f}"
        )


def _conf_by_distance(d):
    """거리에 따른 신뢰도 (가까우면 1.0, 멀수록 낮아짐, 최소 0.2)"""
    if d <= CONF_FULL_RANGE:
        return 1.0
    if d >= CONF_ZERO_RANGE:
        return 0.2
    return 1.0 - 0.8 * (d - CONF_FULL_RANGE) / (CONF_ZERO_RANGE - CONF_FULL_RANGE)


class EnemySource:
    """
    적 정보 공급원
      mode='ground_truth' : /info 정답 그대로
      mode='noisy'        : 정답 + 오차 (+ can_see가 False면 못 봄)
      mode='model'        : set_model_output()으로 받은 값만 (/info 적 정답은 절대 안 읽음)
    """

    def __init__(self, info: InfoState, mode="ground_truth", can_see=None, seed=None):
        if mode not in MODES:
            raise ValueError(f"mode는 {MODES} 중 하나여야 해요: {mode}")
        self.info = info
        self.mode = mode
        self.can_see = (
            can_see  # (우리 위치, 적 위치) -> 보이나? (M3-1에서 넣어 줌, 없으면 항상 보임)
        )
        self.rng = random.Random(seed)
        self._model_out = None  # 'model' 모드에서 팀원 모델이 넣어 준 값

    # ---------- 'model' 모드: 팀원 모델 결과 넣기 ----------
    def set_model_output(self, out: dict):
        """
        팀원 모델 결과를 넣는 자리 (형식은 팀원과 합의해서 고정)
          예: {"visible": True, "x": 150.2, "z": 149.1, "turret_yaw": 186.0, "confidence": 0.83}
        """
        self._model_out = dict(out) if out else None
        if self._model_out is not None:
            self._model_out["_t"] = time.time()

    # ---------- 꺼내기 ----------
    def get(self) -> EnemyEstimate:
        own = self.info.own.pos
        if self.mode == "model":
            return self._from_model(own)
        truth = self.info._enemy  # 정답지 (ground_truth / noisy 모드에서만 읽음)
        if truth.pos is None:
            return EnemyEstimate(False, source=self.mode, t=time.time())
        d = math.dist(own, truth.pos)
        if self.mode == "ground_truth":
            return EnemyEstimate(
                True,
                truth.pos,
                self._norm(truth.turret_yaw),
                self._norm(truth.body_yaw),
                truth.speed,
                d,
                1.0,
                "ground_truth",
                time.time(),
            )
        return self._noisy(own, truth, d)

    # ---------- 모드별 ----------
    def _noisy(self, own, truth, d):
        """정답 + 거리에 따라 커지는 오차, 가려지면 못 봄"""
        if self.can_see is not None and not self.can_see(own, truth.pos):
            return EnemyEstimate(False, source="noisy", t=time.time())
        k = d / 100.0
        ps = POS_NOISE_BASE + POS_NOISE_PER_100 * k
        ys = YAW_NOISE_BASE + YAW_NOISE_PER_100 * k
        pos = (truth.pos[0] + self.rng.gauss(0, ps), truth.pos[1] + self.rng.gauss(0, ps))
        ty = (
            None
            if truth.turret_yaw is None
            else self._norm(truth.turret_yaw + self.rng.gauss(0, ys))
        )
        return EnemyEstimate(
            True,
            pos,
            ty,
            self._norm(truth.body_yaw),
            truth.speed,
            math.dist(own, pos),
            _conf_by_distance(d),
            "noisy",
            time.time(),
        )

    def _from_model(self, own):
        """팀원 모델 결과만 사용 (정답은 읽지 않음)"""
        m = self._model_out
        if not m or not m.get("visible", True) or "x" not in m:
            return EnemyEstimate(False, source="model", t=time.time())
        pos = (float(m["x"]), float(m["z"]))
        return EnemyEstimate(
            True,
            pos,
            self._norm(m.get("turret_yaw")),
            self._norm(m.get("body_yaw")),
            m.get("speed"),
            math.dist(own, pos),
            float(m.get("confidence", 0.5)),
            "model",
            m["_t"],
        )

    @staticmethod
    def _norm(a):
        return None if a is None else float(a) % 360


# ---------------- 단독 실행: 자체 점검 ----------------
if __name__ == "__main__":
    sample = {  # 확인 서버에서 받은 값 (우리 (64.8, 81.7), 적 (150, 149.9), 적 포신 185°)
        "playerPos": {"x": 64.8, "y": 10.0, "z": 81.7},
        "playerBodyX": 12.38,
        "playerSpeed": 9.758,
        "enemyPos": {"x": 149.99, "y": 10.0, "z": 149.85},
        "enemyTurretX": 185.02,
        "enemyBodyX": 185.0,
        "enemySpeed": 0.0,
        "distance": 109.146,
    }
    info = InfoState()
    info.update(sample)

    print("1) ground_truth  :", EnemySource(info, "ground_truth").get().short())

    noisy = EnemySource(info, "noisy", seed=1)
    print("2) noisy (3번)   :")
    for _ in range(3):
        print("     ", noisy.get().short())
    blocked = EnemySource(info, "noisy", can_see=lambda a, b: False, seed=1)
    print("3) noisy + 가려짐:", blocked.get().short())

    model = EnemySource(info, "model")
    print("4) model (결과 없음):", model.get().short(), " <- 정답이 있어도 안 읽음")
    model.set_model_output(
        {"visible": True, "x": 151.0, "z": 148.0, "turret_yaw": 190.0, "confidence": 0.7}
    )
    print("5) model (결과 넣음):", model.get().short())
