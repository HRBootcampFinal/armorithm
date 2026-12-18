"""
정지 가정 예측: "적은 마지막 목격 위치에 그대로 있다"

출력 형식은 EnemyKF 와 같음: predict([1, 5, 10]) → [{"dt", "t", "x", "z", "radius95"}, ...]
이 모델은 스스로 오차 범위를 모르므로 radius95 는 보정표(dt → 반경)를 넣어 줘야 함.
보정표는 eval_static.py 가 수집 데이터 앞부분(보정용)에서 "정지 가정 오차의 95% 분위"로 만듦.
"""


class StaticPredictor:
    def __init__(self, radius_table=None):
        self.radius_table = radius_table or {}  # {dt: radius95}
        self.last = None

    def reset(self):
        self.last = None

    def update(self, t, x, z, heading=None, speed=None):
        self.last = (t, x, z)

    def predict(self, horizons):
        if self.last is None:
            return []
        t, x, z = self.last
        return [
            {
                "dt": float(dt),
                "t": t + float(dt),
                "x": float(x),
                "z": float(z),
                "radius95": float(self.radius_table.get(float(dt), 0.0)),
            }
            for dt in horizons
        ]
