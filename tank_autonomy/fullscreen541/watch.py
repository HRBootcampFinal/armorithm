"""Read-only manual event overlay. No requests to the controller."""
import math
import zone


class Watch:
    def __init__(self, rows, near_rows=None, include_red=False, min_d=80.0, max_d=150.0):
        self.pool = zone.model(rows or [])
        self.near_pool = zone.model(near_rows or []) if near_rows is not None else []
        self.include_red = include_red
        self.min_d = min_d
        self.max_d = max_d
        self.reset()

    def reset(self):
        self.frame = None
        self.locked = None
        self.until = 0

    def update(self, t, a, b):
        self.frame = (t, a, b)

    def current(self, t):
        if not self.frame or not 0 <= t - self.frame[0] <= 0.85:
            return dict(reason='최신 좌표와 포탑 각도 대기')
        _, a, b = self.frame
        d = math.dist(a[:3], b[:3])
        if d < self.min_d:
            if self.near_pool:
                red = (
                    zone.predict(self.near_pool, b, a)
                    if self.include_red and len(b) >= 5
                    else dict(reason='수동 측정은 Blue 기준')
                )
                return dict(band='near', dist=d, a=a, b=b,
                            blue=zone.predict(self.near_pool, a, b),
                            red=red, stage='현재 조건')
            return dict(reason='80m 미만 · 기존 studio541 구간', band='near')
        if d >= self.max_d:
            return dict(reason='150m 이상 · 표시 구간 밖', band='mid')
        red = (
            zone.predict(self.pool, b, a)
            if self.include_red and len(b) >= 5
            else dict(reason='수동 측정은 Blue 기준')
        )
        return dict(band='mid', dist=d, a=a, b=b,
                    blue=zone.predict(self.pool, a, b),
                    red=red, stage='현재 조건')

    def mark(self, t):
        self.locked = self.current(t)
        self.locked.update(stage='표시 시점 고정', marked=t)
        self.until = t + 6
        return self.locked

    def result(self, t, c):
        if self.locked is None or not 0 <= t - self.locked['marked'] <= 6 or 'c' in self.locked:
            return
        if not all(isinstance(x, (float, int)) and math.isfinite(x) for x in c):
            return
        self.locked.update(c=c, stage='결과 수신 · 연결 확인 필요')
        self.until = t + 8
        return self.locked

    def view(self, t):
        return self.locked if self.locked and t < self.until else self.current(t)
