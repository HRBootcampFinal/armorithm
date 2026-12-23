"""시야 판정 (가상 인식용). FakePerception(visibility=...)에 넣는다: g → (VISIBLE|OCCLUDED|UNKNOWN, 사유).

보임 = 포탑 카메라 수평 시야각 안 AND 지형·장애물 가시선 트임 (evaluation.visibility.TerrainVisibility).
카메라 방위 = 포탑 방위 [실측 S6]. 수평 시야각 기본 48.7° [실측 S6, 1920×1051 화면]. 360이면 시야각 제한 없음.
실제 영상 탐지 성공 여부가 아니라 기하학적으로 보이는지만 판단한다. 탐지 거리 제한 없음.
"""
from __future__ import annotations

import math

from evaluation.visibility import OCCLUDED, UNKNOWN, VISIBLE, TerrainVisibility

DEFAULT_HFOV_DEG = 48.7


class SightGate:
    def __init__(self, terrain: TerrainVisibility, hfov_deg: float = DEFAULT_HFOV_DEG):
        if not 0.0 < hfov_deg <= 360.0:
            raise ValueError("시야각은 0 초과 360 이하")
        self.terrain, self.hfov = terrain, float(hfov_deg)
        self.cam_az = None                     # 매 프레임 session이 넣는다 (아군 포탑 방위, 도)
        self.meta = dict(terrain.meta, hfov_deg=self.hfov)

    def __call__(self, g) -> tuple:
        if g.anomaly:
            return UNKNOWN, "적 위치 이상 (맵 밖 추락)"
        if self.hfov < 360.0:
            if self.cam_az is None:
                return UNKNOWN, "포탑 방위 미수신"
            brg = math.degrees(math.atan2(g.ex - g.px, g.ez - g.pz))
            if abs((brg - self.cam_az + 180.0) % 360.0 - 180.0) > self.hfov / 2.0:
                return OCCLUDED, "카메라 시야각 밖"
        return self.terrain(g)
