"""평가용 '아군 → 적' 기하학적 가시성 (v0.7.5 mock 트랙용). 엔진(risk_engine)은 이 모듈을 쓰지 않는다.

위협 지도의 가시선(적 → 각 칸, src/risk_engine/zones/los.py)과 방향이 반대이고 코드도 공유하지 않는다.
평가용 가시선 src/evaluation/los.py(line_of_sight)를 쓴다.

결과: (상태, 사유). 상태는 VISIBLE | OCCLUDED | UNKNOWN.
  UNKNOWN: 지형 미수신(terrain None), 장애물 미수신(boxes None), 관측자·대상이 지형 밖, GT 값 없음.
  장애물 '정상 수신된 빈 목록'([])은 미수신과 다르다: 장애물 없음으로 계산한다.
  장애물 상자는 높이가 없어 지나가기만 해도 막는다 (가정 EA-01, 공식 API /update_obstacle에 높이 없음).
기하학적 가시성은 실제 영상 탐지 성공이 아니다. 센서 거리 제한은 두지 않는다 (사용자 결정 2026-12-18, 자료 없음).

높이 (출처)
  관측자 눈: 아군 지면 + eye_h. 기본 3.02 m = 포탑 카메라 − 차체 위치 실측 (ZA-6, /info 714프레임) [실측]
  대상: 적 지면 + target_h. 기본 1.5 m = 평가 기준 위협과 같은 차체 중심 가정 [추정]
장애물 보정
  boxes는 /update_obstacle 원본 좌표를 그대로 쓴다 (offset_x_m 0). 이미 옮긴 상자(boxes_shifted=True)에 다시 보정을
  주면 이중 보정이라 ValueError.
"""
from __future__ import annotations

import math
from typing import Optional

from .los import EvalTerrain, line_of_sight

VISIBLE, OCCLUDED, UNKNOWN = "VISIBLE", "OCCLUDED", "UNKNOWN"
DEFAULT_EYE_H = 3.02
DEFAULT_TARGET_H = 1.5


class TerrainVisibility:
    def __init__(self, terrain: Optional[EvalTerrain], boxes: Optional[list], eye_h: float = DEFAULT_EYE_H,
                 target_h: float = DEFAULT_TARGET_H, step_m: float = 0.5, offset_x_m: float = 0.0,
                 boxes_shifted: bool = False, source: str = ""):
        if boxes_shifted and offset_x_m:
            raise ValueError("이미 보정한 장애물 상자에 다시 보정 (이중 보정)")
        self.ter = terrain
        self.boxes = None if boxes is None else [(b[0] + offset_x_m, b[1] + offset_x_m, b[2], b[3]) for b in boxes]
        self.eye_h, self.target_h, self.step = eye_h, target_h, step_m
        self.meta = {"eye_h_m": eye_h, "target_h_m": target_h, "step_m": step_m, "offset_x_m": offset_x_m,
                     "boxes": None if boxes is None else len(boxes), "terrain": terrain is not None, "source": source,
                     "sensor_range_m": None}

    def set_boxes(self, boxes: Optional[list], offset_x_m: float = 0.0) -> None:
        """R-02 (v0.7.6): 장애물을 나중에 받는 경로(데이터셋 생성)용. None = 아직 미수신(UNKNOWN), [] = 정상 수신된 빈 목록."""
        self.boxes = None if boxes is None else [(b[0] + offset_x_m, b[1] + offset_x_m, b[2], b[3]) for b in boxes]
        self.meta["boxes"] = None if boxes is None else len(boxes)

    def _inside(self, x, z) -> bool:
        return 0.0 <= x <= self.ter.size and 0.0 <= z <= self.ter.size

    def __call__(self, g) -> tuple:
        if self.ter is None:
            return UNKNOWN, "지형 미수신"
        if self.boxes is None:
            return UNKNOWN, "장애물 미수신"
        vals = (g.px, g.pz, g.ex, g.ez)
        if any(v is None or not math.isfinite(v) for v in vals):
            return UNKNOWN, "GT 위치 없음"
        if not (self._inside(g.px, g.pz) and self._inside(g.ex, g.ez)):
            return UNKNOWN, "관측자 또는 대상이 지형 밖"
        ok = line_of_sight(self.ter, (g.px, g.pz), (g.ex, g.ez), self.eye_h, self.target_h, self.step, self.boxes, True)
        return (VISIBLE, "가시선 트임") if ok else (OCCLUDED, "지형 또는 장애물에 가림")
