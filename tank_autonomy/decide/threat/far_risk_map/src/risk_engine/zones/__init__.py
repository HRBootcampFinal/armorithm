"""L1·L2·L3 위협 구역 격자와 근거리 피신 안전지대. 입력은 inputs.InputFrame만 받는다.

evaluation·replay·mock_provider를 import하지 않는다 (GT 분리, 순환 방지).
"""
from .threat import ALL_STATES, CODE, CODE_NAME, J_HOLD, J_NOT_CONFIGURED, ThreatGrid, compute_threat
from .escape import EscapeResult, compute_escape

__all__ = ["ALL_STATES", "CODE", "CODE_NAME", "J_HOLD", "J_NOT_CONFIGURED", "ThreatGrid", "compute_threat",
           "EscapeResult", "compute_escape"]
