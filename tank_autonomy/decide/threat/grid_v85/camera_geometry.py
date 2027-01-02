"""화면 좌표 + 거리 -> 월드좌표 (순수 함수, 시뮬레이터 불필요).

좌표계: Unity (x 오른쪽, y 위, z 앞, 왼손 좌표계)
카메라 좌표: x 화면 오른쪽, y 화면 위, z 정면
회전: Unity 오일러각(도) R = Ry(yaw) · Rx(pitch) · Rz(roll). yaw 0 = +z, 90 = +x, pitch + = 아래.
      /info 의 stereoCameraLeftRot 가 이 규약을 따른다.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float


def intrinsics(width, height, vfov_deg=28.0, hfov_deg=None):
    """실제 영상 크기로 계산한다 (창 상태에 따라 1920x1057 로 올 수 있다).
    hfov_deg=None 이면 정사각 픽셀(fx = fy). 거리 모듈의 config 와 같게 둘 것."""
    fy = (height / 2.0) / math.tan(math.radians(vfov_deg) / 2.0)
    fx = fy if hfov_deg is None else (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return Intrinsics(fx, fy, width / 2.0, height / 2.0)


def ray_from_pixel(u, v, k):
    """정면 1m 당 옆·위로 가는 양. 길이는 1 이상이다."""
    return np.array([(u - k.cx) / k.fx, -(v - k.cy) / k.fy, 1.0])


def depth_from_module(dist_m, range_offset_m):
    """거리 모듈의 dist_m = fB/d - range_offset_m 에서 보정 상수를 뺀 깊이 Z(= fB/d).
    range_offset_m 은 거리 모듈 config 의 값(-0.47)을 그대로 넣는다.
    거리 모듈에 보정표(correction_file)를 켜면 이 식은 맞지 않는다."""
    return dist_m + range_offset_m


def slant_from_depth(z, ray):
    """깊이 Z -> 직선거리."""
    return z * float(np.linalg.norm(ray))


def camera_point(slant, ray):
    """직선거리와 시선벡터 -> 카메라 좌표."""
    return slant * ray / np.linalg.norm(ray)


def rotation_unity(pitch_deg, yaw_deg, roll_deg):
    """카메라 좌표 -> 월드 방향 회전행렬. 인자 순서는 Unity 의 (x, y, z)."""
    x, y, z = (math.radians(a) for a in (pitch_deg, yaw_deg, roll_deg))
    rx = np.array([[1, 0, 0], [0, math.cos(x), -math.sin(x)], [0, math.sin(x), math.cos(x)]])
    ry = np.array([[math.cos(y), 0, math.sin(y)], [0, 1, 0], [-math.sin(y), 0, math.cos(y)]])
    rz = np.array([[math.cos(z), -math.sin(z), 0], [math.sin(z), math.cos(z), 0], [0, 0, 1]])
    return ry @ rx @ rz


def world_point(cam_pos, rot, p_cam):
    return np.asarray(cam_pos, float) + rot @ p_cam


def horizontal_unit(from_pos, to_pos):
    """from -> to 의 수평(xz) 단위벡터. 중심 보정에 쓴다. 바로 위·아래면 None."""
    d = np.asarray(to_pos, float) - np.asarray(from_pos, float)
    d[1] = 0.0
    n = float(np.linalg.norm(d))
    return None if n < 1e-9 else d / n


def left_camera_pose(info):
    """/info 에서 왼쪽 카메라의 (월드 위치, 회전행렬). 값이 없으면 None.
    읽는 키는 stereoCameraLeftPos, stereoCameraLeftRot 뿐이다 (적 정보는 읽지 않는다)."""
    try:
        p, r = info["stereoCameraLeftPos"], info["stereoCameraLeftRot"]
        pos = np.array([float(p[a]) for a in "xyz"])
        rot = rotation_unity(*(float(r[a]) for a in "xyz"))
    except (KeyError, TypeError, ValueError):
        return None
    return pos, rot
