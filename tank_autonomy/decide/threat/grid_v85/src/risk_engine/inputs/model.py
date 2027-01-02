"""모델 입력 자료형. 위험 판단 엔진은 이 자료형만 본다.

GT 분리 원칙: 여기에는 적의 실제 위치·포탑·체력·실제 거리(/info enemy*·distance)를 담을 필드가 없다.
적에 관한 값은 EnemyTrack(인식 결과)으로만 들어온다. tests/test_gt_separation.py가 필드 이름을 검사한다.
좌표: Unity 월드, x·z 수평, y 수직, 1 unit = 1 m. 방위: 0° = +z, 시계 방향. 시각: sim_time(s).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from ..quality import Q


@dataclass(frozen=True)
class OwnState:
    """V07 아군 위치·속도, V08 차체·포탑 방위, O11 체력, T03 시각.

    어느 필드를 어디서 읽는지는 입력 모드에 따른다 (inputs/availability.py). 쓸 수 없는 필드
    (Q_NOT_AVAILABLE·Q_FROZEN·Q_MISSING)는 **None**으로 둔다. 값이 메시지에 있어도 여기에 넣지 않으므로
    갱신되지 않는 값을 정상 값처럼 읽을 수 없다. 필드별 품질은 InputQuality.own_fields에 있다.
    """
    t: float
    x: Optional[float]
    y: Optional[float]
    z: Optional[float]
    speed: Optional[float]
    body_az_deg: Optional[float]        # simulation: playerBodyX
    body_pitch_deg: Optional[float]     # simulation: playerBodyY
    body_roll_deg: Optional[float]      # simulation: playerBodyZ
    turret_az_deg: Optional[float]      # simulation: playerTurretX / versus: /get_action turret.x
    gun_pitch_deg: Optional[float]      # simulation: playerTurretY / versus: /get_action turret.y (월드 고각)
    health: Optional[float]             # 두 모드 모두 현재 Q_NOT_AVAILABLE → None
    source: str = "info"                # "info" | "action"
    t_estimated: bool = False           # True: 시각을 직전 /info 시각 + 수신 간격으로 추정 (versus)


@dataclass(frozen=True)
class EnemyTrack:
    """인식팀 트랙 하나 (E01·E04·E07·E11·E14·O02). 형식은 A-01~A-07 가정."""
    track_id: str
    t_gen: float                          # 이 트랙 값의 생성 sim_time
    state: str                            # OBSERVED / PREDICTED / LOST (A-05)
    t_last_obs: Optional[float]           # 마지막 실제 관측 시각
    t_first_det: Optional[float]          # 최초 탐지 시각
    x: Optional[float]
    z: Optional[float]
    pos_cov: Optional[tuple]              # (σxx, σxz, σzz) m²
    speed: Optional[float]                # m/s
    heading_deg: Optional[float]
    muzzle_az_deg: Optional[float]        # E07
    muzzle_sigma_deg: Optional[float]
    body_az_deg: Optional[float]          # O02
    cls: Optional[str]                    # E11
    confidence: Optional[float]
    quality: Q = Q.OK
    issues: tuple = ()
    # [v0.7.5 선택 필드] 적 포신 고저각. 단위 도(°), 위(+)가 양수. 기준 gun_pitch_frame: "world"(수평면 기준) | "hull"(차체 기준) |
    # None(모름). 시각은 이 트랙의 t_gen. 출처는 인식 결과(트랙 메시지). 값이 없거나 기준을 모르면 엔진은 '현재 각도 도달거리'를
    # 미정으로 두고 0°를 채우지 않는다. 품질은 트랙 quality를 따른다.
    gun_pitch_deg: Optional[float] = None
    gun_pitch_frame: Optional[str] = None
    muzzle_status: str = "KNOWN"


@dataclass(frozen=True)
class TurretSpec:
    """O07 포탑 회전 속도·고저각 한계 (A-10, A-11)."""
    yaw_rate_deg_s_per_weight: float
    pitch_rate_deg_s: float
    pitch_min_deg: float
    pitch_max_deg: float
    source: str                           # "interface" | "local"


@dataclass
class TerrainGrid:
    """V01 지형·장애물 격자 (A-08, A-09). heights·blocked는 행 = z, 열 = x."""
    origin_x: float
    origin_z: float
    cell_m: float
    nx: int
    nz: int
    heights: object                       # numpy 2차원 배열 또는 리스트의 리스트 (m)
    blocked: object                       # 같은 크기, True = 장애물
    source: str                           # "interface" | "local"
    # D-2 (v0.5.0): blocked를 만든 /update_obstacle 상자 (x_min, x_max, z_min, z_max). 맵 식별에만 쓴다. 없으면 None
    boxes: object = None
    # v0.7.7: 장애물 칸을 만든 규칙과 얇은 상자 보완 기록 (terrain_adapter.grid_from_local). 없으면 None (v0.7.6 이하·외부 격자)
    fill_info: object = None

    def index_of(self, x: float, z: float) -> Optional[tuple]:
        j = int((x - self.origin_x) / self.cell_m)
        i = int((z - self.origin_z) / self.cell_m)
        if 0 <= i < self.nz and 0 <= j < self.nx:
            return i, j
        return None


@dataclass(frozen=True)
class ShotEvent:
    """O14 아군 사격 결과 /update_bullet (A-13)."""
    t_recv: float
    x: float
    y: float
    z: float
    hit: str


@dataclass
class InputQuality:
    own: Q = Q.NOT_RECEIVED                      # 아군 /info 수신 흐름 상태 (시각 기준 신선도). 값 사용 여부는 own_pose
    own_pose: Q = Q.NOT_RECEIVED                 # 위치·포탑·포신 모두 Q_OK일 때만 Q_OK. 판단 모듈은 이것을 본다
    own_fields: dict = field(default_factory=dict)   # 필드별 품질 (availability.OWN_FIELDS → Q)
    own_reasons: dict = field(default_factory=dict)  # 필드별 사유 (NOT_AVAILABLE·FROZEN·MISSING)
    mode: Optional[str] = None
    own_unchanged_s: Optional[float] = None      # versus: /get_action 값이 그대로인 시간 (F2 창 안의 남은 위험 표시)
    tracks: dict = field(default_factory=dict)   # track_id → Q
    terrain: Q = Q.NOT_RECEIVED
    turret: Q = Q.NOT_RECEIVED
    # 2026-12-16 추가 (v8 P-1·P-2, 판단에는 쓰지 않는 근거 기록)
    terrain_basis: dict = field(default_factory=dict)   # 지형 품질의 근거: 출처, 장애물 상태(미수신/빈 목록/있음), 수신 시각·에피소드
    stream: dict = field(default_factory=dict)          # 이번 에피소드(/init 이후) 메시지 흐름 사실값: /info·/get_action 건수, 마지막 수신 경과
    config_fallbacks: list = field(default_factory=list)  # 설정 미정(null·없음)이라 대신 쓴 값 목록 (2026-12-16 A-2). 판정이 실제로 그 값을 썼는지와 무관하게 늘 기록


@dataclass
class InputFrame:
    """판단 1회분 입력 묶음. 엔진의 유일한 입력."""
    episode: int
    t: Optional[float]                    # 판단 기준 sim_time (마지막 수용 /info 시각)
    own: Optional[OwnState]
    tracks: list                          # list[EnemyTrack] (최신 1개씩, 품질 표시 포함)
    terrain: Optional[TerrainGrid]
    turret: Optional[TurretSpec]
    shots: list                           # 이번 에피소드 ShotEvent 목록
    quality: InputQuality
    notes: list = field(default_factory=list)
