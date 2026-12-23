"""임의로 가정한 입력 형식·값의 목록 (실제 인터페이스를 받으면 여기부터 고친다).

각 항목: id, 대상 Feature, 가정 내용, 바꿀 곳(파일:함수), 확인할 상대.
ASSUMED_FORMATS.md는 이 목록을 사람이 읽기 좋게 풀어 쓴 것이다. 두 곳의 ID는 tests/test_risk_inputs.py가 맞춰 본다.
"""
ASSUMPTIONS = [
    {"id": "A-01", "feature": "E01·E04·E07·E11·E14·O02", "what": "인식팀 트랙 메시지 형식 perception.tracks/0-assumed "
     "(t_gen, tracks[], 필드 이름·단위·방위 기준)", "where": "inputs/perception_adapter.py:parse_tracks", "ask": "인식·추적팀"},
    {"id": "A-02", "feature": "E01", "what": "위치 공분산은 [σxx, σxz, σzz] 3성분, 단위 m²", "where": "inputs/perception_adapter.py:_cov",
     "ask": "인식·추적팀"},
    {"id": "A-03", "feature": "E04", "what": "속도는 speed(m/s) + heading_deg(방위 0°=+z, 시계 방향)", "where": "inputs/perception_adapter.py:_velocity",
     "ask": "인식·추적팀"},
    {"id": "A-04", "feature": "E07", "what": "포구 방위 muzzle_az_deg(월드 방위)와 muzzle_sigma_deg(1σ, 도)", "where": "inputs/perception_adapter.py:parse_tracks",
     "ask": "인식·추적팀"},
    {"id": "A-05", "feature": "E14", "what": "트랙 상태 3종 OBSERVED / PREDICTED / LOST, 시각은 모두 sim_time(s)", "where": "inputs/perception_adapter.py:TRACK_STATES",
     "ask": "인식·추적팀"},
    {"id": "A-06", "feature": "E11", "what": "cls 문자열(예: 'tank')과 confidence 0~1", "where": "inputs/perception_adapter.py:parse_tracks",
     "ask": "인식·추적팀"},
    {"id": "A-07", "feature": "O02", "what": "적 차체 방위 body_az_deg(월드 방위), 없으면 null", "where": "inputs/perception_adapter.py:parse_tracks",
     "ask": "인식·추적팀"},
    {"id": "A-08", "feature": "V01", "what": "지형·장애물 격자 terrain.grid/0-assumed (원점, 셀 크기, nx·nz, 행=z 높이 배열, 통행 불가 배열)",
     "where": "inputs/terrain_adapter.py:parse_grid", "ask": "인식·추적팀"},
    {"id": "A-09", "feature": "V01", "what": "실제 격자가 오기 전 대안: 추출한 높이맵(Terrain06) + 시뮬레이터 /update_obstacle 장애물 상자",
     "where": "inputs/terrain_adapter.py:grid_from_local", "ask": "—(로컬 대안)"},
    {"id": "A-10", "feature": "O07", "what": "포탑 사양 turret.spec/0-assumed (선회 °/s per weight, 고저 °/s, 고저각 하한·상한)",
     "where": "inputs/turret_adapter.py:parse_spec", "ask": "인식·추적팀(제공 확인) / 기동·사격팀"},
    {"id": "A-11", "feature": "O07", "what": "형식이 오기 전 로컬 값 [시뮬레이터 실측 2026-12-15, v6]: 선회 40×weight °/s, 고저 5.0×weight °/s, 고저각 차체 기준 −5~+10°. /info playerTurretY는 월드 고각(차체 기울기 포함)이라 기울어진 곳에서는 이 범위를 벗어나 보인다 (v5 9.44~9.75°도 이 효과)",
     "where": "config/risk_engine.json:turret_local", "ask": "—(실측으로 갱신)"},
    {"id": "A-12", "feature": "V07·V08·T03", "what": "아군 상태의 출처는 입력 모드(config input.mode)별 가용표로 정한다. simulation: /info player* (playerTurretX = 포탑 월드 방위, playerTurretY = 포신 월드 고각). 체력은 두 모드 모두 쓰지 않음(Q_NOT_AVAILABLE). 갱신이 멈춘 값은 Q_FROZEN으로 값을 내보내지 않음 (F1~F7)",
     "where": "inputs/availability.py:AVAILABILITY, inputs/freeze.py", "ask": "C1.01 시뮬레이터 연동"},
    {"id": "A-13", "feature": "O14", "what": "/update_bullet {x, y, z, hit}. hit = 'terrain' 또는 장애물 이름(예: House002_9) 관측. 적 탄이 우리 전차에 맞으면 적 서버로 hit = 'blue' (팀 B안 문서, 우리 로그로는 미관측) → 평가 피격 판정에만 쓰고 엔진은 읽지 않음. 맵 밖 탄착은 보고 없음, 맵 안에서도 일부 누락 (v6 m6_fire1)", "where": "inputs/sim_adapter.py:parse_bullet, evaluation/ground_truth.py:gt_versus",
     "ask": "C1.01 시뮬레이터 연동"},
    {"id": "A-14", "feature": "전체", "what": "인식 메시지에는 에피소드 번호가 없다. 이전 에피소드 메시지는 sim_time으로만 가려낸다",
     "where": "inputs/receiver.py:_on_tracks", "ask": "인식·추적팀"},
    {"id": "A-15", "feature": "V07·V08", "what": "versus 모드: /info의 아군 위치·차체·체력은 멈추거나 고정이라 읽지 않고, 아군 위치·포탑은 /get_action 요청 본문 position·turret(0.01 반올림)에서 읽는다. 속도는 위치 변화로 계산. 차체 방향은 제공 안 됨. 근거는 팀 B안 검증 문서 3-4(2026-12-10)이며 우리 versus 로그로는 미검증, 정지 중 0.01 떨림이 versus에서도 있는지 미확인",
     "where": "inputs/availability.py:versus, inputs/sim_adapter.py:parse_action", "ask": "C1.01 시뮬레이터 연동 (versus 실측 로그)"},
    {"id": "A-16", "feature": "T03", "what": "/init 설정(우리 서버 응답)의 blStartX·blStartZ를 아군 시작 위치로 쓴다 (재시작 뒤 첫 값이 이전 에피소드 값인지 확인, F6). rdStart*(적 시작 위치)는 읽지 않는다",
     "where": "inputs/receiver.py:_on_init, replay/sanitize.py:MODEL_SAFE_INIT_KEYS", "ask": "—"},
    {"id": "A-17", "feature": "V01·L3", "what": "/update_obstacle 장애물 상자는 높이 정보가 없어 가시선을 완전히 막는 것으로 본다. 상자는 실제 집 충돌 범위보다 −x 쪽으로 2~3 치우쳐 있어(팀 B안 문서) 옮긴다. D-2(v0.5.0): 받은 상자를 맵 파일과 대조해 맵을 식별하고 zones.obstacle_offset_by_map 값을 쓴다(shortdist 0 m, G-1 실측 근거 / longdist 2.5 m, 팀 문서). 식별 못 하면 zones.obstacle_offset_x_m(2.5 m, 3칸). source local 격자에만 적용",
     "where": "zones/los.py:viewshed, zones/threat.py:terrain_for_zones, zones/map_id.py", "ask": "인식·추적팀(V01 격자에 장애물 높이 제공 여부) / C1.01"},
    {"id": "A-18", "feature": "E07·L1·L2", "what": "트랙 muzzle_az_deg는 월드 방위(0 = +z, 시계 방향)이고 적의 실제 사격 방향이다. 적 차체 기울기는 트랙에 없어 고저각 한계를 적 주변 지형 최대 경사만큼 넓혀 판정한다",
     "where": "zones/threat.py:_enemy", "ask": "인식·추적팀"},
    {"id": "A-19", "feature": "L1·L2", "what": "적 탄도는 공기저항 없는 포물선(포구 속도 57.9 m/s, g 9.81, 포구 높이 지면 위 2.70 m, v5 모델)으로 본다. 탄도상 맞힐 수 없는 칸은 L1·L2가 아니라 L3다",
     "where": "zones/los.py:ballistic_angles", "ask": "—(v5 실측 모델, 오차 −4~+1%)"},
    {"id": "A-20", "feature": "근거리 피신", "what": "도착 시간은 직선 거리와 v6 실측 가속·최고 속도로만 계산한다. 차체 회전 시간과 경사·경로는 넣지 않는다(낙관적). 직선 위 장애물이 있으면 '경로 확인 필요'로 표시만 한다",
     "where": "zones/escape.py:eta_s", "ask": "기동팀(경로 계획)"},
]

IDS = [a["id"] for a in ASSUMPTIONS]
