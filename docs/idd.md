> **원본은 Notion입니다.** 이 파일은 2026-12-30에 복사한 사본입니다(ARM-IDD-001 Rev.5).
> 수정은 Notion에서 하고, 개정이 생기면 이 파일을 다시 복사합니다.
> 원본: https://app.notion.com/p/4301eab5b9a180c992b3c723b2b023a3
> 다이어그램은 사본에 옮기지 않았습니다. 원본에서 확인하세요.

# 인터페이스 설계 기술서 (IDD)

Interface Design Description

IRS를 실제 형식으로 확정합니다. 프로토콜, 메시지 구조, 필드·타입·단위, 주기, 에러 처리가 들어갑니다.

| 항목 | 내용 |
| --- | --- |
| 프로젝트 | Armorithm |
| 문서 종류 | 인터페이스 설계 기술서 (Interface Design Description, IDD) |
| 문서 번호 | ARM-IDD-001 Rev.5 |
| 작성 | Armorithm 팀 |
| 상위 문서 | ARM-IRS-001 Rev.4, ARM-SDD-001 Rev.4 |

**개정 이력**

| 개정 | 일자 | 내용 | 작성 |
| --- | --- | --- | --- |
| Rev.0 | 2026-12-11 | 초안 작성 (TBD 포함) | 류윤성 |
| Rev.1 | 2026-12-15 | 체크포인트 이동 반영(ARM-SRS-001 Rev.1): M01 state·checkpoints, M15 checkpoints, 5.2 표시 규칙 | 류윤성 |
| Rev.2 | 2026-12-16 | 시뮬레이터 실측 보고서(2026-12-12) 반영: 7장 TBD 상태 갱신(해결 TBD-39·40, 일부 해결 TBD-38). 본문 반영은 별도 개정 | 류윤성 |
| Rev.3 | 2026-12-16 | 시뮬레이터 실측 보고서(R7) 본문 반영: R7 추가, 참조 문서 개정 번호, 3.1 포트·영상 형식, 3.2 startMode(TBD-48)·detectMode·saveLidarData·destoryObstaclesOnHit, 3.3 /start 실측 동작, 3.4 주기·time 정렬·LiDAR 필드·control 생략, 3.5 회전 없음 표기·명령 유지, 3.6·3.7 영상 형식·주기, 3.8 hit 값·장애물·충돌, TBD-48 신설 | 류윤성 |
| Rev.4 | 2026-12-16 | 기획서 Rev.2·Rev.3과 ARM-SDD-001 Rev.3 반영(위험 점수 방식, 근거리 조준 완료 시간 비교): 참조 문서 개정 번호, M01 danger를 위험 점수·구간 격자로 변경, M01 engage\_eval 신설, M15 높이 출처(맵 DEM), 5.2 위험 점수·근거리 유불리 표시 규칙, 7장 TBD 위치 | 류윤성 |
| Rev.5 | 2026-12-30 | 음향 센서 기반 적 장전 상태 추정 반영(ARM-SRS-001 Rev.5, ARM-IRS-001 Rev.4, ARM-SDD-001 Rev.4): 1장 IF-04, 참조 문서 개정 번호, M01 enemy\_reload 신설, 5.2 적 장전 상태 표시 규칙, 6장 IF-04 음향 센서 인터페이스 신설, 기존 6·7장을 7·8장으로, 추적성 | 류윤성 |

## 1. 범위

### 1.1 식별

이 문서는 ARM-IRS-001이 정의한 인터페이스 4개의 설계를 기술한다.

| IF | 양단 | 이 문서의 장 |
| --- | --- | --- |
| IF-01 | 시뮬레이터(Tank Challenge v2.3.10.1) ↔ 전차 자율 SW(CSCI-1) | 3장 |
| IF-02 | 전차 자율 SW(CSCI-1) ↔ 지휘통제 SW(CSCI-2) | 4장 |
| IF-03 | 지휘통제 SW(CSCI-2) ↔ 지휘부(운용자) | 5장 |
| IF-04 | 외부 음향 센서 → 전차 자율 SW(CSCI-1) | 6장 |

### 1.2 문서 개요

- IF-01은 시뮬레이터 제작사가 정한 형식이다. 3장은 그 형식을 옮기고, 우리 체계가 각 필드를 어떻게 쓰는지를 덧붙인다. 문서와 실제 동작이 다르면 실측(R7)을 따른다.
- IF-02는 우리가 정하는 형식이다. 전송 미들웨어가 정해지지 않았으므로(TBD-10) 미들웨어와 상관없이 JSON 메시지 본문을 정의한다. 미들웨어가 정해지면 같은 필드를 그 미들웨어의 형식(예: ROS 2 메시지)으로 옮긴다.
- IF-03은 화면 배치와 입력 방법을 정의한다.
- IF-04는 우리가 정하는 형식이다. 6장은 HTTP 엔드포인트와 JSON 본문을 정의한다.
- 8장의 미결 사항은 TBD-38부터 번호를 매긴다.

## 2. 참조 문서

| 번호 | 문서 | 비고 |
| --- | --- | --- |
| R1 | ARM-SRS-001 Rev.5 | TBD-01\~20, TBD-44\~47, TBD-49\~57 |
| R2 | ARM-IRS-001 Rev.4 | 인터페이스 요구사항, TBD-21\~26 |
| R3 | ARM-SDD-001 Rev.4 | 담당 CSC, TBD-27\~37 |
| R4 | MIL-STD-498 IDD DID (DI-IPSC-81436) | 문서 구성 |
| R5 | Tank Challenge 문서 v2.3.10.1, 3.2 API Docs | IF-01 형식의 원본 |
| R6 | 이전 기수 파일럿 인수인계 문서(HANDOFF) | 실측 주기, 스테레오 기선 |
| R7 | Tank Challenge 시뮬레이터 실측 보고서(2026-12-12) | IF-01 실측 동작 |

## 3. IF-01 시뮬레이터 인터페이스

### 3.1 공통 사항

| 항목 | 내용 |
| --- | --- |
| 역할 | 시뮬레이터가 HTTP 클라이언트, CSCI-1(C1.01)이 HTTP 서버다. |
| 주소 | 아군 엔드포인트와 적 엔드포인트(적 AI, 시험 지원 SW)는 포트를 나눈다. 아군 포트는 5000(R7), 적 포트는 TBD-38이다. 음향 센서(IF-04)는 이와 다른 포트를 쓴다(6.1). |
| 본문 | `Content-Type: application/json`. 영상을 담는 `/detect`와 `/stereo_image`는 `multipart/form-data`로 1920×1080 JPEG를 담는다(R7). |
| 좌표 | 월드 좌표 x·z 수평, y 수직, 단위 m. 맵 크기 300 × 300 |
| 각도 | 도(°). 포탑의 X는 방위, Y는 고각이다. |
| 오류 응답 | HTTP 400, `{"status": "ERROR", "message": "<사유>"}` |

표의 "우리 사용" 열에서 **기록 전용**은 적의 실제값이라 운용 경로에 넘기지 않고 C1.08에만 남긴다는 뜻이다(ADR-0001).

### 3.2 GET /init

| 키 | 형 | 의미 | 우리 값 |
| --- | --- | --- | --- |
| startMode | string | `start` 또는 `pause`. 실측: `pause`면 `/start`가 호출되지 않아 메뉴에서 Start를 눌러야 하고, `start`면 바로 시작한다(R7) | TBD-48 |
| blStartX, blStartY, blStartZ | float | 아군 시작 위치 | 시나리오별 |
| rdStartX, rdStartY, rdStartZ | float | 적 시작 위치 | 시나리오별 |
| trackingMode | bool | Tracking Mode | `true` |
| detectMode | bool | Detect Mode. 문서의 `detactMode` 철자는 동작하지 않는다(R7) | `true` |
| logMode | bool | Log Mode(`/info` 전송) | `true` |
| stereoCameraMode | bool | 스테레오 영상 전송 | `true` |
| enemyTracking | bool | 적이 적 엔드포인트로 움직임 | 적 AI 사용 시 `true` |
| saveSnapshot, saveStereoCamera | bool | 시뮬레이터 쪽 저장 | `false`(기록은 C1.08이 한다) |
| saveLidarData | bool | LiDAR CSV 저장. 360방향 × 8채널(2,880점), 수평각은 포탑 기준 상대각, 수직각은 양수가 아래 | `true`. `/info`의 LiDAR 값은 쓸 수 없어 저장된 CSV를 지형 지도에 쓴다(R7) |
| saveLog | bool | 시뮬레이터 로그 저장 | `true`(대조용) |
| lux | int | 조명값 | 시나리오별 |
| destoryObstaclesOnHit | bool | 피격 시 장애물 파괴(문서 철자 그대로) | `false`(엄폐 위치가 사라지지 않게). 실측에서는 켜도 바위·벽·자동차가 부서지지 않았다(R7) |

### 3.3 GET /start

문서상 에피소드가 중지 상태일 때 시뮬레이터가 1초마다 요청한다. 응답 `{"control": "start" | "pause"}`. C1.01은 시험 운영자가 시작할 때까지 `pause`를 돌려준다. 다만 실측에서는 `startMode=pause`일 때 `/start`가 호출되지 않았다(R7). 시작 방식은 TBD-48로 정한다.

### 3.4 POST /info

**요청(시뮬레이터 → CSCI-1)**, 실측 주기 519 ms(0.5초 설정)·138 ms(0.1초 설정). 서버 재시작 직후 밀린 요청은 순서가 섞여 오므로 `time`으로 정렬한다(R7)

| 키 | 형 | 의미 | 우리 사용 |
| --- | --- | --- | --- |
| time | float | 에피소드 경과 시간(s) | 관측 프레임 시각 |
| distance | float | 아군–적 거리 | **기록 전용** |
| playerPos \{x, y, z\} | float | 아군 위치 | 자차 상태 |
| playerSpeed | float | 아군 속력 | 자차 상태 |
| playerHealth | float | 아군 체력 | 피격 판정(감소 시 사건 M06) |
| playerTurretX, playerTurretY | float | 아군 포탑 방위·고각 | 자차 상태, 선조준 |
| playerBodyX, playerBodyY, playerBodyZ | float | 아군 차체 자세 | 자차 상태 |
| enemyPos, enemySpeed, enemyHealth | — | 적 실제값 | **기록 전용** |
| enemyTurretX/Y, enemyBodyX/Y/Z | float | 적 실제값 | **기록 전용**(포구 방향 학습 정답) |
| lidarOrigin \{x, y, z\}, lidarRotation \{x, y, z\} | float | LiDAR 원점·자세 | 쓰지 않음(원점이 전차를 따라가지 않음, R7) |
| lidarPoints\[\] | array | 점별 angle, verticalAngle, distance, position\{x,y,z\}, isDetected, channelIndex(1\~8) | 쓰지 않음. 기본으로 비어 있고 원점이 전차를 따라가지 않는다(R7). 지형 지도는 `saveLidarData` CSV를 쓴다(3.2) |

**응답**: `{"status": "success", "message": "Data received"}`. `control`(`pause`, `reset`)은 시험 운영자가 요청했을 때만 넣는다. `control`은 빼도 된다(R7).

### 3.5 POST /get\_action

**요청**: `{"position": {x, y, z}, "turret": {x, y}}` — 아군 위치와 포탑 방위·고각.

**응답(CSCI-1 → 시뮬레이터)**

| 키 | command 값 | weight | 비고 |
| --- | --- | --- | --- |
| moveWS | `W` 전진, `S` 후진, `STOP` 정지 | 0.1\~1.0 |  |
| moveAD | `A` 좌회전, `D` 우회전 | 0.1\~1.0 | 회전 없음은 키 생략, 빈 문자열, `STOP` 모두 가능(R7) |
| turretQE | `Q` 포탑 좌, `E` 포탑 우 | 0.1\~1.0 | 회전 없음은 키 생략, 빈 문자열, `STOP` 모두 가능(R7) |
| turretRF | `R` 포각 상승, `F` 포각 하강 | 0.1\~1.0 | 회전 없음은 키 생략, 빈 문자열, `STOP` 모두 가능(R7) |
| fire | `true` / `false` | — | `true`는 C1.06의 사격 판정을 통과한 주기에만 |

명령은 다음 `/get_action` 응답이 올 때까지 유지된다. 응답이 늦거나 서버가 멈추면 전차는 직전 명령을 계속 실행한다. 속도와 회전률은 weight에 비례한다(R7).

연속 제어량 u(−1\~1)는 부호로 command를, \|u\|를 weight로 바꾼다. \|u\| \< 0.1이면 정지로 본다. 정지 행동(SDD 5.1.1)은 moveWS `STOP`, 나머지 회전 없음, `fire=false`다.

### 3.6 POST /detect

**요청**: `image` — 터렛 뷰 영상(`multipart/form-data`, 1920×1080 JPEG). 실측 주기 643 ms(0.5초 설정), 230 ms(0.1초 설정)(R7).

**응답**: 탐지 상자 배열. 시뮬레이터 화면에 그려지므로 시험 때 탐지 결과를 눈으로 확인하는 데 쓴다.

| 키 | 형 | 우리 값 |
| --- | --- | --- |
| className | string | `enemy_tank` |
| bbox | \[x1, y1, x2, y2\] | 픽셀 좌표 |
| confidence | float | 탐지 신뢰도 |
| color | string | `#FF0000` |
| filled | bool | `false` |
| updateBoxWhileMoving | bool | `false` |

### 3.7 POST /stereo\_image

**요청**: `left_image`, `right_image`. `multipart/form-data` JPEG. 실측 주기 641 ms(0.5초 설정), 230 ms(0.1초 설정)(R7). 거리 추정에는 실측 기선 1.04 m를 쓴다(문서값 1.115 m). **응답**: `{"status": "OK"}`.

### 3.8 사건성 엔드포인트

| 엔드포인트 | 요청 본문 | 우리 사용 |
| --- | --- | --- |
| POST /update\_bullet | `{x, y, z, hit}`. `hit`는 문자열. 실측 값: `terrain`, `enemy`, 장애물 이름(예: `Tree001`). 아군 피격 시의 값은 TBD-23 | 탄도 검증, 사건 M06 |
| POST /set\_destination | `{"destination": "x,y,z"}` 문자열 | 쉼표로 나눠 목적지로 쓴다. 사건 M06 |
| POST /update\_obstacle | `{"obstacles": [{x_min, x_max, z_min, z_max}, …]}` | 장애물 격자. 나무는 줄기 크기(1×1 m)로만 온다(R7) |
| POST /collision | `{objectName, position{x, y, z}}` | 기록, 경로 재계획. 전차는 장애물을 감속 없이 통과하고, 이 호출이 물체마다 한 번 온다(R7) |

응답은 모두 `{"status": "OK"}`이다.

## 4. IF-02 CSCI 간 인터페이스

### 4.1 공통 사항

모든 메시지는 UTF-8 JSON 객체 하나다. 필드 이름은 영문 snake\_case, 좌표는 IF-01과 같은 월드 좌표(m), 각도는 도(°), 시각은 초 단위 실수다.

**공통 봉투**

| 필드 | 형 | 의미 |
| --- | --- | --- |
| msg | string | 메시지 ID(`M01`\~`M15`, `ACK`) |
| seq | int | 송신자별 일련번호, 메시지 종류마다 1씩 증가 |
| uid | string | 메시지 고유 ID(UUID). 보장 메시지의 확인에 쓴다 |
| src | string | `csci1` 또는 `csci2` |
| t\_sent | float | 송신 벽시계 시각(Unix 초) |
| sim\_time | float | 송신 시점의 마지막 시뮬레이터 `time`. CSCI-2는 마지막으로 받은 값 |
| body | object | 메시지별 본문(4.3) |

**전달 보장**: IRS 3.3.1에서 "보장"인 메시지는 수신자가 `ACK`(body: `{"ref_uid": <uid>}`)를 돌려준다. 송신자는 TBD-41 안에 ACK가 없으면 같은 uid로 다시 보내고, 수신자는 이미 처리한 uid를 버린다. "최신 것만"인 메시지는 ACK가 없고, 수신자는 seq가 마지막으로 처리한 것보다 작은 메시지를 버린다. 미들웨어(TBD-10)가 신뢰성 있는 전달을 제공하면 ACK 계층을 그 기능으로 대신한다.

### 4.2 공통 자료형

| 자료형 | 필드 |
| --- | --- |
| Point | `x`, `z` (float) |
| Pose | `x`, `y`, `z`, `body_yaw`, `turret_yaw`, `turret_pitch` (float) |
| Track | `track_id`(int), `x`, `z`, `cov`(\[σxx, σxz, σzz\]), `muzzle_az`, `muzzle_sigma`, `close_range`(bool, 식별 거리 안), `last_seen`(sim\_time), `predicted`(bool, 놓친 뒤 예측 중) |
| Grid | `origin`(Point), `cell`(m, TBD-27), `width`, `height`(칸 수), `data`(문자열, 부호화는 TBD-42) |

### 4.3 메시지 본문

#### M01 상황 보고 (전차 → 지휘, 주기 TBD-08, 최신 것만)

| 필드 | 형 | 의미 |
| --- | --- | --- |
| mode | string | `auto` 또는 `manual` |
| link | string | `up` 또는 `recovering` |
| state | string | 판단 상태: `move`, `assess`, `to_checkpoint`(체크포인트 이동), `hold`(대기), `evade`, `retreat`, `reroute`, `arrived` |
| engage | string | 교전 상태: `none`, `pre_aim`, `awaiting_approval`, `firing` |
| pose | Pose | 아군 자세 |
| speed, health | float | 아군 속력, 체력 |
| destination | Point | 목적지 |
| path | Point\[\] | 현재 경로의 경유점 |
| tracks | Track\[\] | 적 트랙 |
| danger | \{`score`, `band`: Grid\} | 위험 점수 지도. `score`는 칸별 위험 점수(0\~1을 0\~255로 양자화), `band`는 칸별 구간(0 없음, 1 L1, 2 L2, 3 L3)이다. 값이 바뀐 때만 넣고, 없으면 직전 값을 유지한다 |
| engage\_eval | \{`t_own`, `t_enemy`: float, `favorable`: bool\} 또는 null | 근거리 조준 완료 예상 시간(아군·적, s)과 유불리 판정(SDD 5.1.4). 원거리에서는 null |
| impact | Point 또는 null | 예상 탄착 지점 |
| checkpoints | \[\{`x`, `z`, `id`, `distance`, `risk`, `cost`, `excluded`: null/`l1_path`/`in_los`, `selected`(bool)\}\] | 체크포인트 후보별 거리(m)·위험도·이동소요, 제외 사유(L1 경로/적 가시선), 선택 여부 |
| action | \{`kind`, `scores`: \{행동: 점수\}, `conditions`: string\[\]\} | 선택 행동과 후보 점수, 충족한 결정표 조건 |
| enemy\_reload | \{`state`: `loading`/`ready`/`unknown`, `remaining_s`: float 또는 null, `last_shot_confidence`: float 또는 null, `sensor_link`: `up`/`down`/`none`\} | 적 장전 상태(SDD 5.1.4). `loading` 장전 중, `ready` 장전 완료 추정, `unknown` 불명. `remaining_s`는 장전 중일 때만 값이 있다. `sensor_link`의 `none`은 음향 센서를 쓰지 않는 설정이다 |

#### M02 영상 프레임 (전차 → 지휘, 영상 수신 시, 최신 것만)

| 필드 | 형 | 의미 |
| --- | --- | --- |
| frame\_id | int | 프레임 번호 |
| image | string | JPEG, base64 |
| width, height | int | 픽셀 크기 |
| detections | \[\{`bbox`: \[x1,y1,x2,y2\], `confidence`, `track_id`, `muzzle_az`\}\] | 탐지 상자와 추정 포구 방향 |
| aim\_point | \{`u`, `v`\} 또는 null | 영상 위 조준 지점(픽셀) |

#### M03 사격 승인 요청 (전차 → 지휘, 보장)

`req_id`(string), `track_id`(int), `distance`(float), `aim_error_deg`(float), `valid_s`(float, 유효 시간 TBD-07), `reason`(string, 요청 근거)

#### M04 승인 요청 취소 (전차 → 지휘, 보장)

`req_id`, `reason`: `danger_zone`(위험 지대 진입) / `timeout`(시간 초과) / `mode_change`(모드 전환) / `no_engage`(교전 금지)

#### M05 명령 응답 (전차 → 지휘, 보장)

`cmd_id`, `result`: `accepted` / `rejected`, `reason`(string, 거부 시)

#### M06 사건 알림 (전차 → 지휘, 보장)

`event`: `hit`(피격) / `fired`(사격 실행) / `arrived`(도착) / `dest_changed_sim`(시뮬레이터에서 목적지 변경) / `link_lost`(통신 두절 판정), `at`(sim\_time), `position`(Point), `detail`(object, 사건별 추가 정보)

#### M07 두절 중 기록 보고 (전차 → 지휘, 보장, 통신 복구 시)

`from`, `to`(sim\_time), `positions`(\[\{`t`, `x`, `z`\}\]), `actions`(\[\{`t`, `kind`\}\]), `events`(M06 body 배열)

#### M10 사격 결정 (지휘 → 전차, 보장)

`req_id`, `decision`: `approve` / `deny`

#### M11 작전 명령 (지휘 → 전차, 보장)

| kind | 명령 | params |
| --- | --- | --- |
| `extend_wait` | 대기 연장 | `{"seconds": float}` |
| `set_destination` | 목적지 변경 | `{"x": float, "z": float}` |
| `mark_danger` | 위험 구역 지정 | `{"polygon": Point[]}` 또는 `{"circle": {x, z, r}}` |
| `no_engage` | 교전 금지 | `{"on": bool}` |
| `return` | 귀환 | `{}` (시작 위치로) |
| `stop` | 정지 | `{}` |
| `resume` | 재개 | `{}` |

공통 필드: `cmd_id`(string), `kind`, `params`, `origin`(`fixed` 또는 `llm`, LLM 변환을 거친 명령인지 기록용)

#### M12 모드 전환 (지휘 → 전차, 보장)

`cmd_id`, `mode`: `auto` / `manual`

#### M13 직접 조작 입력 (지휘 → 전차, 최신 것만)

`t_input`(벽시계), `move_ws`, `move_ad`, `turret_qe`, `turret_rf`(float, −1\~1), `fire`(bool). C1.06은 IF-01 3.5의 규칙으로 `/get_action` 응답으로 바꾼다. `t_input`이 TBD-25보다 오래되면 정지 행동을 낸다.

#### M14 하트비트 (지휘 → 전차, 주기 TBD-24, 최신 것만)

본문 없음(`{}`). 봉투의 seq와 t\_sent로 충분하다.

#### M15 설정 동기화 (전차 → 지휘, 보장, 연결·재연결 시)

`terrain`: \{`obstacles`: \[\{x\_min, x\_max, z\_min, z\_max\}\], `grid`: Grid(장애물·높이. 높이는 맵 DEM, 확보 방법 TBD-05)\}, `scenario`: \{`map`(string), `player_start`(Point), `enemy_start`(Point 또는 null, 운용 중에는 보내지 않는다), `destination`(Point), `checkpoints`(\[\{`id`, `x`, `z`\}\])\}

## 5. IF-03 운용자 화면

### 5.1 화면 배치

*(다이어그램: 운용자 화면 배치 · 뷰 4개, 조작 영역 4칸 — Notion 원본 참조)*

지휘부 운용자 1명이 한 화면으로 운용한다. 위쪽 네 뷰는 표시 전용이고, 입력은 모두 아래 조작 영역에서 한다. 상황도에서 지점을 고르는 것은 예외로, 고른 좌표는 작전 명령 입력칸으로 넘어간다. 사격 승인 요청 칸은 요청이 있을 때 강조 표시되고 알림음을 낸다.

### 5.2 표시 규칙

| 대상 | 표시 |
| --- | --- |
| 아군 | 차체 사각형 + 포탑 방향 선 |
| 적 트랙(관측 중) | 실선 기호 + 불확실성 타원 + 포구 방향 선 |
| 적 트랙(놓침·예측) | 점선 기호 + 예측 위치의 불확실성 범위 |
| 위험 점수 | 칸별 점수를 색 농도로 표시하고(높을수록 진함), L1·L2·L3 구간 경계선을 겹쳐 그린다. 구간별로 켜고 끈다 |
| 근거리 유불리 | 아군·적 조준 완료 예상 시간과 유리/불리를 조작 영역에 표시한다(M01 engage\_eval) |
| 적 장전 상태 | 적 트랙 옆에 장전 중이면 남은 시간 막대와 카운트다운, 장전 완료 추정이면 빨강, 불명이면 회색으로 표시한다. 발사를 감지한 순간 짧게 강조하고, 소리 알림은 내지 않는다. 센서가 끊기면 조작 영역에 "음향 센서 끊김"을 표시한다(M01 enemy\_reload) |
| 체크포인트 | 후보·제외(흐리게)·선택(강조)을 구분하고, 후보 옆에 거리·위험도·이동소요를 표시한다 |
| 경로 / 재경로 | 현재 경로는 실선, 직전 경로는 연한 점선 |
| 통신 두절 | 조작 영역 전체를 경고색으로 바꾸고 마지막 수신 시각을 표시한다 |

### 5.3 입력

| 입력 | 방법 | 보내는 메시지 |
| --- | --- | --- |
| 사격 승인·거부 | 요청 카드의 \[승인\] \[거부\] 버튼. 카드에 남은 시간(TBD-07)을 표시한다 | M10 |
| 작전 명령 | 명령 버튼 7개(대기 연장, 목적지 변경, 위험 구역 지정, 교전 금지, 귀환, 정지, 재개). 좌표가 필요한 명령은 상황도에서 지점·영역을 고른다 | M11(`origin=fixed`) |
| 자유 문장 명령 | 입력칸에 문장을 쓰면 LLM이 만든 명령 후보가 뜨고, \[전송\]을 눌러야 나간다 | M11(`origin=llm`) |
| 모드 전환 | \[자율\] \[직접 조작\] 전환 버튼. M05 수락을 받기 전까지 "전환 중"으로 표시한다 | M12 |
| 직접 조작 | 키보드 W/S 전후, A/D 차체 회전, Q/E 포탑 회전, R/F 포각, Space 사격. 누른 동안 값 1, 떼면 0 | M13(주기 TBD-43) |

키 배치는 시뮬레이터의 키보드 조작과 같게 맞춰, 운용자가 시뮬레이터에서 익힌 조작을 그대로 쓸 수 있게 한다. 두절 중에는 승인·명령·직접 조작 입력을 막는다(SDD 5.2.3, 5.2.6).

## 6. IF-04 음향 센서 인터페이스

### 6.1 공통 사항

| 항목 | 내용 |
| --- | --- |
| 역할 | 외부 음향 센서(노트북 또는 스마트폰)가 HTTP 클라이언트, CSCI-1(C1.09)이 HTTP 서버다. |
| 주소 | IF-01 포트(5000)와 다른 포트. 포트는 설정 파일 값이다. |
| 본문 | `Content-Type: application/json`, UTF-8 |
| 시각 | 센서와 CSCI-1의 시계는 맞추지 않는다. 센서는 경과 시간과 자기 시각만 보내고, CSCI-1이 자기 단조 시계로 바꾼다(6.4). |
| 오류 응답 | HTTP 400, `{"status": "ERROR", "message": "<사유>"}` |

### 6.2 POST /acoustic/shot (S01 발사 사건)

| 키 | 형 | 의미 |
| --- | --- | --- |
| sensor\_id | string | 센서 식별자 |
| seq | int | 센서별 사건 순번. 센서가 다시 시작하면 0부터 새로 센다 |
| elapsed\_ms | float | 탐지한 소리의 시작부터 이 요청을 보내기 직전까지 걸린 시간 |
| confidence | float | 0\~1. 재생하는 포성 원본과의 정규화 상호상관 최댓값 |

**응답**: `{"status": "OK"}`

### 6.3 POST /acoustic/heartbeat (S02 센서 하트비트)

| 키 | 형 | 의미 |
| --- | --- | --- |
| sensor\_id | string | 센서 식별자 |
| seq | int | 하트비트 순번. 센서가 다시 시작하면 0부터 새로 센다 |
| t\_sensor\_ms | float | 센서의 단조 시계 값 |
| rtt\_ms | float 또는 null | 직전 하트비트의 왕복 시간. 센서가 응답의 `echo_t_sensor_ms`로 구한다. 처음에는 null |

**응답**: `{"status": "OK", "echo_t_sensor_ms": <받은 t_sensor_ms>}`. 주기는 TBD-56이다.

### 6.4 CSCI-1의 처리 규칙

- **발사 시각**: t\_shot = t\_recv − elapsed\_ms/1000 − rtt\_ms/2000. t\_recv는 S01을 받은 CSCI-1 단조 시각이고, rtt\_ms는 가장 최근 S02 값이다(없으면 0).
- **중복**: 같은 sensor\_id의 이미 처리한 seq는 버린다. seq가 직전보다 작아지면 센서 재시작으로 보고 중복 기록을 비운다.
- **낮은 신뢰도**: confidence가 TBD-55보다 낮은 S01은 C1.08에 기록만 하고 장전 추정에 넘기지 않는다.
- **끊김**: S02를 TBD-56초 이상 받지 못하면 M01 `enemy_reload.sensor_link`를 `down`으로, `state`를 `unknown`으로 둔다.

## 7. 추적성

| IRS 요구사항 | 내용 | IDD 절 | 담당 CSC(SDD) |
| --- | --- | --- | --- |
| IRS-01-001\~014 | IF-01 시뮬레이터 인터페이스 | 3.1\~3.8 | C1.01 |
| IRS-02-001\~013 | IF-02 CSCI 간 메시지 | 4.1\~4.3 | C1.07, C2.06 |
| IRS-03-001\~009 | IF-03 운용자 화면 | 5.1\~5.3 | C2.01\~C2.05 |
| IRS-04-001\~006 | IF-04 음향 센서 연동 | 6.1\~6.4 | C1.09 |

메시지별로는 IRS 3.3.1의 M01\~M07, M10\~M15가 이 문서 4.3의 같은 이름 절과 일대일로 대응한다. IRS 3.4의 영역 5개(상황도, 카메라 뷰, 터렛 뷰, 전체 뷰, 조작 영역)는 5.1 배치도의 같은 이름 영역에 대응한다. IRS 3.5.1의 S01·S02는 6.2·6.3에 대응한다.

## 8. 비고

약어와 용어는 SRS 6장, SDD 7.1, `CONTEXT.md`를 따른다. TBD-01\~20, TBD-44\~47, TBD-49\~57은 SRS, TBD-21\~26은 IRS, TBD-27\~37은 SDD에 있다. 이 문서에서 새로 생긴 항목은 아래와 같다.

| TBD | 항목 | 결정 방법 | 관련 절 |
| --- | --- | --- | --- |
| TBD-38 | 아군·적 엔드포인트 포트 번호 | **일부 해결**(2026-12-12 실측): 아군 5000 확인. 남은 것: 적 서버(5100) 동작 | 3.1 |
| TBD-39 | `/info` 응답에서 `control`을 빼도 되는지 | **해결**(2026-12-12 실측): 생략해도 됨 | 3.4 |
| TBD-40 | `/get_action`에서 회전 없음을 나타내는 값(빈 문자열, `STOP`, 키 생략 중) | **해결**(2026-12-12 실측): 키 생략, 빈 문자열, `STOP` 모두 잔류 회전 0 | 3.5 |
| TBD-41 | 보장 메시지 재전송 간격과 최대 횟수 | 설계·시험(TBD-10 결정 후 불필요할 수 있음) | 4.1 |
| TBD-42 | Grid `data` 부호화 방식(예: 칸당 1바이트 + 압축 + base64) | 설계(M01 크기 측정) | 4.2 |
| TBD-43 | 직접 조작 입력(M13) 송신 주기 | 시험(TBD-25보다 짧게) | 5.3 |
| TBD-48 | 에피소드 시작 방식(`startMode=start`로 바로 시작하고 C1.01이 관리 / `pause`로 두고 메뉴에서 수동 시작) | 팀 결정 | 3.2, 3.3 |
