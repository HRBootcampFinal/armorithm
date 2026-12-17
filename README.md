# Armorithm

적 전차 외형 기반 사격 방향 예측과 지형을 이용한 생존 기동.
개발·시험 환경: Tank Challenge 시뮬레이터 (Windows)

## 구성

| 폴더 | 내용 |
| --- | --- |
| `common/msgs/` | 두 SW가 주고받는 메시지 정의 (IDD) |
| `common/transport/` | 통신 어댑터 (ZeroMQ) |
| `tank_autonomy/adapters/sim/` | 시뮬레이터 연동 (어댑터) |
| `tank_autonomy/sense/perception/` | ① 인지: F1 탐지 · F2 포구 방향 · F3 거리·위치 |
| `tank_autonomy/sense/tracking/` | ① 인지: F6 적 이동 추적 · 재출현 예측 |
| `tank_autonomy/decide/threat/` | ② 판단: F4 위협 판단 · F5 위험 구역·탄착 지점 |
| `tank_autonomy/decide/planning/` | ② 판단: F7 은폐·엄폐 위치 · 경로 계획 |
| `tank_autonomy/decide/behavior/` | ② 판단: 행동 선택 상태 기계 |
| `tank_autonomy/act/maneuver/` | ③ 행동: F8 전술 기동 · 선조준 |
| `tank_autonomy/safety/` | 안전 감시자: 사격 승인 확인 · 통신 두절 대응 |
| `tank_autonomy/app.py` | 파이프라인 조립 (sense → decide → act → safety) |
| `c2/ui/` | 4분할 상황 화면 |
| `c2/commands/` | 사격 승인 · 작전 명령 |
| `c2/manual_control/` | 직접 조작 |
| `c2/recorder/` | 기록·재생 |
| `c2/llm_command/` | LLM 명령 변환 |
| `config/` | 설정 파일 |
| `docs/adr/` | 설계 결정 기록 |
| `docs/meeting/` | 회의록 |

## 설치 (Windows)

```powershell
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
copy .env.example .env
```

## 설정

- 공용 설정: `config/default.yaml`
- 내 PC에서만 다른 값(IP 등): `config/default.local.yaml`을 만들어 덮어쓴다 (git 제외)

## 데이터·모델 가중치

학습 데이터와 가중치는 git에 올리지 않는다. 보관 위치: (팀 결정 후 기입)

## 설계 원칙

1. **관찰자 원칙**: 운용 중에는 시뮬레이터가 주는 적의 실제 위치·각도를 쓰지 않는다. 실제값은 학습과 평가에만 쓴다.
2. **사격 승인 필수**: 사격은 항상 지휘부 승인을 받는다. 승인 없는 사격, 통신 두절 중 사격은 0회.
