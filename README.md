# Armorithm

적 전차 외형 기반 사격 방향 예측과 지형을 이용한 생존 기동.
개발·시험 환경: Tank Challenge 시뮬레이터 (Windows)

## 구성

| 폴더 | 내용 |
| --- | --- |
| `common/msgs/` | Pydantic 메시지 정의 (전차·C2 공용) |
| `tank_autonomy/adapters/sim/` | 시뮬레이터 연동 HTTP 서버 (시뮬레이터가 호출하는 엔드포인트 10개, IDD 3장) |
| `tank_autonomy/adapters/c2_link/` | C2 WebSocket 연결 · 하트비트 · 재연결 · 두절 감지 |
| `tank_autonomy/sense/perception/` | ① 인지: F1 탐지 · F2 포구 방향 · F3 거리·위치 |
| `tank_autonomy/sense/tracking/` | ① 인지: F6 적 이동 추적 · 재출현 예측 |
| `tank_autonomy/decide/threat/` | ② 판단: F4 위협 판단 · F5 위험 구역·탄착 지점 |
| `tank_autonomy/decide/threat/far_risk_map/` | ② 판단: F5 원거리 위험도 지도. [README](tank_autonomy/decide/threat/far_risk_map/README.md) |
| `tank_autonomy/decide/planning/` | ② 판단: F7 은폐·엄폐 위치 · 경로 계획 |
| `tank_autonomy/decide/behavior/` | ② 판단: 행동 선택 상태 기계 |
| `tank_autonomy/act/maneuver/` | ③ 행동: F8 전술 기동 · 선조준 |
| `tank_autonomy/safety/` | 안전 감시자: 사격 승인 재검증 · 통신 두절 시 사격 차단 |
| `tank_autonomy/recorder/` | 전차 로컬 기록 (두절 중 기록 → 복구 후 보고) |
| `tank_autonomy/app.py` | 파이프라인 조립 (sense → decide → act → safety) |
| `c2/backend/main.py` | 지휘통제 백엔드 진입점 (FastAPI) |
| `c2/backend/api/` | REST(승인·명령) + WebSocket(전차·브라우저) |
| `c2/backend/state/` | 현재 상황 모음 (Model) |
| `c2/backend/recorder/` | 모든 메시지 → MCAP 기록 |
| `c2/backend/llm/` | 자유 문장 → 명령 변환 |
| `c2/frontend/views/` | 4분할 화면, 상황도 (View) |
| `c2/frontend/controls/` | 승인, 작전 명령, 직접 조작 (Controller) |
| `config/` | 설정 파일 |
| `docs/` | SRS·IRS·IDD·SDD 사본(원본은 Notion), 팀 규칙. 목록은 [docs/README.md](docs/README.md) |

## 설치 (Windows)

1. uv 설치 (처음 한 번)
   ```powershell
   powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"
   ```
2. PC 역할에 맞게 설치
   ```powershell
   uv sync --extra tank --extra dev   # 전차 자율 SW PC
   uv sync --extra c2 --extra dev     # 지휘통제 PC
   ```

패키지 추가·업데이트 규칙은 [docs/CONTRIBUTING.md](docs/CONTRIBUTING.md) 참고.

## 실행

```powershell
uv run python -m tank_autonomy.app          # 전차 자율 SW
uv run uvicorn c2.backend.main:app          # 지휘통제 백엔드
```

## 설정

- 공용 설정: `config/default.yaml`
- 내 PC에서만 다른 값(IP 등): `config/default.local.yaml`을 만들어 덮어쓴다 (git 제외)

## 데이터·모델 가중치

학습 데이터와 가중치는 git에 올리지 않는다. 보관 위치: (팀 결정 후 기입)

## 설계 원칙

1. **관찰자 원칙**: 운용 중에는 시뮬레이터가 주는 적의 실제 위치·각도를 쓰지 않는다. 실제값은 학습과 평가에만 쓴다.
2. **사격 승인 필수**: 사격은 항상 지휘부 승인을 받는다. 승인 없는 사격, 통신 두절 중 사격은 0회.
