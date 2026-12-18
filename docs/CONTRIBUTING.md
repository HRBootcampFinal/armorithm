# 팀 규칙

## 1. 브랜치

- `main`: 항상 실행되는 상태를 유지한다. 직접 push하지 않고 PR로만 병합한다.
- 작업 브랜치: `main`에서 만들고, 이름은 `종류/파트-내용-담당자`으로 짓는다. 이름은 이니셜로 한다

  | 종류 | 용도 | 예시 |
  | --- | --- | --- |
  | `feat` | 새 기능 | `feat/perception-yolo-detect` |
  | `fix` | 버그 수정 | `fix/c2-link-reconnect` |
  | `docs` | 문서 | `docs/readme-install` |
  | `refactor` | 동작 변화 없는 구조 개선 | `refactor/threat-zone-calc` |
  | `test` | 시험·테스트 | `test/safety-approval-timeout` |

- 브랜치는 작게, 오래 두지 않는다. 2~3일 안에 병합하는 것을 목표로 한다.
- 작업 시작 전과 PR 전에 `main`의 최신 내용을 받아 온다.

## 2. 커밋 메시지

```
[파트] 무엇을 했는지 한 줄 요약

- 필요하면 자세한 내용
```

- 파트: `perception`, `tracking`, `threat`, `planning`, `behavior`, `maneuver`, `safety`, `sim`, `c2-link`, `backend`, `frontend`, `msgs`, `config`, `docs`
- 예: `[tracking] 칼만 필터 예측 단계 구현`
- 한 커밋에는 하나의 변경만 넣는다.

## 3. PR (Pull Request)

- 제목은 커밋 메시지와 같은 형식으로 쓴다.
- 본문에 적을 것: 무엇을 바꿨는지, 왜 바꿨는지, 어떻게 확인했는지(실행 결과·스크린샷)
- 리뷰: 최소 1명이 승인해야 병합한다.
- 병합 방식: 일반 merge
- 병합한 브랜치는 삭제한다.

### 리뷰를 더 엄격하게 하는 곳

| 경로 | 규칙 | 이유 |
| --- | --- | --- |
| `tank_autonomy/safety/` | 2명 승인 + 팀장 확인 | 승인 없는 사격 0회를 지키는 마지막 관문 |
| `common/msgs/` | 2명 승인 + 변경 사실을 팀 전체에 공지 | 전차·C2 양쪽이 함께 깨질 수 있음 |
| `pyproject.toml`, `uv.lock` | 1명 승인 + 팀 공지 | 모든 팀원의 환경이 바뀜 |

## 4. 코드 스타일

- 포맷·린트: `uv run ruff format .`, `uv run ruff check .`를 PR 전에 실행한다.
- 타입 힌트를 쓴다. 모듈 사이에 주고받는 데이터는 `common/msgs/`의 Pydantic 모델을 쓴다.
- 이름: 변수·함수 `snake_case`, 클래스 `PascalCase`, 상수 `UPPER_CASE`
- 단위가 있는 값은 이름에 단위를 붙인다. 예: `distance_m`, `heading_deg`, `timeout_s`

## 5. 설계 원칙 지키기

- **관찰자 원칙**: `tank_autonomy/`는 운용 중에 시뮬레이터가 주는 적의 실제 위치·각도를 쓰지 않는다. 실제값은 학습과 평가 코드에서만 쓴다.
- **사격 승인 필수**: 사격 명령은 반드시 `safety/`를 거친다. 다른 곳에서 시뮬레이터로 사격 명령을 직접 보내지 않는다.
- 외부와 연결하는 코드는 `adapters/`에만 둔다.

## 6. 설정·비밀 정보·데이터

- 공용 설정은 `config/default.yaml`에 둔다. 내 PC에서만 다른 값은 `config/default.local.yaml`에 둔다(git 제외).
- API 키는 `.env`에만 두고, 절대 커밋하지 않는다.
- 학습 데이터, 모델 가중치, 기록 파일(`.mcap`)은 git에 올리지 않는다. 보관 위치는 README에 적는다.

## 7. 패키지 관리 (uv)

- 추가: `uv add <패키지> --optional tank` (c2, dev도 같은 방식). 모든 PC 공통이면 `--optional` 없이.
- 삭제: `uv remove <패키지>`
- `uv.lock`은 직접 고치지 않는다. `pyproject.toml`과 함께 커밋한다.
- 다른 사람이 패키지를 바꿨으면 pull 후 `uv sync`를 다시 실행한다.
- `uv.lock`이 병합 중 충돌하면: `pyproject.toml` 충돌만 해결하고 `uv lock`으로 다시 만든다.
- 버전 업데이트는 팀에 알리고 `uv lock --upgrade-package <패키지>`로 하나씩 한다.
