# 팀 규칙

## 패키지 관리 (uv)

- 추가: `uv add <패키지> --optional tank` (c2, dev도 같은 방식). 모든 PC 공통이면 `--optional` 없이.
- 삭제: `uv remove <패키지>`
- `uv.lock`은 직접 고치지 않는다. `pyproject.toml`과 함께 커밋한다.
- 다른 사람이 패키지를 바꿨으면 pull 후 `uv sync`를 다시 실행한다.
- `uv.lock`이 병합 중 충돌하면: `pyproject.toml` 충돌만 해결하고 `uv lock`으로 다시 만든다.
- 버전 업데이트는 팀에 알리고 `uv lock --upgrade-package <패키지>`로 하나씩 한다.

## 브랜치·커밋·PR

(팀 결정 후 기입)
