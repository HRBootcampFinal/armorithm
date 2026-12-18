# ============================================================
# tank_autonomy/decide/planning/common/log_utils.py
#  - logs 파일 이름 규칙: logs/M단계/날짜(일)_단계_시험이름_번호.확장자
#    예) logs/M1/12_1_장애물임의설치테스트_01.csv
#  - 같은 날 같은 시험을 다시 하면 번호가 자동으로 올라감 (덮어쓰기 방지)
# ============================================================
from datetime import datetime

from tank_autonomy.decide.planning.common.config import LOGS_DIR

STAGE_DIR_FMT = (
    "M{stage}"  # 단계 폴더 이름 규칙 (logs/M1, logs/M2 ...). 다른 이름을 쓰면 여기만 수정
)


def stage_dir(stage):
    """단계별 logs 폴더 (없으면 만듦)"""
    d = LOGS_DIR / STAGE_DIR_FMT.format(stage=stage)
    d.mkdir(parents=True, exist_ok=True)
    return d


def log_base(stage, label):
    """
    확장자 없는 기본 경로를 돌려줌 (csv, png, json이 같은 이름을 쓰도록)
    stage: 단계 번호 (1, 2, ...)
    label: 시험 이름 (예: "장애물임의설치테스트")
    """
    folder = stage_dir(stage)
    day = f"{datetime.now().day:02d}"
    prefix = f"{day}_{stage}_{label}_"
    used = []
    for f in folder.glob(prefix + "*"):
        num = f.stem[len(prefix) :]
        if num.isdigit():
            used.append(int(num))
    n = max(used, default=0) + 1
    return folder / f"{prefix}{n:02d}"


def with_ext(base, ext):
    """기본 경로에 확장자 붙이기: with_ext(base, 'csv') -> ...01.csv"""
    return base.with_name(base.name + "." + ext.lstrip("."))
