"""상자 충돌체(표적판·적 전차)에 맞은 발이 모델보다 낮게 찍히는 양 확인 (2027-01-02 OB 실험).

OB 실험: 평지(Simple Flat), 아군 (150, 150), ob_plates.map으로 Target001 표적판을
북 20 m·동 30 m·서 50 m에 세우고 남쪽은 비움. 고각 -1~9° 8단계 x 4방위.
  서버: python -m experiments.ballistics.run_experiment OB --el=-1,0,1.5,3,4.5,6,7.5,9 --az 0,90,270,180 --start 150,150
  시뮬레이터: Setting > Object Edit Mode > File > Load Map > ob_plates.map
결과: 높이 차 = -1.5 x (아군 바닥 기준 높이) / 거리. 땅 착탄(평지·경사)에는 없음.
실행 (repo root): scipy가 있는 파이썬으로 `python experiments/ballistics/obstacle_check.py`
"""

import contextlib
import io
import sys

import numpy as np

sys.path.insert(0, ".")
sys.stdout.reconfigure(encoding="utf-8")


class _Quiet(io.StringIO):
    def reconfigure(self, **_):
        pass


with contextlib.redirect_stdout(_Quiet()):  # joint_fit3는 import 때 피팅 표를 찍는다
    import experiments.ballistics.joint_fit3 as J
from experiments.ballistics.fit_constants import load
from experiments.ballistics.hitbox import path


def feats(r):
    """착탄점과 같은 수평 위치의 모델 궤적 높이 대비 높이 차, 아군 바닥 기준 높이, 거리"""
    P = path(r, t_max=4.0)
    imp = r["_hit"]
    k = int(np.argmin(np.hypot(*(P[:, [0, 2]] - imp[[0, 2]]).T)))
    R = np.hypot(*(imp - r["_own"])[[0, 2]])
    return imp[1] - P[k, 1], imp[1] - r["own_y"], R


ob = J.prep([r for r in load(["OB"]) if r["obj"] != "NONE"])
groups = {
    "표적판 북 20 m": [r for r in ob if r["obj"] == "Target001_0"],
    "표적판 동 30 m": [r for r in ob if r["obj"] == "Target001_1"],
    "표적판 서 50 m": [r for r in ob if r["obj"] == "Target001_2"],
    "OB 땅 착탄": [r for r in ob if r["obj"] == "terrain"],
    "히트박스 적 전차": [r for r in J.hb if r["obj"] == "enemy"],
    "경사 E4b (땅)": J.e4b,
}
print("| 묶음 | 발 | 높이 차 평균 | 높이 1 m당 | 법칙 적용 뒤 |")
print("|---|---|---|---|---|")
for name, rows in groups.items():
    vm, h, R = np.array([feats(r) for r in rows]).T
    slope = np.polyfit(h, vm, 1)[0] if np.ptp(h) > 0.5 else float("nan")
    resid = np.abs(vm + 1.49 * h / R).mean()
    print(f"| {name} | {len(rows)} | {vm.mean():+.3f} m | {slope * 100:+.1f} cm | {resid:.3f} m |")
box = [r for k, v in groups.items() if "표적판" in k or "전차" in k for r in v]
vm, h, R = np.array([feats(r) for r in box]).T
a = np.linalg.lstsq(np.c_[h / R], vm, rcond=None)[0][0]
print(
    f"\n상자 충돌체 {len(box)}발: 높이 차 = {a:+.2f} x h/R, rms {np.sqrt(np.mean((vm - a * h / R) ** 2)):.4f} m"
)
