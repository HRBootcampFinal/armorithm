# ============================================================
# experiments/planning/m4/sim_rear_w.py  (실제 시뮬레이터용 우리 서버: REAR_W 만 바꿔서 sim_stage6 그대로)
#  - 실행: M4_REAR_W=4 M4_PORT=6001 M4_ENEMY_PORT=6100 python -m experiments.planning.m4.sim_rear_w A1 evade
#  - 운용 코드는 안 고침: 이 프로세스 안에서만 evade.REAR_W 를 바꿈
#  - 기록: logs/M4_rearw/sim_w<값>/ (REAR_W 0 실측 기록 logs/M4 와 섞이지 않게)
# ============================================================
import os
import runpy

from experiments.planning.m4 import sim_stage5 as s5
from tank_autonomy.decide.planning.m4 import evade as ev

ev.REAR_W = float(os.environ.get("M4_REAR_W", "4"))
s5.OUT = s5.ROOT / "logs" / "M4_rearw" / f"sim_w{os.environ.get('M4_REAR_W', '4')}"
s5.OUT.mkdir(parents=True, exist_ok=True)
print(f"[REAR_W {ev.REAR_W}] 기록 {s5.OUT}", flush=True)
runpy.run_module("experiments.planning.m4.sim_stage6", run_name="__main__", alter_sys=True)
