"""적 전차 서버: far 시나리오. 설정은 enemy_scenarios.py 위쪽에서 바꿉니다."""

import os
import runpy

os.environ["TANK_SCENARIO"] = "far"
runpy.run_path(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "enemy_scenarios.py"),
    run_name="__main__",
)
