# ============================================================
# experiments/planning/m4/only_cp.py  (M4 회피를 정한 진지로만 가게 해서 시험. 운용 코드는 그대로)
#  - 실제 시뮬레이터용 우리 서버: python -m experiments.planning.m4.only_cp A3 1        (적 서버는 enemy_m4 그대로)
#  - 시뮬레이터 없이 먼저 확인:   python -m experiments.planning.m4.only_cp A3 1 fast
#  - evade.Evader 가 보는 진지 목록만 줄임 -> 길 찾기·추종·불리 판정·재계획은 sim_stage6 과 같음
#  - 기록은 logs/M4_cp<번호> (빠른 시험은 logs/M4_cp<번호>_fast): 보통 회피 기록 logs/M4 와 안 섞이게
# ============================================================
import logging
import sys

from experiments.planning.m4 import fast_m4_5
from experiments.planning.m4 import sim_stage5 as s5
from experiments.planning.m4 import sim_stage6 as s6


def only(cp_id):
    """s6.setup 이 만드는 Evader 의 진지 후보를 cp_id 하나로 줄임"""

    class OneCheckpoint(s6.ev.Evader):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            keep = [c for c in self.places["checkpoints"] if c["id"] == cp_id]
            if not keep:
                raise ValueError(f"진지 {cp_id}번이 없음")
            self.places = dict(self.places, checkpoints=keep)

    s6.ev.Evader = OneCheckpoint


def main(name, cp_id, fast=False):
    only(cp_id)
    out = s5.ROOT / "logs" / f"M4_cp{cp_id}{'_fast' if fast else ''}"
    out.mkdir(parents=True, exist_ok=True)
    if fast:
        _, _, r = fast_m4_5.run((name, "evade", 0.1, out))
        print(
            f"{name} 진지 {r.get('checkpoint')} {r.get('outcome')} - {r.get('reason')} "
            f"/ 쏨 {len(r.get('shots') or [])}발 맞음 {r.get('hit_s')} 차체 간격 {r['hull_gap']} m"
        )
        return
    s5.OUT, s5.Run = out, s6.Run6  # /init 이 새 Run 을 만들 때도 이 클래스를 쓰게
    s6.setup(name, "evade")
    print(f"[진지 {cp_id}번 전용: {name}] port {s5.PORT} / 기록 {out}")
    s5.app.run(host="0.0.0.0", port=s5.PORT, threaded=True)


if __name__ == "__main__":
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    main(sys.argv[1], int(sys.argv[2]), "fast" in sys.argv[3:])
