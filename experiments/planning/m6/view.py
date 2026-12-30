# ============================================================
# 셀50-7: experiments/planning/m6/view.py  (M6 화면 프로그램)
#   python -m experiments.planning.m6.view                      -> 가장 새 판을 따라감 (진행 중이면 실시간)
#   python -m experiments.planning.m6.view view_lidar_1229_120000.jsonl   -> logs/M6/ 의 그 판 다시 보기
#   브라우저: http://127.0.0.1:5080  (포트 바꾸기: --port)
#   보통은 experiments.planning.m6.m6_run 이 켜질 때 자동으로 띄움
# ============================================================
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from experiments.planning.m6.viewer import LOG, PORT, serve  # noqa: E402

if __name__ == "__main__":
    args = sys.argv[1:]
    port = PORT
    if "--port" in args:
        i = args.index("--port")
        port = int(args[i + 1])
        del args[i : i + 2]
    fixed = None
    if args:
        fixed = Path(args[0]) if Path(args[0]).is_absolute() else LOG / args[0]
    serve(port, fixed)
