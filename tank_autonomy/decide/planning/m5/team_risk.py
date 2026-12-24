# ============================================================
# 셀49-10: tank_autonomy/decide/planning/m5/team_risk.py  (위험감지팀 원거리 위험도 지도를 우리 경로 판단에 붙임)
#  - 사용자 (2026-12-23): "위험감지팀 모델을 무조건 써야 함 (팀 프로젝트). risk_live 의 실시간 화면·아군 이동 로직은 빼고 적용"
#                         "적 영역과 출발·도착을 계속 바꿔 가며 시험할 것"
#  - 팀 원본: 위험감지팀이 준 원거리 위험도 지도 v0.1 (안 고침)
#    복사본: 저장소 루트의 team_risk/ (git 에 없음, 환경 변수 M5_TEAM_RISK 로 위치 바꾸기)  (dashboard·relay·drive 뺌. 고친 곳은 '[경로팀 복사본]' 주석 2곳: 적 영역을 예측 모델에 넘김)
#  - 팀 모델은 원래 longdist2 + 적 영역 x 0~100, z 0~150 에 묶여 있음 -> 여기서 맵·적 영역마다 설정 파일을 만들어 씀
#      장애물: 우리 .map + 실측 크기 상자 (시뮬레이터가 보낸 상자는 시야 판정에만 씀: 팀 방식과 같음)
#      앵커(미리 계산하는 적 자리) 범위 = 적 영역을 감싼 사각형 + 15 m,  E18 예측 영역 = 그 사각형
#      미리 계산값은 team_risk/results/risk_map/cache/<맵·상자 해시>/ 에 쌓임 (처음 한 번만 오래 걸림)
#  - 팀 위험도(0~1, 칸마다) -> 우리 GunWatch 단계: T1 이상 = L1급, T2 이상 = L2급, 0 초과 = L3급
#    status NO_KNOWN_THREAT(아직 못 봄)이면 None (= 방향 모름: 고정 노출 피하는 길)
# ============================================================
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
TR = Path(os.environ.get("M5_TEAM_RISK") or ROOT / "team_risk")
GEN = TR / "config" / "generated"
if str(TR / "src") not in sys.path:
    sys.path.insert(0, str(TR / "src"))

T1 = 0.6  # 이 이상 = L1급. 실측 분포 (2026-12-23, c1): 포신 ±10° 칸 0.68~0.95, 옆(60~120°) 0.3~0.44, 뒤 0.18~0.26
T2 = 0.35  # 이 이상 = L2급 (포탑을 조금만 돌리면 닿는 옆쪽)
T3 = 0.01  # 이 이상 = L3급 (그 아래는 아주 작은 값이라 안전으로 봄: 터미널에 0.00 인데 L3 로 찍히던 것)
MARGIN_M = (
    15.0  # 앵커 범위 = 적 영역 사각형 + 이만큼 (팀 설정과 같은 근거: E18 관측 거부 기준 15 m)
)
AREA_CODE = 4


def area_rect(world):
    """tank_autonomy/decide/planning/m5/world 의 적 영역 -> (x_min, x_max, z_min, z_max)"""
    if getattr(world, "AREA_R", None) and getattr(world, "AREA_C", None):
        (cx, cz), r = world.AREA_C, world.AREA_R
        return (cx - r, cx + r, cz - r, cz + r)
    xs, zs = zip(*world.AREA_POLY)
    return (min(xs), max(xs), min(zs), max(zs))


def make_config(map_name, rect):
    """맵·적 영역 -> 팀 위험도 설정 파일 경로 (team_risk/config/generated/)"""
    from tank_autonomy.decide.planning.m5 import prefabs as pf
    from tank_autonomy.decide.planning.m5.sight import load_objects

    GEN.mkdir(parents=True, exist_ok=True)
    cap = GEN / f"{map_name}_obstacles.jsonl"
    obs = []
    for o in load_objects(map_name):
        b = pf.box(o)
        obs.append(
            {
                "x_min": round(b.x_min, 3),
                "x_max": round(b.x_max, 3),
                "z_min": round(b.z_min, 3),
                "z_max": round(b.z_max, 3),
            }
        )
    cap.write_text(
        json.dumps({"path": "/update_obstacle", "body": {"obstacles": obs}}) + "\n",
        encoding="utf-8",
    )
    base = json.loads((TR / "config" / "risk_map_v0.1.json").read_text(encoding="utf-8"))
    base["map"].update(
        name=map_name,
        file=str(ROOT / "data" / "maps" / f"{map_name}.map"),
        obstacle_capture=str(cap),
        _basis=f"[경로팀 복사본] {map_name}.map + 우리 실측 크기 상자 {len(obs)}개 (tank_autonomy/decide/planning/m5/team_risk.make_config)",
    )
    x0, x1, z0, z1 = rect
    base["anchors"].update(
        x_min=max(-15.0, x0 - MARGIN_M),
        x_max=min(315.0, x1 + MARGIN_M),
        z_min=max(-15.0, z0 - MARGIN_M),
        z_max=min(315.0, z1 + MARGIN_M),
    )
    base["e18"]["area"] = [x0, x1, z0, z1]
    tag = f"{map_name}_{int(x0)}_{int(x1)}_{int(z0)}_{int(z1)}"
    path = GEN / f"{tag}.json"
    path.write_text(json.dumps(base, ensure_ascii=False, indent=1), encoding="utf-8")
    return path


def build_cache(cfg_path, workers=None):
    """앵커 미리 계산 (팀 스크립트 그대로). 이미 있는 앵커는 건너뜀"""
    workers = workers or max(1, (os.cpu_count() or 2) - 2)
    return subprocess.run(  # noqa: PLW1510
        [
            sys.executable,
            str(TR / "scripts" / "build_risk_map_cache.py"),
            "--config",
            str(cfg_path),
            "--workers",
            str(workers),
        ],
        cwd=str(TR),
    ).returncode


def missing_anchors(cfg_path):
    from risk_map import config
    from risk_map.context import build_context
    from risk_map.zone_cache import AnchorCache

    rm = config.load(str(cfg_path))
    c = AnchorCache(build_context(rm), rm)
    a = c.all_anchors()
    return sum(1 for x in a if not os.path.exists(c.path(*x))), len(a)


class TeamRisk:
    """팀 LiveSession (가상 인식 -> E18 예측 -> 위험도 지도) 을 따로 된 프로세스(tank_autonomy/decide/planning/m5/team_worker)에서 돌림.
    셀49-12: 같은 프로세스에서 돌리면 파이썬 GIL 때문에 우리 서버 응답이 1~1.8초 밀림 (실제 10:50 실행: 바위·집에 박힘)"""

    DROP = (
        "lidarPoints",
        "lidarOrigin",
        "lidarRotation",
        "stereoCameraLeftPos",
        "stereoCameraLeftRot",
        "stereoCameraRightPos",
        "stereoCameraRightRot",
        "turretCameraPos",
    )  # 팀 계산에 안 쓰는 큰 값 (보내는 시간 줄임)

    def __init__(self, map_name, rect, area_mask, hfov=None):
        import threading

        from risk_live.sight import DEFAULT_HFOV_DEG
        from risk_map import export as EX

        self.EX = EX
        self.cfg_path = make_config(map_name, rect)
        self.hfov = hfov or DEFAULT_HFOV_DEG
        env = dict(os.environ, PYTHONIOENCODING="utf-8")
        self.proc = subprocess.Popen(
            [
                sys.executable,
                "-u",
                "-m",
                "tank_autonomy.decide.planning.m5.team_worker",
                str(self.cfg_path),
                str(self.hfov),
            ],
            cwd=str(ROOT),
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            env=env,
            text=True,
            encoding="utf-8",
            bufsize=1,
        )
        self.wlock = threading.Lock()
        self.latest_msg, self.result = None, None
        self.ready = threading.Event()
        threading.Thread(target=self._reader, daemon=True, name="team-risk-reader").start()
        self.ready.wait(60)
        self.area_mask = area_mask
        self._seq, self._last = None, None

    def _reader(self):
        for line in self.proc.stdout:
            try:
                m = json.loads(line)
            except ValueError:
                continue
            if m.get("ready"):
                self.ready.set()
                continue
            self.latest_msg, self.result = m["msg"], m["res"]

    def _send(self, obj):
        if self.proc.poll() is not None:
            return
        try:
            with self.wlock:
                self.proc.stdin.write(json.dumps(obj, ensure_ascii=False) + "\n")
                self.proc.stdin.flush()
        except (BrokenPipeError, OSError, ValueError):
            pass

    # ---- 시뮬레이터에서 받은 것 그대로 넘김
    def obstacles(self, body):
        self._send({"k": "obstacles", "b": body})

    def init(self):
        self._send({"k": "init"})

    def info(self, body):
        self._send({"k": "info", "b": {k: v for k, v in body.items() if k not in self.DROP}})

    def action(self, side, body):
        self._send({"k": "action", "side": side, "b": body})

    def hull(self, deg):
        self._send({"k": "hull", "deg": deg})

    def stop(self):
        self._send({"k": "stop"})
        try:
            self.proc.wait(5)
        except subprocess.TimeoutExpired:
            self.proc.kill()

    # ---- 경로팀 메시지 (c104.risk_map/1) 받기
    def latest(self):
        txt = self.latest_msg
        if txt is None:
            return None
        msg = json.loads(txt)
        if msg["seq"] != self._seq:
            d = self.EX.decode(msg)
            self._seq = msg["seq"]
            self._last = {
                "t": msg["t"],
                "status": msg["status"],
                "degraded": msg["degraded"],
                "basis": msg["basis"],
                "risk": d["risk"],
                "hold": d["hold"],
                "seq": msg["seq"],
            }
        return self._last

    def levels(self):
        """-> (lv [ix, iz] uint8 0~3 (+ AREA_CODE), 원본 메시지) / 아직 못 봤으면 (None, 메시지)"""
        m = self.latest()
        if m is None or m["status"] in ("NO_KNOWN_THREAT", "NO_INPUT"):
            return None, m
        R = m["risk"].T
        lv = np.where(R >= T1, 3, np.where(R >= T2, 2, np.where(R >= T3, 1, 0))).astype(np.uint8)
        lv[self.area_mask] = AREA_CODE
        return lv, m

    def note(self, us):
        """터미널 설명용: 팀 지도 상태 + 우리 칸 위험도"""
        m = self.latest()
        if m is None:
            return "팀 지도 아직 없음"
        st = {
            "OK": "관측·예측",
            "LOST_PRIOR": "완전 놓침(가능한 자리 평균)",
            "NO_KNOWN_THREAT": "아직 못 봄",
        }.get(m["status"], m["status"])
        i, j = int(min(max(us[1], 0), 299)), int(min(max(us[0], 0), 299))
        mode = m["basis"].get("muzzle_mode")
        mode = {
            "observed": "포신 관측",
            "toward_own": "포신이 우리를 향한다고 가정",
            "unknown": "포신 모름",
        }.get(mode, "-")
        return f"팀 지도 {st}, {mode}, 우리 칸 위험도 {m['risk'][i, j]:.2f}" + (
            f" ({','.join(m['degraded'])})" if m["degraded"] else ""
        )
