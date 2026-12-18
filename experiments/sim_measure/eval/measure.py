# ============================================================
# 셀1: 설정 / 측정 순서 / 공유 메모리
# ============================================================
import os
import csv
import time
import threading
from flask import Flask, request, jsonify

# ---------- 저장 경로 ----------
BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # sim_measure 폴더
LOG_DIR = os.path.join(BASE_DIR, "logs")  # 원본 로그 (CSV)
EVAL_DIR = os.path.join(BASE_DIR, "logs", "results")  # 측정 결과표, 요약
os.makedirs(LOG_DIR, exist_ok=True)
os.makedirs(EVAL_DIR, exist_ok=True)

# ---------- 측정 순서 (이름, 유지 시간[초], 명령) ----------
# 명령 형식: (moveWS, ws_weight, moveAD, ad_weight, turretQE, qe_weight, turretRF, rf_weight, fire)
STOP = ("STOP", 1.0, "", 0, "", 0, "", 0, False)
PHASES = [
    ("P00_settle", 3, STOP),  # 안정화
    ("P01_turret_E1.0", 4, ("STOP", 1.0, "", 0, "E", 1.0, "", 0, False)),  # 포탑 오른쪽 최대
    ("P02_turret_Q1.0", 4, ("STOP", 1.0, "", 0, "Q", 1.0, "", 0, False)),  # 포탑 왼쪽 최대
    ("P03_turret_E0.5", 4, ("STOP", 1.0, "", 0, "E", 0.5, "", 0, False)),  # weight 0.5
    ("P04_turret_E0.1", 4, ("STOP", 1.0, "", 0, "E", 0.1, "", 0, False)),  # weight 0.1
    ("P05_gun_R1.0", 4, ("STOP", 1.0, "", 0, "", 0, "R", 1.0, False)),  # 포신 위로 (상한)
    ("P06_gun_F1.0", 6, ("STOP", 1.0, "", 0, "", 0, "F", 1.0, False)),  # 포신 아래로 (하한)
    ("P07_body_D1.0", 4, ("STOP", 1.0, "D", 1.0, "", 0, "", 0, False)),  # 제자리 우회전
    (
        "P08_body_A1.0",
        4,
        ("STOP", 1.0, "A", 1.0, "", 0, "", 0, False),
    ),  # 제자리 좌회전 (원래 방향 복귀)
    ("P09_stop", 3, STOP),
    ("P10_move_W1.0", 12, ("W", 1.0, "", 0, "", 0, "", 0, False)),  # 전진 최대 (정지에서 출발)
    ("P11_stop", 5, STOP),  # 완전히 멈출 때까지
    ("P12_move_W0.5", 12, ("W", 0.5, "", 0, "", 0, "", 0, False)),  # 전진 절반 (정지에서 출발)
    ("P13_stop", 5, STOP),
    ("P14_move_S1.0", 10, ("S", 1.0, "", 0, "", 0, "", 0, False)),  # 후진 최대 (정지에서 출발)
    ("P15_stop", 5, STOP),
    ("P16_fire", 20, ("STOP", 1.0, "", 0, "", 0, "", 0, True)),  # 매번 사격 → 재장전, 퍼짐
    ("P17_end", 9999, STOP),  # 끝 (계속 정지)
]
MOVE_PHASES = ["P10_move_W1.0", "P12_move_W0.5", "P14_move_S1.0"]

# ---------- 공유 메모리 ----------
STATE = {
    "init_received": False,  # /init을 받은 뒤에만 측정 시작
    "start_wall": None,  # 측정 시작 시각 (첫 /get_action)
    "phase": "waiting",  # 현재 측정 단계
    "sim_time": None,  # 최신 시뮬레이터 시간
    "done_printed": False,
    "run_id": None,
    "info_log": None,
    "action_log": None,
    "bullet_log": None,
}
LOCK = threading.Lock()


def new_run():
    """새 측정을 시작할 때 로그 파일 이름을 새로 정함 (LOCK 안에서 호출)"""
    run_id = time.strftime("%Y%m%d_%H%M%S")
    STATE["run_id"] = run_id
    STATE["info_log"] = os.path.join(LOG_DIR, f"measure_info_{run_id}.csv")
    STATE["action_log"] = os.path.join(LOG_DIR, f"measure_action_{run_id}.csv")
    STATE["bullet_log"] = os.path.join(LOG_DIR, f"measure_bullet_{run_id}.csv")
    STATE["start_wall"] = None
    STATE["phase"] = "waiting"
    STATE["done_printed"] = False


def append_csv(path, row: dict):
    """딕셔너리 한 줄을 CSV에 추가 (파일이 없으면 헤더부터 작성)"""
    new_file = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new_file:
            writer.writeheader()
        writer.writerow(row)


def current_phase(elapsed):
    """시작 후 경과 시간으로 지금 몇 번째 단계인지 찾기"""
    acc = 0.0
    for name, dur, cmd in PHASES:
        if elapsed < acc + dur:
            return name, cmd
        acc += dur
    return PHASES[-1][0], PHASES[-1][2]


def to_action(cmd):
    """튜플 명령을 시뮬레이터 /get_action 응답 형식으로 변환"""
    ws, ws_w, ad, ad_w, qe, qe_w, rf, rf_w, fire = cmd
    return {
        "moveWS": {"command": ws, "weight": ws_w},
        "moveAD": {"command": ad, "weight": ad_w},
        "turretQE": {"command": qe, "weight": qe_w},
        "turretRF": {"command": rf, "weight": rf_w},
        "fire": fire,
    }


TOTAL_SEC = sum(d for n, d, c in PHASES[:-1])
print(f"✅ 셀1 완료 | 측정 시간 약 {TOTAL_SEC}초")

# ============================================================
# 셀2: 아군 서버 (포트 5000) - 측정 순서대로 자동 조종 + 기록
#  - 시뮬레이터는 반드시 Simulation 모드 (Versus 모드에서는 /get_action이 안 옴)
#  - /init을 받은 뒤에만 측정 시작. /init이 다시 오면 처음부터 다시 측정
# ============================================================
player_app = Flask("player_measure")


@player_app.route("/init", methods=["GET"])
def init():
    with LOCK:
        new_run()  # 새 로그 파일 + 측정 상태 초기화
        STATE["init_received"] = True
        run_id = STATE["run_id"]
    config = {
        "startMode": "start",
        "blStartX": 60,
        "blStartY": 10,
        "blStartZ": 27.23,  # 아군 시작 위치
        "rdStartX": 250,
        "rdStartY": 10,
        "rdStartZ": 280,  # 적 시작 위치 (직진 경로에서 멀리)
        "trackingMode": True,  # 코드로 조종
        "detectMode": False,
        "logMode": True,  # /info 받으려면 True
        "stereoCameraMode": False,
        "enemyTracking": False,
        "saveSnapshot": False,
        "saveLog": False,
        "saveLidarData": False,
        "lux": 30000,
        "destoryObstaclesOnHit": True,
    }
    print(f"🛠️ /init 전송 → 측정 준비 (run {run_id})")
    return jsonify(config)


@player_app.route("/start", methods=["GET"])
def start():
    return jsonify({"control": ""})


@player_app.route("/info", methods=["POST"])
def info():
    data = request.get_json(force=True) or {}
    with LOCK:
        if not STATE["init_received"]:  # /init 전 데이터는 버림
            return jsonify({"status": "success", "control": ""})
        STATE["sim_time"] = data.get("time")
        phase = STATE["phase"]
        path = STATE["info_log"]
    pp = data.get("playerPos") or {}
    append_csv(
        path,
        {
            "wall": time.time(),  # PC 시각 (호출 주기 계산용)
            "sim_time": data.get("time"),  # 시뮬레이터 시각 (속도 계산용)
            "phase": phase,
            "player_x": pp.get("x"),
            "player_y": pp.get("y"),
            "player_z": pp.get("z"),
            "player_speed": data.get("playerSpeed"),
            "turret_x": data.get("playerTurretX"),
            "turret_y": data.get("playerTurretY"),
            "body_x": data.get("playerBodyX"),
            "body_y": data.get("playerBodyY"),
            "body_z": data.get("playerBodyZ"),
            "player_health": data.get("playerHealth"),
        },
    )
    return jsonify({"status": "success", "control": ""})


@player_app.route("/get_action", methods=["POST"])
def get_action():
    data = request.get_json(force=True) or {}
    now = time.time()
    with LOCK:
        if not STATE["init_received"]:  # /init 전에는 정지만 (측정 안 함)
            return jsonify(to_action(STOP))
        if STATE["start_wall"] is None:  # /init 후 첫 호출 = 측정 시작
            STATE["start_wall"] = now
            print("▶️ 측정 시작")
        elapsed = now - STATE["start_wall"]
        name, cmd = current_phase(elapsed)
        if name != STATE["phase"]:
            print(f"   ▶ {name}  (경과 {elapsed:.1f}초)")
        STATE["phase"] = name
        sim_t = STATE["sim_time"]
        path = STATE["action_log"]
        if name == "P17_end" and not STATE["done_printed"]:
            STATE["done_printed"] = True
            print("✅ 측정 시퀀스 종료 → 결과 계산 시작")

    pos = data.get("position", {})
    tur = data.get("turret", {})
    append_csv(
        path,
        {
            "wall": now,
            "sim_time": sim_t,
            "phase": name,
            "pos_x": pos.get("x"),
            "pos_z": pos.get("z"),
            "turret_x": tur.get("x"),
            "turret_y": tur.get("y"),
            "fire_cmd": cmd[8],
        },
    )
    return jsonify(to_action(cmd))


@player_app.route("/update_bullet", methods=["POST"])
def update_bullet():
    data = request.get_json() or {}
    with LOCK:
        if not STATE["init_received"]:
            return jsonify({"status": "OK"})
        sim_t = STATE["sim_time"]
        phase = STATE["phase"]
        path = STATE["bullet_log"]
    append_csv(
        path,
        {
            "wall": time.time(),
            "sim_time": sim_t,
            "phase": phase,
            "x": data.get("x"),
            "y": data.get("y"),
            "z": data.get("z"),
            "hit": data.get("hit"),
        },
    )
    print(f"💥 탄착 sim_t={sim_t} X={data.get('x')} Z={data.get('z')} hit={data.get('hit')}")
    return jsonify({"status": "OK"})


# 이번 측정에 안 쓰는 endpoint (받기만)
@player_app.route("/detect", methods=["POST"])
def detect():
    return jsonify([])


@player_app.route("/stereo_image", methods=["POST"])
def stereo_image():
    return jsonify({"result": "success"})


@player_app.route("/update_obstacle", methods=["POST"])
def update_obstacle():
    return jsonify({"status": "success"})


@player_app.route("/collision", methods=["POST"])
def collision():
    return jsonify({"status": "success"})


@player_app.route("/set_destination", methods=["POST"])
def set_destination():
    return jsonify({"status": "OK"})


print("✅ 셀2 완료: 아군 측정 서버 준비")

# ============================================================
# 셀3: 적 서버는 이 파일에서 실행하지 않음
#  - 적 서버는 별도 창에서 enemy\enemy_stop.py 로 실행 (포트 5100)
# ============================================================
print("✅ 셀3 완료: 적 서버는 별도 창에서 실행 (enemy_stop.py)")


# ============================================================
# 셀4: 아군 서버(5000) 실행 → 측정이 끝날 때까지 대기
#  - 측정이 끝나면 셀5로 자동으로 넘어감
#  - 중간에 멈추려면 Ctrl+C
# ============================================================
def run_app(app, port):
    # use_reloader=False: 스레드로 서버를 돌리기 위해 필요
    app.run(host="0.0.0.0", port=port, debug=False, use_reloader=False)


threading.Thread(target=run_app, args=(player_app, 5000), daemon=True).start()
print("🚀 아군 서버 실행 중 → 시뮬레이터(Simulation 모드)에서 Restart")

try:
    while True:
        time.sleep(1)
        with LOCK:
            done = STATE["done_printed"]
        if done:
            time.sleep(3)  # 마지막 기록이 저장될 시간
            break
except KeyboardInterrupt:
    print("⏹️ 사용자가 중단함 → 지금까지 기록된 데이터로 계산")

# ============================================================
# 셀5: 측정 결과 계산 + 결과표·요약 파일 저장
# ============================================================
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

INFO_LOG, ACTION_LOG, BULLET_LOG = STATE["info_log"], STATE["action_log"], STATE["bullet_log"]
RUN_ID = STATE["run_id"]

if not INFO_LOG or not os.path.exists(INFO_LOG) or not os.path.exists(ACTION_LOG):
    raise SystemExit("⚠️ 로그 파일이 없어요. Simulation 모드에서 Restart 했는지 확인하세요.")

info = pd.read_csv(INFO_LOG)  # noqa: F811
action = pd.read_csv(ACTION_LOG)
bullet = pd.read_csv(BULLET_LOG) if os.path.exists(BULLET_LOG) else pd.DataFrame()


def unwrap_deg(values):
    """0/360 경계를 넘을 때 각도가 튀지 않게 이어 붙이기"""
    return np.degrees(np.unwrap(np.radians(np.asarray(values, dtype=float))))


def phase_df(df, phase):
    return df[df["phase"] == phase].dropna(subset=["sim_time"]).sort_values("sim_time")


def rate_in_phase(df, phase, col, skip=0.5):
    """단계 안에서 값의 초당 변화량 (시작 직후 skip초는 가속 구간이라 제외)"""
    d = phase_df(df, phase).dropna(subset=[col])
    d = d[d["sim_time"] >= d["sim_time"].min() + skip] if len(d) else d
    if len(d) < 2:
        return np.nan
    y = unwrap_deg(d[col]) if col in ("turret_x", "body_x") else d[col].astype(float).values
    return np.polyfit(d["sim_time"].astype(float).values, y, 1)[0]


def move_stats(df, phase, tail=4.0):
    """이동 단계: 최고 속도(마지막 tail초 평균), playerSpeed 평균, 90% 속도 도달 시간"""
    d = phase_df(df, phase)
    if len(d) < 3:
        return np.nan, np.nan, np.nan
    t = d["sim_time"].astype(float).values
    x, z = d["player_x"].astype(float).values, d["player_z"].astype(float).values
    inst = np.hypot(np.diff(x), np.diff(z)) / np.maximum(np.diff(t), 1e-6)  # 구간별 속도
    tail_mask = t[1:] >= t.max() - tail
    top = inst[tail_mask].mean() if tail_mask.any() else np.nan
    ps = d.loc[d["sim_time"] >= t.max() - tail, "player_speed"].astype(float).abs().mean()
    reach = np.nan
    if top and not np.isnan(top):
        idx = np.where(inst >= 0.9 * top)[0]
        if len(idx):
            reach = t[1:][idx[0]] - t.min()
    return top, ps, reach


results = []  # (분류, 항목, 값, 단위, 비고)

# 포탑 회전
for p, w in [
    ("P01_turret_E1.0", "E 1.0"),
    ("P02_turret_Q1.0", "Q 1.0"),
    ("P03_turret_E0.5", "E 0.5"),
    ("P04_turret_E0.1", "E 0.1"),
]:
    results.append(
        ("포탑", f"회전 속도 ({w})", rate_in_phase(info, p, "turret_x"), "°/초", "turret_x 변화량")
    )

# 차체 회전 + turret_x 기준 확인
for p, w in [("P07_body_D1.0", "D 1.0"), ("P08_body_A1.0", "A 1.0")]:
    b = rate_in_phase(info, p, "body_x")
    t = rate_in_phase(info, p, "turret_x")
    results.append(("차체", f"제자리 회전 속도 ({w})", b, "°/초", "body_x 변화량"))
    results.append(
        ("차체", f"같은 구간 포탑 각도 변화 ({w})", t, "°/초", "차체와 같으면 turret_x는 월드 기준")
    )

# 포신 한계
up = phase_df(info, "P05_gun_R1.0")["turret_y"].astype(float)
down = phase_df(info, "P06_gun_F1.0")["turret_y"].astype(float)
results.append(("포신", "위 한계 (최대 turret_y)", up.max() if len(up) else np.nan, "°", ""))
results.append(("포신", "아래 한계 (최소 turret_y)", down.min() if len(down) else np.nan, "°", ""))

# 이동
for p, w in [("P10_move_W1.0", "W 1.0"), ("P12_move_W0.5", "W 0.5"), ("P14_move_S1.0", "S 1.0")]:
    top, ps, reach = move_stats(info, p)
    results.append(("이동", f"최고 속도 ({w}, 위치 기준)", top, "거리/초", "마지막 4초 평균"))
    results.append(
        ("이동", f"playerSpeed 값 ({w})", ps, "시뮬레이터 단위", "HUD 속도와 같은 값으로 추정")
    )
    results.append(("이동", f"90% 속도 도달 시간 ({w})", reach, "초", "정지 상태에서 출발"))

# 속도 단위 추정: playerSpeed ÷ (거리/초)
top1, ps1, _ = move_stats(info, "P10_move_W1.0")
ratio = ps1 / top1 if top1 and not np.isnan(top1) and top1 > 0 else np.nan
results.append(
    (
        "이동",
        "playerSpeed ÷ 위치 기준 속도",
        ratio,
        "배",
        "약 3.6이면 playerSpeed 단위는 km/h (거리 단위 = m)",
    )
)

# 사격: 재장전 + 탄착 퍼짐
b = phase_df(bullet, "P16_fire") if not bullet.empty else pd.DataFrame()
if len(b) >= 2:
    gaps = b["sim_time"].diff().dropna()
    results.append(("사격", "사격 구간 탄착 수", len(b), "발", ""))
    results.append(
        (
            "사격",
            "재장전 시간 (평균)",
            gaps.mean(),
            "초",
            f"최소 {gaps.min():.2f}, 최대 {gaps.max():.2f}",
        )
    )
    results.append(
        (
            "사격",
            "탄착 퍼짐 X (표준편차)",
            b["x"].astype(float).std(),
            "거리",
            "0이면 랜덤 오차 없음",
        )
    )
    results.append(
        (
            "사격",
            "탄착 퍼짐 Z (표준편차)",
            b["z"].astype(float).std(),
            "거리",
            "0이면 랜덤 오차 없음",
        )
    )
else:
    results.append(("사격", "탄착 기록", np.nan, "", "사격 구간 탄착이 2발 미만"))


# 호출 주기
def hz(df):
    w = df["wall"].sort_values().diff().dropna()
    return 1.0 / w.mean() if len(w) else np.nan


results.append(("통신", "/get_action 호출 주기", hz(action), "회/초", ""))
results.append(("통신", "/info 호출 주기", hz(info), "회/초", ""))

res_df = pd.DataFrame(results, columns=["분류", "항목", "값", "단위", "비고"])
res_df["값"] = res_df["값"].apply(lambda v: round(float(v), 3) if pd.notna(v) else v)

# ---------- 화면 출력 ----------
print("\n📊 측정 결과")
print(res_df.to_string(index=False))

# ---------- 파일 저장 ----------
result_csv = os.path.join(EVAL_DIR, f"measure_result_{RUN_ID}.csv")
res_df.to_csv(result_csv, index=False, encoding="utf-8-sig")  # 엑셀에서 한글 깨짐 방지

summary_txt = os.path.join(EVAL_DIR, f"measure_summary_{RUN_ID}.txt")
with open(summary_txt, "w", encoding="utf-8") as f:
    f.write(f"Tank Challenge 측정 결과 요약 (run {RUN_ID})\n")
    f.write("=" * 60 + "\n\n")
    f.write("[측정 환경]\n")
    f.write("- 모드: Simulation (Versus 모드에서는 /get_action이 오지 않음)\n")
    f.write("- 지형: Simple Flat\n\n")
    f.write("[앞선 테스트로 확인된 규칙]\n")
    f.write("- 각도 단위: 도(°)\n")
    f.write("- 방향: 0° = +z 방향, 시계 방향으로 증가 (D, E 키가 각도를 키움)\n")
    f.write("- 방향 공식: 각도 = atan2(Δx, Δz)\n")
    f.write("- turret_x: 월드(지도) 기준 방위각 / turret_y: 포신 고각 (R = 위)\n\n")
    f.write("[이번 측정값]\n")
    for _, r in res_df.iterrows():
        note = f"  ({r['비고']})" if r["비고"] else ""
        f.write(f"- [{r['분류']}] {r['항목']}: {r['값']} {r['단위']}{note}\n")
    f.write("\n[원본 로그]\n")
    for p in (INFO_LOG, ACTION_LOG, BULLET_LOG):
        f.write(f"- logs/{os.path.basename(p)}\n")

print(f"\n💾 결과표 저장: {result_csv}")
print(f"💾 요약 저장: {summary_txt}")
