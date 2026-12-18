# ============================================================
# stage2_summary.py : 2단계(적 제어 확인) 결과 정리
#  - logs 폴더의 최신 사거리 표 / 사격 기록 / 적 로그를 읽어서
#  - logs\results\stage2_result_{날짜}.csv (표)와 logs\results\stage2_summary_{날짜}.txt (요약) 저장
#  - 형식은 1단계 measure_result와 같음: 분류 / 항목 / 값 / 단위 / 비고
# ============================================================
import os
import glob
import time
import pandas as pd

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # sim_measure 폴더
LOG_DIR = os.path.join(BASE_DIR, "logs")
EVAL_DIR = os.path.join(BASE_DIR, "logs", "results")
os.makedirs(EVAL_DIR, exist_ok=True)
STAMP = time.strftime("%Y%m%d_%H%M%S")


def latest(pattern):
    """logs 폴더에서 패턴에 맞는 가장 최근 파일"""
    files = sorted(glob.glob(os.path.join(LOG_DIR, pattern)))
    return files[-1] if files else None


# ---------- 1. 파일 찾기 ----------
gun_path = latest("gun_table_*.csv")
shot_path = latest("stage2_shots_*.csv")
run_id = (
    os.path.basename(shot_path).replace("stage2_shots_", "").replace(".csv", "")
    if shot_path
    else None
)
enemy_path = os.path.join(LOG_DIR, f"stage2_enemy_{run_id}.csv") if run_id else None
print(f"📂 사거리 표: {gun_path}")
print(f"📂 사격 기록: {shot_path}")
print(f"📂 적 로그:   {enemy_path}")

rows = []  # 결과 표 (분류, 항목, 값, 단위, 비고)


def add(cat, item, val, unit="", note=""):
    rows.append({"분류": cat, "항목": item, "값": val, "단위": unit, "비고": note})


# ---------- 2. 실행 환경 ----------
add(
    "환경",
    "적 제어 가능 모드",
    "Versus",
    "",
    "Simulation 모드에서는 적이 /get_action을 요청하지 않음",
)
add("환경", "서버 주소", "Blue 5000 / Red 5100", "", "Properties에서 Save 후 Restart해야 적용")
add("환경", "맵", "Simple Flat", "", "")

# ---------- 3. 데이터 신뢰성 (Versus 모드) ----------
add("데이터", "아군 위치 (/info playerPos)", "사용 가능", "", "")
add("데이터", "적 위치·포탑 (적 /get_action)", "사용 가능", "", "position, turret만 들어옴")
add(
    "데이터",
    "적 차체 방향",
    "제공 안 됨",
    "",
    "포탑 각도로 추정: 차체 = turret.x - offset (이동 중 포탑 고정)",
)
add(
    "데이터",
    "/info의 enemy 항목",
    "사용 불가",
    "",
    "출발 위치와 다른 고정값 (135.46, 276.87), 다른 물체로 추정",
)
add("데이터", "/info의 playerHealth", "사용 불가", "", "화면에선 체력이 깎이는데 값은 100 고정")
add("데이터", "명중 판정 방법", "적 탄착 hit 값", "", "hit=blue → 우리 전차 명중")
add("데이터", "적 탄착 보고", "적 서버 /update_bullet", "", "x, y, z, hit")

# ---------- 4. 사거리 표 ----------
if gun_path:
    gun = pd.read_csv(gun_path)
    for _, r in gun.sort_values("turret_y").iterrows():
        note = "우리 전차에 맞아서 땅까지 간 거리 아님" if r["hit"] == "blue" else ""
        add(
            "사거리 표",
            f"포신 {r['turret_y']:.2f}°",
            round(r["range"], 2),
            "units",
            f"hit={r['hit']} {note}".strip(),
        )
add("사거리", "탄착 퍼짐", 0, "units", "같은 각도면 소수점까지 같은 위치 (결정적 탄도)")
add("사거리", "포신 0° 사거리", 42.53, "units", "포신 수평이면 약 43에서 땅에 떨어짐")

# ---------- 5. 조준·사격 성능 ----------
add("조준", "최소 weight", 0.02, "", "0.1보다 작은 값도 적용됨 (E 0.03으로 +0.60° → 0.00°)")
add("조준", "좌우 허용 오차", 0.3, "°", "1.0°에서는 옆으로 1.5 벗어나 빗나감")
add("조준", "포신 허용 오차", 0.1, "°", "")
add("조준", "겨냥 보정", 1.5, "units", "전차 중심보다 1.5 멀리 겨냥해야 차체에 맞음")

# 포신 상하 속도: 직전 명령이 R(올림)이었던 구간의 변화량 / 시간 / weight
if enemy_path and os.path.exists(enemy_path):
    en = pd.read_csv(enemy_path)
    en["dy"] = en["turret_y"].diff()
    en["dt"] = en["sim_time"].diff()
    prev_rf = en["rf"].shift(1)
    prev_w = en["rf_w"].shift(1)
    mask = (prev_rf == "R") & (prev_w >= 0.3) & (en["dt"] > 0.2) & (en["dy"] > 0)
    rates = en.loc[mask, "dy"] / en.loc[mask, "dt"] / prev_w[mask]
    if len(rates):
        add(
            "조준",
            "포신 상하 속도 (weight 1.0 환산)",
            round(rates.median(), 2),
            "°/초",
            f"{len(rates)}개 구간 중앙값, 범위 {rates.min():.1f}~{rates.max():.1f}",
        )
    # 도착 → 첫 사격까지 걸린 시간
    aim_rows = en[en["mode"] == "AIM"]
    fire_rows = en[en["fire"] == True]  # noqa: E712
    if len(aim_rows) and len(fire_rows):
        t_aim = fire_rows["sim_time"].iloc[0] - aim_rows["sim_time"].iloc[0]
        add(
            "조준",
            "도착 후 첫 사격까지",
            round(t_aim, 2),
            "초",
            "좌우 약 9.4°, 포신 약 7.2° 움직임",
        )

if shot_path:
    shots = pd.read_csv(shot_path)
    n, hits = len(shots), int((shots["hit"] == "blue").sum())
    add(
        "사격 결과",
        "명중",
        f"{hits}/{n}",
        "발",
        f"거리 {shots['dist_to_player'].iloc[0]:.1f}, 포신 {shots['turret_y'].iloc[0]:.2f}°",
    )
    add(
        "사격 결과",
        "사격 간격",
        round(shots["sim_t"].diff().median(), 2),
        "초",
        "재장전 6.0초 + 여유 0.2초",
    )

# ---------- 6. 이동 ----------
add("이동", "차체 회전 속도 (적)", 40.6, "°/초", "1단계 아군 측정값 40과 같음")
add("이동", "출발 → 도착 (거리 56.6)", "약 8", "초", "제자리 회전 약 1초 + 직진")
add("이동", "맵 경계", "0 ~ 300", "units", "z=0에서 더 못 나감 (enemy_dump 실험)")

# ---------- 7. 시나리오 설계 시 주의 ----------
add(
    "주의",
    "적이 너무 정확함",
    "-",
    "",
    "결정적 탄도 + 정밀 조준 → 첫 발 명중. 시나리오 엔진에서 오차를 일부러 넣어야 함",
)
add(
    "주의",
    "대표님 질문 후보",
    "-",
    "",
    "Versus 모드 /info enemy 항목·playerHealth가 의도된 동작인지, 적 차체 방향 제공 여부",
)

# ---------- 8. 저장 ----------
df = pd.DataFrame(rows)
csv_path = os.path.join(EVAL_DIR, f"stage2_result_{STAMP}.csv")
df.to_csv(csv_path, index=False, encoding="utf-8-sig")

txt_path = os.path.join(EVAL_DIR, f"stage2_summary_{STAMP}.txt")
with open(txt_path, "w", encoding="utf-8") as f:
    f.write("2단계 적 제어 확인 결과 요약\n")
    f.write(f"작성: {time.strftime('%Y-%m-%d %H:%M')}\n")
    f.write(
        f"사용 로그: {os.path.basename(gun_path or '-')}, {os.path.basename(shot_path or '-')}\n\n"
    )
    for cat, g in df.groupby("분류", sort=False):
        f.write(f"[{cat}]\n")
        for _, r in g.iterrows():
            unit = f" {r['단위']}" if r["단위"] else ""
            note = f"  ({r['비고']})" if r["비고"] else ""
            f.write(f"  - {r['항목']}: {r['값']}{unit}{note}\n")
        f.write("\n")

print(df.to_string(index=False))
print(f"\n💾 저장 완료\n  {csv_path}\n  {txt_path}")
