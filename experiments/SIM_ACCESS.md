# 시뮬레이터 접근·조작 절차 (Claude 세션용)

Claude가 Tank Challenge를 직접 켜고 실험 서버를 붙일 때 따르는 순서다. 여러 세션에서 시행착오를 겪으며 확인한 내용이다.

## 0. 구조

- 시뮬레이터가 HTTP **클라이언트**이고, 우리 Flask 서버(포트 5000)가 서버다. 시뮬레이터가 `/init`, `/info`, `/get_action`, `/update_bullet` 등을 호출한다.
- 포탑은 각도로 지정할 수 없다. `/get_action` 응답의 Q/E/R/F와 weight로 회전 **속도**를 준다.
- 실행 파일: `C:\Program Files (x86)\Tank Challenge\tank challenge.exe` (Unity 2023, Mono)

## 1. 시뮬레이터 설정 (레지스트리 PlayerPrefs)

Properties 패널의 드롭다운(Mode, Terrain)은 Claude가 보낸 클릭에 반응하지 않는다. 설정은 **시뮬레이터를 닫은 상태에서** 레지스트리로 바꾼다.

- 키: `HKCU\Software\BANGBAEDONG VALLEY Co.,Ltd\tank challenge`
- **Claude의 PowerShell/Bash 도구로 레지스트리를 쓰면 안 된다.** 앱 전용 가상 사본에 써져서 시뮬레이터에 반영되지 않는다(읽기도 가짜 값이 나온다). 반드시 사용자 터미널(`run_in_terminal`)에서 `reg add` / `reg query`를 쓴다.

| 값 이름 | 의미 | 실험용 값 |
|---|---|---|
| `Mode_h2088772358` (DWORD) | 0 = Simulation, 1 = Versus | **0** (Versus에서는 `/get_action`이 오지 않음) |
| `TerrainIndex_h94292172` (DWORD) | 0 Forest and River(Default), 1 Country road, 2 Wilderness dry, 3 Simple Flat, 4 Flat And Hills, 5 Forest and River(No Trees), 6 City | 평지 3, 경사 4 |
| `RequestInterval_h351497259` (QWORD, double 비트) | 요청 주기 | 0.1로 써도 실측 `/get_action` 주기는 약 0.53 s였음 |

```powershell
reg add "HKCU\Software\BANGBAEDONG VALLEY Co.,Ltd\tank challenge" /v Mode_h2088772358 /t REG_DWORD /d 0 /f
reg add "HKCU\Software\BANGBAEDONG VALLEY Co.,Ltd\tank challenge" /v TerrainIndex_h94292172 /t REG_DWORD /d 3 /f
```

- `experiments/ballistics/sim_prefs.ps1`도 같은 일을 한다(원래 값을 `sim_prefs_backup.json`에 백업, `-Restore`로 복구). PowerShell 5.1은 BOM 없는 UTF-8 한글 주석을 깨뜨려 `param`이 무시되므로 파일은 **UTF-8 BOM**으로 저장한다. Set-ItemProperty는 `-Name`/`-Value`를 이름으로 준다.
- 원래 값(2026-12-29 기준): Mode 1, Terrain 5, Interval 0.5.

## 2. 순서

1. **서버를 먼저 켠다** (`run_in_background`). 시뮬레이터는 켜질 때 `/init`을 한 번만 시도하고, 실패하면 다시 묻지 않는다.
2. computer-use `request_access(["Tank Challenge"])` → `open_application("Tank Challenge")` → 약 15초 기다린 뒤 화면 확인.
3. 메뉴는 Unity가 그린 UI라 백그라운드 클릭(`app_click`)이 거부된다. `request_full_control`로 전체 화면 제어를 받는다.
4. 클릭 요령:
   - 빠른 `left_click`은 무시된다. `mouse_move` → `left_mouse_down` → 0.2~0.3 s 대기 → `left_mouse_up`으로 누른다.
   - 다른 창에서 넘어온 뒤 **첫 클릭은 창 활성화로 먹힌다.** 메뉴가 안 열렸으면 같은 자리를 한 번 더 누른다.
   - 열린 메뉴는 다른 곳 클릭으로 안 닫힌다. 같은 메뉴 제목을 다시 눌러 닫는다.
5. `/init`이 안 왔으면(서버 로그에 `[init]` 없음) **Run → Restart** (메뉴 제목 약 (273,47), Restart 약 (282,111), 1456×819 좌표). Run 메뉴에 Tracking Mode·Log Mode가 체크돼 있으면 Simulation 모드다.
6. 시작되면 화면 상단 `Time : x s`가 올라간다. `release_full_control`로 화면을 돌려준다.
7. 서버를 바꿔 다시 켤 때는 Restart 없이 붙을 수 있게 서버가 `/init` 없이도 `/info`가 오면 진행하도록 만든다(`run_experiment.py`의 `[attach]`).

## 3. 확인 방법

- 시뮬레이터 로그: `%USERPROFILE%\AppData\LocalLow\BANGBAEDONG VALLEY Co.,Ltd\tank challenge\Player.log`
  - `Mode 0: Deactivated ... 'Versus'` → Simulation 모드 정상
  - `Terrain has been changed to index N` → 지형
  - `[GET] 요청 실패 (/init)` → 서버보다 시뮬레이터가 먼저 켜짐 → Restart
- 서버 쪽: `/info`만 오고 `/get_action`이 안 오면 Versus 모드다.
- `/info`의 `playerPos`가 시작 위치와 다르게 고정돼 있으면(예: 59.35, 9, 27.23) Versus 모드 값이다.

## 4. 알려진 동작

- 결정론적: 같은 조건 사격의 탄착 x·z가 1e-5 m까지 같다.
- 재장전: 발사 1.9 s 뒤 사격은 나가지 않는다. 발사 후 6 s 기다리면 안전하다.
- 포탑: 방위 약 40°/s, 고각 위 약 6°/s, 아래 약 3.5°/s (weight 1). 최소 weight 0.1에서도 한 틱 방위 약 2° → 방위 허용오차는 1° 정도로 두고 실제 각도를 기록한다.
- 고각 한계: 차체 기준 약 −5° ~ +10°.
- 종료는 창의 X 버튼. 설정 패널 값은 실행 중에는 잠긴다.

## 5. 2026-12-30에 더 확인한 것

- **포탑 각도 정의:** `playerTurretX`는 포탑 몸체(차체와 함께 기욺)의 월드 방위, `playerTurretY`는 포신의 월드 고각이다. 차체가 기울면 포신 실제 방위가 `playerTurretX`와 최대 2° 다르다. 변환은 `experiments/ballistics/ballistics.py`의 `barrel_direction()`.
- **경사에서 쏠 때:** 고각 목표는 `reported_elevation()`으로 차체 기준 고각(-5~+10° 안)에서 만들어야 한계에 안 걸린다. 몇몇 경사 자리에서는 정지해도 차체가 ±0.5° 계속 떨린다. 자리를 몇 m 옮기면 멈춘다.
- **포탑이 목표 언저리에서 ±1° 흔들려 안 멈출 때:** 최소 회전 한 틱(약 2.1°) 때문이다. 10초 넘게 못 맞추면 허용오차를 1.6°로 넓힌다(`run_experiment.py`).
- **적 전차:** `/init`의 `rdStartX/Z` 자리에 차체 방위 180°로 선다(Simulation 모드, 움직이지 않음). 적중 1발에 체력 10(경사면은 5)이 줄고, 0이 돼도 그 자리에 남아 계속 맞는다. 적에 맞은 발의 `/update_bullet` 좌표는 충돌면 접촉점이 아니라 포탄 위치(`Bullet.OnTriggerEnter`의 `transform.position`)다. 상자 충돌체(적 전차·장애물) 명중은 모델 궤적보다 1.49 × 높이 / 거리(m)만큼 낮게 찍힌다(ballistics/ROADMAP.md 2.8절).
- **서버 재시작:** `run_experiment.py --from N`으로 N번째 발부터 이어 쏜다(`/init` 없이 `[attach]`).
- **`/init` 실패:** 서버를 먼저 켰는데도 시뮬레이터 첫 `/init`이 `Cannot connect`로 실패할 때가 있다. Run → Restart로 해결된다.

## 6. 2027-01-01에 더 확인한 것

- **`/get_action` 요청 본문:** `{"position": {x, y, z}, "turret": {"x", "y"}}`이다. `turret`은 그 틱의 포탑 각도이고 /info의 `playerTurretX`·`playerTurretY`와 정의가 같다(소수 둘째 자리). 발사 뒤 /info 값과 0.005° 안에서 맞았다. /info는 최대 0.5 s 묵은 값이니 조준·사격 판단에는 이 값을 쓴다.
- **서버 출력:** 백그라운드로 켠 Flask 서버의 `print`는 버퍼에 남아 안 보인다. `python -u`로 켠다.
- **`playerSpeed`:** 재시작 직후 첫 /info에서 293 m/s처럼 튈 수 있다.
