# 이동 표적 예측 사격

| 실행 | 내용 |
|---|---|
| `python shot_test.py [wild] [seed]` | 우리 전차는 언덕에서 정지 사격, 적 전차는 왕복 (wild = 랜덤 기동) |
| `python roam_fight.py [seed]` | 두 전차가 랜덤 주행, 적이 보이면 정지 후 예측 사격 |

- 포트: 5000 = 우리(사격), 5100 = 적(표적)
- 시뮬레이터: Mode = Versus -> Load Map(`data/arena.map`) -> Start
- 기록: `logs/*.csv`
- 설치: `pip install -r requirements.txt`

| 폴더 | 내용 |
|---|---|
| `aim/` | 예측 조준(`lead.py`), 포탄 모델(`ballistics.py`), 지형(`terrain.py`) |
| `nav/` | 경로 탐색과 주행 (roam_fight 에서 사용) |
| `data/` | 지형 DEM, 포탄 실측값, 맵 |

가정: 쏘는 전차는 정지, 적 위치는 시뮬레이터의 정답 값.
