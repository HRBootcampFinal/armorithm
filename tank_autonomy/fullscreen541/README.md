# 전체 화면 수동 기록

Windows의 기존 프로젝트에서 tank_server 아래에 fullscreen541 폴더를 둡니다. Flask 및 기존 enemy_scenarios.py와 맵이 필요합니다. 기존 서버를 종료하고 myproject 환경의 tank_server에서 아래 중 하나를 실행합니다.

- python fullscreen541/server_close_noaim.py
- python fullscreen541/server_close_aim.py

Simulation, 5000, 0.5초, Use Enemy Server ON, Enemy Request Port 5100, Tracking OFF, Enemy Tracking ON, Log ON. 저장 후 전체 화면으로 새 에피소드를 시작하세요.

- 낮은 음에서 높은 음으로 두 번 울리면 연결 완료입니다. F8 없이 Space를 사용하세요.
- 높은 음 한 번은 입력 표시입니다. 중간 음 한 번은 결과 연결 후보입니다.
- 낮은 음 두 번은 중복 입력, 관측 지연, 미연결 또는 수신 시간 초과 등 확인이 필요한 상황입니다. 마지막 입력 후 6초 동안 기다렸다가 다시 시도하세요.
- 창 전환 또는 관측 중단 시 낮은 음 한 번이 납니다. 연결이 복구되면 상승음이 납니다.

자동 연결은 127.0.0.1:5000/info로 요청을 보낸 Windows 프로세스가 전면 창을 소유할 때 작동합니다. 첫 관측 후 5초가 지나도 연결음이 없으면 시뮬레이터 창을 활성화하고 F8을 한 번 누르세요. 해당 프로그램을 직접 지정합니다. 다시 누르면 자동 모드로 돌아갑니다. 같은 프로그램의 메뉴에서 누른 Space도 표시될 수 있습니다. 게임의 입력 자체는 변경하지 않습니다. 길게 누르면 한 번만 기록합니다. 6초 안에 결과를 받기 전에 다시 입력하면 중복으로 보류합니다.

결과가 도착한 다음 터미널에서 Ctrl+C를 누르세요. 종료 시 검토표 생성이 성공하면 fullscreen541/latest.txt 및 sim5000/logs/이번실행/capture_summary.txt에 요약이 저장됩니다. review.csv를 Excel에서 열어 두지 마세요. 80m 이상 150m 미만의 유효 관측만 검토표에 들어갑니다. 음은 결과 후보를 알리며 MARK 채택이나 발사자 확인을 보장하지 않습니다. 다른 주체의 결과도 섞일 수 있습니다. 기존 PROXY는 그대로 남습니다.

프로그램이 종료된 뒤 fullscreen541/review.csv에서 이번 실행을 확인하세요. 이전 space541 검토표가 있다면 최초에 일치하는 승인을 가져옵니다. 기존 studio541과 space541 폴더를 수정하지 않습니다. 자동 음성 안내가 아니라 Windows 신호음을 사용하므로 소리 출력 장치, 음량을 확인하세요.
