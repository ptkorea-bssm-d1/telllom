# 06. 키보드 조종 + LiDAR 같이 쓰기 (실행 절차)

작성일: 2026-11-24
표기: (확정) 파일에서 확인 / (가정) / (제안) / `[?]` 확인 필요 / (미검증) 실행해 보지 않음

## 0. 웹페이지로 하기 (ROS 없이, 2026-11-25 추가, 지금 쓰는 방법)
같은 `web/index.html` 을 두 방식으로 쓴다.
- **0-2 원격 (와이파이, 실제 운용)**: 로봇에 실은 노트북이 `robot_server.py` 를 실행 → 손에 든 Mac·휴대폰 브라우저로 조종
- **0-1 직접 (USB 케이블)**: 아두이노·LiDAR 를 꽂은 컴퓨터의 Chrome 이 Web Serial 로 직접 연다 (시험용)

### 0-2. 원격 조종 (로봇 노트북 + 와이파이)
```
[로봇] 노트북 ─USB─ 아두이노 → MDD10A → 모터        robot_server.py (http://노트북IP:8000)
           └─USB─ LiDAR C1                                  ▲ 와이파이
[손]   Mac·휴대폰 브라우저 ── "조종하기" → 0.1 s 마다 명령 / LiDAR·엔코더 표시 ──┘
```
1. 로봇 노트북: `pip install pyserial` → 이 폴더에서 `python3 robot_server.py` (포트는 자동 탐색. 여러 개면 `--port COM3 --lidar COM4` / Linux `--port /dev/ttyACM0 --lidar /dev/ttyUSB0`)
2. 서버가 출력한 `http://<노트북 IP>:8000` 을 Mac·휴대폰 브라우저로 연다 (Safari 도 됨. Web Serial 불필요)
3. **조종하기** → 키 또는 화면 버튼(휴대폰은 누르고 있으면 반복)
- 정지 3겹: ① 조종 브라우저 명령이 **0.5 s 끊기면 서버가 정지**, 그 뒤 0 명령을 받기 전까지 출발 안 함 (와이파이 끊김·브라우저 닫힘·늦게 도착한 옛 명령) ② 서버가 죽거나 USB 가 빠지면 펌웨어 500 ms 정지 ③ 페이지: 통신 실패·요청이 0.5 s 넘게 안 끝남·포커스 잃음이면 목표 속도 0 (다시 연결돼도 갑자기 출발하지 않음)
- 펌웨어 고장(`E DIR L/R`, 바퀴 폭주로 정지)이면 아두이노 표시가 빨간 "펌웨어 정지"가 되고 기록에 고칠 방법이 나온다. 그동안 키는 막힌다
- 조종은 한 기기만. 다른 기기는 보기 전용, "조종권 가져오기"로 넘겨받음. 조종 기기가 5 s 응답 없으면 조종권 해제
- 노트북과 Mac·휴대폰이 **같은 와이파이**여야 한다. 학교 와이파이는 기기끼리 접속을 막는 경우가 많다 → 휴대폰 핫스팟이나 노트북 핫스팟 사용 `[?]` (현장 확인)
- 노트북 설정: 덮개를 닫아도 잠자기 안 함, Windows 는 방화벽에서 Python "개인 네트워크" 허용, Linux 는 `dialout` 그룹 (3-1절)
- 같은 망의 누구나 주소를 알면 접속할 수 있다. 발표장에서는 따로 쓰는 핫스팟 권장

확인한 것 (2026-11-25, 부품 없이, **실제 펌웨어 코드**): `tests/firmware_sim.cpp pty` (robot_base.ino 를 가상 모터와 실시간으로 돌리는 가상 아두이노) + 가짜 LiDAR + `robot_server.py` + 헤드리스 Chrome 키 입력, 36개 항목 통과
- `w`×10 → 펌웨어 명령 0.10, 두 바퀴 0.10 m/s, 앞으로 직진 / `a`×5 → 바퀴 0.025·0.175 m/s, 왼쪽(반시계)으로 회전 / `x` 후진 / 꾹 누르면 0.30 에서 멈춤
- 키 → 바퀴가 돌기 시작까지 약 1.0 s (TurtleBot 램프가 0.005 m/s 부터 0.1 s 마다 0.005 씩 + 모터 정지마찰. 0.10 m/s 도달 약 2 s, 0.30 m/s 약 6 s)
- Space·창 포커스 잃음 → 모터 PWM 0 까지 0.03~0.1 s / 서버 kill -9 → 펌웨어 0.52 s 정지 / 서버 재시작 → 페이지 자동 재연결, "조종하기" 다시 누르면 조종
- 와이파이 끊김 흉내 2가지(송신이 조용히 멈춤, 요청이 2 s 멈췄다 늦게 도착) → 서버 0.5 s 정지, **다시 연결돼도 출발 안 함** (이 시험에서 찾은 버그: 전에는 예전 속도로 다시 출발했음 → 수정)
- 배선 실수(한쪽 모터선 또는 엔코더만 반대) → 펌웨어가 멈춤, 서버 로그·웹 표시·기록 1번
- 회귀 시험: `python3 -m pytest tests -q` (24개, 펌웨어 시나리오 + 서버·펌웨어 통합 포함, 약 20 s)

이전 확인 (2026-11-25, 부품 없이): `fake_firmware.py` + 가짜 LiDAR + `robot_server.py` + 헤드리스 Chrome. 서버 경유 LiDAR 구역 거리 정답과 일치(앞 0.80/좌 1.70/우 1.30/뒤 2.30 m), 조종 시 가짜 엔코더 증가, **명령 끊김 0.5 s 안에 정지**, 조종권 넘김·거부, 범위 밖 명령 제한(0.3 m/s, 1.0 rad/s), JS 오류 0. 실물·실제 와이파이 지연은 미검증.

### 0-1. 직접 연결 (USB, Chrome Web Serial)
`web/index.html` 하나로 **키보드 텔레옵 + LiDAR 시각화**를 한다. Chrome/Edge 의 Web Serial 로 브라우저가 아두이노 포트와 LiDAR 포트를 직접 연다 (설치 없음, ROS 없음).

```
Chrome (web/index.html) --"V v w" 10 Hz--> Arduino(robot_base.ino) --> MDD10A --> 모터
                        <--"O L R"-------- Arduino (엔코더 표시)
                        <--SCAN 5바이트---- RPLIDAR C1 (USB, 460800) --> 화면에 점으로 표시
```
1. 아두이노에 `robot_base.ino` 업로드 (Arduino IDE 시리얼 모니터는 닫는다. 포트를 같이 못 씀)
2. Chrome 으로 `web/index.html` 을 연다 (파일 더블클릭 또는 `python3 -m http.server 8000 -d web` → `http://localhost:8000`)
3. **아두이노 연결** → 목록에서 `usbmodem…` / **LiDAR 연결** → `CP2102 USB to UART`(또는 `usbserial…`) 선택
4. 키: TurtleBot3 `teleop_keyboard.py` 와 같음. `w`/`x` 선속도 ±0.01, `a`/`d` 각속도 ±0.1, `s`/Space/Esc 정지. 0.1 s 마다 0.005 m/s 씩 램프 (원본 `make_simple_profile`). 최대 0.30 m/s, 1.0 rad/s
- **키를 놓아도 속도가 유지된다** (TurtleBot 방식). 창 포커스를 잃거나 탭을 바꾸거나 연결이 끊기면 자동 정지. 브라우저를 닫으면 펌웨어 500 ms 타임아웃으로 정지
- 한글 입력 상태여도 동작 (물리 키 위치로 읽음)
- LiDAR: 로봇 앞 = 화면 위. 앞(±30°)·좌·우·뒤 최소 거리, 최근접 점, 0.5 m 이내 점은 빨간색. 0° 방향이 로봇 앞이 아니면 "장착 각도"로 맞춘다 (상자를 앞에 두고 최근접 각도가 0° 가 되게)
- **데모** 버튼: 부품 없이 가짜 LiDAR 바이트를 같은 파서로 넣어 화면을 시험. 키를 누르면 가짜 로봇이 움직인다

확인한 것 (2026-11-25, 헤드리스 Chrome): 데모에서 0°/±90°/180°/45° 거리가 가짜 방 실제 거리와 4 mm 이내 일치(파서·각도 변환·화면 방향), 쓰레기 바이트 뒤 재동기, 키 상수·램프·상한, 포커스 잃으면 정지, `file://` 로 열어도 Web Serial 사용 가능. **실물 아두이노·C1 연결은 미검증** (부품 미연결).

주의: 모터선 또는 엔코더 A/B 중 **한쪽만** 반대면 PI 제어가 PWM 을 255 까지 올려 바퀴가 폭주한다. 펌웨어 보호(2026-11-25)가 0.4 s 안에 멈추고 `E DIR L/R` 을 보낸다 (시뮬레이션: 최고 0.89 m/s). 그래도 첫 구동은 **바퀴를 띄우고** `w` 5번(0.05 m/s)부터, `02-firmware.md` 7절 표대로 `*_MOTOR_INVERT`/`*_ENC_INVERT` 를 맞춘다.

### 0-3. 실물로 처음 조종하는 순서 (체크리스트)
1. **펌웨어 업로드** (처음 한 번 + 수정할 때마다): Arduino IDE 로 `robot_base/robot_base.ino` → 보드 Arduino Uno → 업로드. 시리얼 모니터·`robot_server.py` 는 꺼 둔다 (같은 포트를 못 씀). 2026-11-25 에 폭주 보호가 들어갔으니 예전에 올렸으면 다시 올린다
2. **로봇 노트북 준비**: Python 3 + `pip install pyserial`, 이 폴더 복사. Windows 는 첫 실행 때 방화벽 창에서 "개인 네트워크" 허용, 와이파이(핫스팟)를 "개인"으로. Linux(Ubuntu) 는 아래. 덮개 닫아도 잠자기 안 함
   - `sudo usermod -aG dialout $USER` 후 **로그아웃·로그인** (안 하면 `Permission denied: '/dev/ttyACM0'`). 확인: `groups` 에 `dialout`
   - pyserial 은 `sudo apt install python3-serial` (Ubuntu 23.04+ 는 `pip install` 이 `externally-managed-environment` 로 거부)
   - USB 꽂은 뒤 `ls /dev/ttyACM* /dev/ttyUSB*` → 아두이노 `ttyACM0`(CH340 호환보드는 `ttyUSB`), LiDAR `ttyUSB0`. LiDAR(CP210x)·CH340 이 꽂자마자 사라지면 점자 프로그램 brltty 가 가로챈 것 (`sudo dmesg | tail` 에 `brltty`) → `sudo apt remove brltty` 후 다시 꽂기
   - 방화벽 `ufw` 를 켜 둔 경우만 `sudo ufw allow 8000/tcp`
3. **배선 확인**: MDD10A 24 V, 아두이노 GND 와 MDD10A GND 공통, 엔코더 전원·신호(핀 2·4 왼쪽, 3·7 오른쪽), LiDAR USB
4. **네트워크**: 노트북과 조종할 Mac·휴대폰을 같은 핫스팟에
5. **서버**: `python3 robot_server.py` → 출력된 `http://<IP>:8000` 을 Mac·휴대폰에서 열기 → 아두이노 "보기 전용"(초록 아님 노랑), LiDAR "수신 중" 확인. 포트를 못 찾으면 화면 표시대로 `--port`/`--lidar`
6. **바퀴 띄우고** 조종하기 → `w` 5번 → 02 7절 표대로 방향 맞추기. 다시 업로드할 때는 **서버를 Ctrl+C 로 먼저 끈다** (서버가 아두이노 포트를 잡고 있으면 업로드 실패) → 업로드 → 서버 다시 실행
7. 바닥에서 `w` 10번(0.1 m/s) 직진, `a` 5번 좌회전, Space 정지. 엔코더 "이동 거리"를 줄자와 비교 (1 m)
8. LiDAR 장착 각도: 로봇 앞에 상자 → "최근접 @ X°" 가 0° 가 되게 "장착 각도" 입력, 오른쪽 물체가 화면 오른쪽인지 (아니면 "뒤집어 장착")

## 1. 결론 (ROS 를 쓸 때)
- 키보드로 움직이면서 LiDAR 데이터도 받으려면 **ROS 쪽 `teleop_twist_keyboard`** 를 쓴다. (확정: `ros2_ws/README.md` 실행 순서 1)·2))
- 루트의 `teleop.py` 는 **LiDAR/SLAM 과 같이 못 쓴다.** 둘 다 아두이노 시리얼 포트를 직접 열기 때문이다. (확정: `teleop.py` 27줄, `serial_bridge.py` 33줄 `port`)
  - `teleop.py` 는 모터·바퀴만 확인하는 첫 시험용. 요구사항은 `05-teleop-requirements.md`.

## 2. 구성
```
teleop_twist_keyboard --/cmd_vel--> serial_bridge --"V v w"--> Arduino --> MDD10A --> 모터
                                    serial_bridge <--"O L R"-- Arduino (엔코더)  --> /odom
sllidar_node (USB, 별도 포트) -------------------------------------------------> /scan
```
- 아두이노 포트(`port`)와 LiDAR 포트(`lidar_port`)가 달라서 동시에 켜도 충돌하지 않는다. (확정: `bringup.launch.py`)

## 3. 실행 순서
### 3-1. 설치·빌드 (한 번만)
```bash
sudo apt install ros-$ROS_DISTRO-teleop-twist-keyboard python3-serial \
  ros-$ROS_DISTRO-xacro ros-$ROS_DISTRO-robot-state-publisher
cd ~/robot/ros2_ws/src && git clone https://github.com/Slamtec/sllidar_ros2.git
cd ~/robot/ros2_ws && colcon build --symlink-install && source install/setup.bash
sudo usermod -aG dialout $USER     # 재로그인 필요
```
### 3-2. 부품 없이 확인 (지금 가능)
```bash
ros2 launch promoter_robot bringup.launch.py fake:=true use_lidar:=false   # 터미널 1
ros2 run teleop_twist_keyboard teleop_twist_keyboard                       # 터미널 2
ros2 topic echo /odom --field pose.pose.position                           # 터미널 3: 키를 누르면 값이 변해야 함
```
### 3-3. 실기 (부품 연결 후)
```bash
ros2 launch promoter_robot bringup.launch.py port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
- **처음에는 바퀴를 띄워 놓고** 시험한다. (제안)
- 확인: `ros2 topic hz /odom`, `ros2 topic hz /scan` 이 둘 다 약 10 Hz. (확정: README 기대값, 실기 미검증)
- 포트 이름은 `ls /dev/ttyACM* /dev/ttyUSB*` 로 확인 `[?]` (macOS 는 `/dev/cu.usbmodem*`).
### 3-4. 지도 작성 (부스 세운 뒤)
`bringup` → `slam.launch.py` → 키보드로 천천히 한 바퀴 → `map_saver_cli` (명령은 `ros2_ws/README.md` "2) 지도 작성").

## 4. 안전 (제안)
- 속도를 낮춰서 시작: `--ros-args -p speed:=0.2 -p turn:=0.5`. **파라미터 이름은 ROS 2 README 의 Parameters 절과 대조 전 (미검증).** ROS 1 README 는 `repeat_rate` 와 `key_timeout` 을 같이 쓰라고 안내한다.
- 손을 떼도 멈추지 않을 수 있다. `k` 로 멈추거나 키보드 노드를 `Ctrl+C` 로 끈다.
- 정지 계층: ① `serial_bridge` `cmd_timeout` 0.5 s (확정: 파일) ② 펌웨어 `CMD_TIMEOUT_MS` 500 (확정: `robot_base.ino`) ③ 사람이 키/`Ctrl+C`. ①② 실기 동작은 미검증.
- `serial_bridge` 속도 제한 `max_linear 0.3`, `max_angular 2.5` (확정: 파일). 각속도 2.5 는 `v=0.3` 일 때 바퀴 한쪽 0.675 m/s 라 높다. 낮추는 안은 `05-teleop-requirements.md`, 바꾸면 `robot.yaml` 도 같이.

## 5. 아직 모르는 것 `[?]`
- 실행할 컴퓨터(Mac / MSI), OS, `ROS_DISTRO`
- 도착한 부품 (모터, 드라이버, 엔코더, 배터리, 바퀴, 프레임)
- LiDAR 가 `/dev/ttyUSB0` 로 잡히는지 (CP2102 어댑터 가정)
