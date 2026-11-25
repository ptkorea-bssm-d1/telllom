# 03. LiDAR (SLAMTEC RPLIDAR C1)

표기: (확정) / (제안) / `[?]` / (미검증: 부품이 없어 실행하지 못함)

## 1. 사양 (공개 자료)

| 항목 | 값 |
|---|---|
| 측정 거리 | 흰색 물체 0.05~12 m, 검정 물체 0.05~6 m |
| 스캔 주파수 | 8~12 Hz (전형 10 Hz) |
| 각도 분해능 | 0.72° |
| 통신 | TTL UART 3.3 V, **460800 bps**, 8N1 |
| 전원 | 5 V DC (4.8~5.2 V) 별도 공급 |

UART 핀(TX/RX)은 3.3 V 신호이고, 보통 USB 어댑터 보드를 통해 PC에 연결한다. 우리가 산 구성에 **USB 어댑터가 포함되어 있는지** 도착 후 확인 `[?]`.

### 실물 확인 (2026-11-25, Mac, ROS 없이 `rplidar_c1.py`)
| 항목 | 결과 |
|---|---|
| USB 어댑터 | CP2102N (VID:PID 10C4:EA60). macOS 에서 `/dev/cu.usbserial-1120`(기본 드라이버)과 `/dev/cu.SLAB_USBtoUART`(SiLabs 드라이버) **두 이름으로 보이지만 같은 장치** (시리얼 번호 같음). 둘 다 동작. 한 번에 하나만 열 수 있다 |
| 명령 | 기본 SCAN(0xA5 0x20) + GET_HEALTH 동작, 460800 bps |
| 상태 / 회전 | 정상 / 10.1 Hz, 한 바퀴 유효 점 약 445 개, 0~360° |
| 시작 시간 | 연결부터 첫 바퀴까지 약 2.4 s (모터 회전 시작) |
| 미확인 `[?]` | 0° 가 몸체의 어느 쪽인지, 거리 정확도(줄자 비교) |

LiDAR 만 볼 때: `python3 robot_server.py` → 브라우저 `http://localhost:8000` (아두이노가 없어도 됨), 또는 `python3 rplidar_c1.py` (터미널 출력).

## 2. 드라이버: `sllidar_ros2`

SLAMTEC 공식 ROS 2 패키지로, C1을 지원 모델에 포함한다. 모델별 launch 파일과 시리얼 속도가 다르므로 **C1용 파일을 써야 한다** (A1 파일에서 이름만 바꾸면 안 된다).

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Slamtec/sllidar_ros2.git
cd ~/ros2_ws
source /opt/ros/<배포판>/setup.bash       # <배포판> = humble, jazzy 등 [?] MSI 환경 확인 필요
colcon build --symlink-install
source install/setup.bash
```

시리얼 장치 권한: 임시로 `sudo chmod 777 /dev/ttyUSB0`, 정식으로는 udev 규칙을 만든다 (패키지의 `scripts/create_udev_rules.sh`).

### 실행 (RViz로 스캔 보기)
```bash
ros2 launch sllidar_ros2 view_sllidar_c1_launch.py
```
- 기본 포트 `/dev/ttyUSB0`, 속도 460800, 프레임 이름 `laser`로 알려져 있다 (유사 launch 파일 기준, **실제 launch 파일을 열어 확인할 것** `[?]`)
- RViz 없이 드라이버만 띄우는 `sllidar_c1_launch.py`도 같은 패턴으로 있을 것으로 보이나 파일 존재는 확인하지 못했다 `[?]`

## 3. 잘 돌아가는지 확인 (도착 후)

```bash
ros2 topic list | grep scan           # /scan 이 보이는지
ros2 topic hz /scan                   # 약 10 Hz 나오는지
ros2 topic echo /scan --once          # ranges 값이 들어오는지
```
- `/scan` 은 `sensor_msgs/LaserScan`
- RViz에서 Fixed Frame을 `laser`로, LaserScan 표시를 추가하면 점들이 보인다

## 4. 로봇에 장착할 때

- **위치·높이**: LiDAR 높이에서 360°가 가려지지 않는 곳. 몸체 기둥(프레임)이 시야를 가리면 그 각도는 측정이 안 된다
- **`base_link → laser` 변환(TF)**: 로봇 중심에서 LiDAR까지의 x, y, z와 회전을 실측해 정적 TF로 발행한다 (명령 문법은 ROS 배포판마다 다르니 `ros2 run tf2_ros static_transform_publisher --help` 확인 `[?]`)
- **가려진 각도 제외**: 기둥이 보이는 각도는 필터로 제외(`laser_filters` 또는 Nav2 설정). 제외한 방향의 장애물은 감지하지 못한다. 각도는 실물을 보고 정한다 (미검증)
- 5 V 전원은 배터리에서 강압해 별도로 공급하거나 USB 전원을 쓴다 (전원 방식 `[?]`)

## 5. 자율주행 쪽에서 쓰는 방법

- 입력 토픽: `/scan`
- SLAM Toolbox(지도 작성), AMCL(위치 추정), Nav2 costmap이 이 토픽을 읽는다 (`04-autonomy.md`)

## 참고
- Slamtec/sllidar_ros2 README (지원 모델과 C1 launch 명령)
- RPLIDAR C1 사양: Waveshare 위키, youyeetoo 위키, 디바이스마트 규격
