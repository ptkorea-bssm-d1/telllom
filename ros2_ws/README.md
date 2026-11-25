# ros2_ws — `promoter_robot` 패키지

`docs/04-autonomy.md`의 2~7단계를 코드로 옮긴 것. 펌웨어(`robot_base/robot_base.ino`)와 통신 규약(`V`/`O`)은 `docs/02-firmware.md`.

| 파일 | 하는 일 | 문서 단계 |
|---|---|---|
| `promoter_robot/serial_bridge.py` | `/cmd_vel` → `V v w` (20 Hz), `O L R` → `/odom` + TF `odom→base_footprint` + `/joint_states` | 2 |
| `promoter_robot/fake_firmware.py` | 부품 없이 시험용 가짜 Arduino (가상 시리얼 포트) | — |
| `urdf/robot.urdf.xacro` | 2륜 차동 + 캐스터 2, r=0.075, 15 kg, `laser` 링크 | 1, 3 |
| `launch/bringup.launch.py` | URDF(TF) + 시리얼 브리지 + LiDAR(`sllidar_node`, C1 460800) | 2, 3 |
| `launch/slam.launch.py` | SLAM Toolbox 지도 작성 | 4 |
| `launch/nav.launch.py` | 저장 지도 + AMCL + Nav2 | 5, 6 |
| `promoter_robot/save_booth.py` | 현재 위치를 `booths.yaml`에 부스 좌표로 저장 | 4절 |
| `promoter_robot/go_to_booths.py` | 부스 목록 순서대로 이동, 실패/시간초과 시 정지 | 7 |
| `config/robot.yaml` | 시리얼 브리지 파라미터 (펌웨어 상수와 같게 유지) | |
| `config/nav2_overrides.yaml`, `slam_overrides.yaml` | 배포판 기본 파라미터에 덮어쓸 값만 (아래 참고) | |

TF: `map → odom → base_footprint → base_link → {left_wheel, right_wheel, front/rear_caster, laser}`
(`docs/04-autonomy.md`의 `odom → base_link`에서 바닥 프레임 `base_footprint`가 하나 추가됨. Nav2/AMCL 기본 설정이 `base_footprint`를 쓰기 때문)

## 빌드

```bash
sudo apt install ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-navigation2 ros-$ROS_DISTRO-slam-toolbox \
     ros-$ROS_DISTRO-xacro ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-nav2-simple-commander \
     ros-$ROS_DISTRO-teleop-twist-keyboard python3-serial
cd ~/robot/ros2_ws/src && git clone https://github.com/Slamtec/sllidar_ros2.git   # LiDAR 드라이버 (docs/03-lidar.md)
cd ~/robot/ros2_ws && colcon build --symlink-install && source install/setup.bash
sudo usermod -aG dialout $USER     # 시리얼 권한 (재로그인 필요)
```

## 실행 순서

### 0) 부품 없이 시험 (지금 가능)
```bash
ros2 launch promoter_robot bringup.launch.py fake:=true use_lidar:=false
ros2 run teleop_twist_keyboard teleop_twist_keyboard        # 다른 터미널
ros2 topic echo /odom --field pose.pose.position             # 다른 터미널: 움직이면 값이 변함
```
가짜 펌웨어는 ROS 없이도 돈다: `python3 ros2_ws/src/promoter_robot/promoter_robot/fake_firmware.py` → 출력된 포트로 `python3 teleop.py <포트>`.

### 1) 실기 기본 구동 + 텔레옵 (단계 2, 3)
```bash
ros2 launch promoter_robot bringup.launch.py port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
확인: `ros2 topic hz /odom` ≈ 10 Hz, `ros2 topic hz /scan` ≈ 10 Hz, RViz(Fixed Frame `odom`)에서 스캔이 벽과 일치.

### 2) 지도 작성 (단계 4, 부스를 세운 뒤)
```bash
ros2 launch promoter_robot bringup.launch.py
ros2 launch promoter_robot slam.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # 천천히 한 바퀴
ros2 run nav2_map_server map_saver_cli -f ~/maps/gym     # gym.yaml + gym.pgm
```

### 3) 위치 추정 + Nav2 (단계 5, 6)
```bash
ros2 launch promoter_robot bringup.launch.py
ros2 launch promoter_robot nav.launch.py map:=$HOME/maps/gym.yaml rviz:=true
```
RViz: "2D Pose Estimate"로 시작 위치 → "Nav2 Goal"로 이동.

### 4) 부스 좌표 기록 + 순차 이동 (단계 7)
```bash
# 텔레옵으로 부스 앞에 세우고 방향을 맞춘 뒤 (nav.launch.py 실행 중)
ros2 run promoter_robot save_booth 1 --file ~/booths.yaml
# 이동
ros2 run promoter_robot go_to_booths --booths ~/booths.yaml --list
ros2 run promoter_robot go_to_booths --booths ~/booths.yaml 1 5 9
ros2 run promoter_robot go_to_booths --booths ~/booths.yaml --all --init 0 0 0 --timeout 90
```
실패(Nav2가 경로를 못 찾음/복구 실패)나 `--timeout` 초과 시 그 자리에서 취소·정지하고 종료 코드 1.

## Nav2/SLAM 파라미터 방식
MSI의 ROS 2 배포판이 미정이라, 파라미터 파일을 통째로 두지 않고 **설치된 배포판의 기본 파일**
(`nav2_bringup/params/nav2_params.yaml`, `slam_toolbox/config/mapper_params_online_async.yaml`)을 읽어
`config/*_overrides.yaml`에 적은 키만 바꾼다(`promoter_robot/param_patch.py`). 기본 파일에 없는 키는 무시되므로
Humble(DWB)과 Jazzy(MPPI) 속도 키를 한 파일에 같이 적어 두었다. 실행할 때 바뀐 항목이 `[promoter]` 로그로 출력된다.

## 값을 바꿀 때 같이 바꿔야 하는 곳
| 값 | 펌웨어 | `config/robot.yaml` | `urdf/robot.urdf.xacro` | `config/nav2_overrides.yaml` |
|---|---|---|---|---|
| 바퀴 간격 | `TRACK_WIDTH` | `track_width` | `track_width` | |
| 바퀴 반경 | `WHEEL_RADIUS` | `wheel_radius` | `wheel_radius` | |
| 엔코더 | `ENC_CPR`, `GEAR_RATIO` | `enc_cpr`, `gear_ratio` | | |
| 몸체 크기 | | | `body_radius` | `robot_radius` |
| LiDAR 위치 | | | `laser_x`, `laser_z`, `laser_yaw` | |

## 테스트
```bash
cd ros2_ws/src/promoter_robot && python3 -m pytest test -q      # ROS 없이 가능 (pyyaml, pytest 필요)
```
