# 04. 자율주행 (Nav2) — 지정한 지점까지 이동

표기: (확정) / (제안) / `[?]` / (미검증)
전제: 아래는 `/scan`(LiDAR), `/odom`(엔코더)이 **이미 나온다**고 보고 쓴다 (`02-firmware.md`, `03-lidar.md`). ROS 2 배포판 `[?]`에 따라 패키지·명령이 조금 다를 수 있다.

## 1. 한 줄 요약
"지점으로 이동"은 **지도 위 좌표 1개(x, y, 방향)를 Nav2에 보내는 것**이다. 경로 계산과 주행은 Nav2가 한다.

## 2. 인터페이스 (고정 약속)

| 방향 | 이름 | 내용 |
|---|---|---|
| 입력 | `/scan` | LiDAR |
| 입력 | `/odom`, TF `odom → base_link` | 엔코더 (시리얼 노드가 발행) |
| 출력 | `/cmd_vel` | 선속도 m/s, 각속도 rad/s → 시리얼 노드가 `V v w`로 변환 |

TF 구조: `map → odom → base_footprint → base_link → laser` (`map → odom`은 SLAM Toolbox/AMCL, `odom → base_footprint`는 시리얼 노드, 나머지는 URDF를 robot_state_publisher가 발행). `base_footprint`는 Nav2/AMCL 기본값에 맞추려고 추가한 바닥 프레임

**구현 위치: `ros2_ws/` (`ros2_ws/README.md`에 단계별 실행 명령).** 아래 표의 "코드" 열 참고.

## 3. 구현 순서와 확인 기준

| 단계 | 할 일 | 끝났다는 기준 | 코드 (2026-11-11, 실기 미검증) |
|---|---|---|---|
| 0 | 시뮬레이션 환경 (Nav2 문서의 TurtleBot3 시뮬레이션 예시) | 시뮬레이션 로봇이 RViz 클릭 지점으로 이동 | Nav2 TurtleBot3 예시 그대로 (코드 없음) |
| 1 | URDF를 차동구동으로 (r=0.075, 캐스터 2, 15 kg) — **승인 후** | RViz에 로봇 모델이 맞게 보임 | `urdf/robot.urdf.xacro` (작성됨) |
| 2 | 시리얼 노드: `/cmd_vel` → `V`, `O` → `/odom` | 키보드 텔레옵으로 움직이고 `/odom`이 변함 | `serial_bridge.py`, `bringup.launch.py` (가짜 펌웨어로 확인) |
| 3 | LiDAR `/scan`과 `base_link → laser` TF | RViz에서 스캔이 로봇 주변 벽과 일치 | `bringup.launch.py`의 `sllidar_node` + URDF `laser_joint` |
| 4 | SLAM Toolbox로 지도 작성 → 저장 (부스를 세운 뒤) | 저장한 지도 파일(`.yaml`+`.pgm`) 생성 | `slam.launch.py` + `map_saver_cli` |
| 5 | 저장 지도 + AMCL 위치 추정 | RViz에서 로봇 위치가 실제와 맞음 | `nav.launch.py` |
| 6 | Nav2: RViz "2D Goal Pose"로 이동 | 클릭한 곳으로 가서 멈춤 | `nav.launch.py rviz:=true` |
| 7 | 부스 좌표 목록 + 이동 스크립트 | 목록 순서대로 이동, 실패 시 정지 | `go_to_booths.py`, `save_booth.py`, `config/booths.yaml` |

## 4. 부스 좌표 얻기

- RViz에서 목적지를 클릭하면 터미널에 PoseStamped가 출력된다. `x`, `y`, 방향 값을 복사해 표에 적는다.
- 방향(yaw, 도)을 쿼터니언으로: z = sin(yaw/2), w = cos(yaw/2). 예) 90° → z = 0.7071, w = 0.7071 / 0° → z = 0, w = 1

| 부스 | x [m] | y [m] | 방향 [도] |
|---|---|---|---|
| 1 ~ 12 | `[?]` 체육관 지도를 만든 뒤 기록 | | |

## 5. 이동 스크립트 예시 (미검증)

→ 이 예시를 확장한 실제 스크립트: `ros2_ws/src/promoter_robot/promoter_robot/go_to_booths.py` (부스 yaml, 부스당 제한 시간, 실패 시 취소·정지). 아래는 원리 설명용.

Nav2 공식 `nav2_simple_commander`의 API(`goToPose`, `isTaskComplete`, `getResult`, `TaskResult`)를 조립한 예시. 아직 실행하지 않았다.

```python
import math, time, rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

BOOTHS = {                 # 부스: (x[m], y[m], 방향[도]) ← RViz에서 읽은 값으로 교체
    'A': (2.0, 1.0, 0),
    'B': (5.0, 3.5, 90),
}

def make_pose(nav, x, y, yaw_deg):
    yaw = math.radians(yaw_deg)
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    p.pose.orientation.z = math.sin(yaw / 2)
    p.pose.orientation.w = math.cos(yaw / 2)
    return p

rclpy.init()
nav = BasicNavigator()
nav.setInitialPose(make_pose(nav, 0.0, 0.0, 0))   # 시작 위치가 지도와 맞아야 함
nav.waitUntilNav2Active()

for name, (x, y, yaw) in BOOTHS.items():
    nav.goToPose(make_pose(nav, x, y, yaw))
    while not nav.isTaskComplete():
        time.sleep(1)
    result = nav.getResult()
    print(name, result)
    if result != TaskResult.SUCCEEDED:
        break
rclpy.shutdown()
```

## 6. 주의
- `setInitialPose`가 실제 위치와 다르면 엉뚱한 곳으로 간다.
- **"앞에 사람이 있으면 정지"는 근거를 확인하지 못했다.** Nav2는 장애물이 있으면 보통 우회·재계획한다. 무조건 멈추게 하려면 별도 설정이 필요하다 `[?]`. 이번 범위는 "막히면 실패 처리 후 정지"로 줄이는 것도 방법이다.
- Nav2 속도 제한은 텔레옵 첫 테스트 제한(0.3 m/s)을 넘지 않게 시작한다.

## 7. 11/18 보여줄 것 (제안, 결정 필요)

| 선택 | 장점 | 단점 |
|---|---|---|
| A. 시뮬레이션 지점 이동 | 부품이 없어도 가능, 가장 안전 | 실제 로봇은 아님 |
| B. 실기 구동까지 | 설득력 큼 | 모터 등 부품 도착 여부에 달림 (현재 미도착) |

부품이 11/13 전후까지 오지 않으면 A를 권장한다.

## 8. 결정이 필요한 것 `[?]`
1. MSI의 OS, ROS 2 배포판
2. 자율주행 담당자
3. ~~시리얼 노드를 직접 만들지~~ → 만들었음 (`serial_bridge.py`). 상대 담당자 확인만 남음
4. 사람 앞 정지 구현 방식, 막힘 처리(재탐색 시간·횟수)
5. 통로 폭, 부스 앞 깊이, 목적지 허용 오차 (movement-spec.md 9절)
