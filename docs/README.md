# AI Promoter 이동(자율주행) 파트 — 인수 문서

작성일: 2026-11-11 (최종 갱신 2026-11-24)
표기: (확정) 근거 있음 / (가정) 우리가 세운 가정 / (제안) 아직 승인 전 / `[?]` 확인 필요 / (미검증) 실행해 보지 않음

## 이 폴더의 목적
자율주행을 구현하는 사람이 **LiDAR와 모터(PWM/DIR)를 어떻게 돌리는지 몰라도** 자율주행만 만들 수 있게,
하드웨어·펌웨어 쪽을 "입력/출력 약속(인터페이스)"으로 정리한 문서다.

## 한 장 요약

```
[LiDAR C1] --USB/UART--> ROS 2 (MSI) --> /scan  ─┐
                                                  ├─> SLAM Toolbox / AMCL / Nav2 ──> /cmd_vel
[엔코더 x2] -> Arduino Uno --시리얼--> 시리얼 노드 --> /odom ─┘                               │
[MDD10A] <- PWM/DIR <- Arduino Uno <--시리얼 "V v w"-- 시리얼 노드 <────────────────────────┘
```

- 자율주행 쪽이 받는 것: `/scan`(LiDAR), `/odom`(엔코더)
- 자율주행 쪽이 내보내는 것: `/cmd_vel`(선속도 m/s, 각속도 rad/s)
- 그 사이(시리얼 노드, 펌웨어, 드라이버)는 이 폴더의 문서대로 만든다.

## 문서 목록 (읽는 순서)

| 파일 | 내용 | 누가 읽나 |
|---|---|---|
| `STATUS.md` | 현재 진행 상황, 일정, 문제점, 파라미터 변경 이력 | 모두 |
| `01-hardware.md` | 확정 부품, 전기 사양, 배선, 안전 | 하드웨어 |
| `02-firmware.md` | 펌웨어 명령 형식(V/O), 파라미터, MDD10A 변경안, 테스트 순서 | 펌웨어 + 시리얼 노드 작성자 |
| `03-lidar.md` | LiDAR C1 연결·실행·확인 방법 | 하드웨어 + 자율주행 |
| `04-autonomy.md` | 자율주행 구현 순서(지도 → 위치 추정 → Nav2 → 목적지 목록), 시뮬레이션 | 자율주행 |
| `05-teleop-requirements.md` | 키보드 조종(`teleop.py`) 요구사항, 빈틈, 안전, 테스트 | 하드웨어 + 펌웨어 |
| `06-teleop-with-lidar.md` | 키보드 조종 + LiDAR 같이 쓰는 실행 절차 (ROS `teleop_twist_keyboard`) | 하드웨어 + 자율주행 |

## 같이 있는 코드 (이 폴더의 상위 `robot/`)

- `web/index.html` : **웹 텔레옵 + LiDAR 시각화** (ROS 없이, TurtleBot3 teleop 키 방식). 원격(서버 경유) / 직접(Chrome Web Serial) 둘 다. 사용법 `06-teleop-with-lidar.md` 0절 (2026-11-25, 실기 미검증)
- `robot_server.py` : **원격 조종 서버**. 로봇 노트북에서 실행, 아두이노·LiDAR 를 USB 로 열고 와이파이로 `web/index.html` 제공. 명령 0.5 s 끊기면 정지 (`rplidar_c1.py` 사용)
- `robot_base/robot_base.ino` : Arduino 펌웨어. MDD10A(PWM+DIR) 적용 완료 (2026-11-11, Uno 컴파일 확인 2026-11-24, 실기 실행 전. `02-firmware.md` 참고)
- `tests/firmware_sim.cpp` : 펌웨어를 PC 에서 모터 모델과 함께 돌리는 시뮬레이터 (`g++ -std=c++14 tests/firmware_sim.cpp -o /tmp/fwsim && /tmp/fwsim nominal|reversal|motor|enc|mirrored`). `/tmp/fwsim pty --link /tmp/vrobot` 은 **가상 아두이노** (실시간, 가상 시리얼 포트) → `python3 robot_server.py --port /tmp/vrobot --no-lidar` 로 부품 없이 웹 조종 연습
- `tests/test_server_firmware.py` : 펌웨어 시나리오 + 가상 아두이노에 서버를 붙여 조종·안전 정지·고장 표시 확인 (`python3 -m pytest tests -q`, g++ 필요)
- `teleop.py` : PC 키보드 텔레옵 (macOS/Linux). 시리얼을 직접 열어서 LiDAR/SLAM 과 같이 못 씀 → `06-teleop-with-lidar.md`
- `ros2_ws/` : ROS 2 패키지 `promoter_robot` (serial_bridge, fake_firmware, URDF, launch, 설정). 빌드·실행은 `ros2_ws/README.md`

## 지금 막혀 있는 것 (요약)
1. 부품 도착 여부 `[?]` (11/11 모두 미도착, 11/19 도착 예정이었으나 미확인) → 실기 테스트 가능 여부 불명
2. MSI의 OS와 ROS 2 배포판 미확인 → 실행 명령 확정 불가 `[?]`
3. 엔코더 펄스 수(19)와 엔코더 전원 전압 미확인 → 연결 전 데이터시트 확인 필수 `[?]`

자세한 내용은 `STATUS.md`.
