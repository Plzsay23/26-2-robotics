# Isaac Sim Duckiebot + SO-101 통합 물류 시스템

Isaac Sim 5.1에서 Duckiebot이 카메라 영상처리로 검은 라인을 따라가 빨간 정지선에 도킹하고, SO-101이 경로점 방식으로 큐브를 적재함에 싣는 통합 미션 + 실물 SO-101 ACT 모방학습 프로젝트. 2026 로보틱스 기말 프로젝트.

시연 영상: 시뮬레이션 통합 미션 `docs/demo/sim_mission_I-01.mp4` (36 s, 1배속). 실물 ACT 장면 추가 예정

## 1. 시스템 구성

| 항목 | 내용 |
|---|---|
| 시뮬레이터 | Isaac Sim 5.1.0 standalone (Windows), `C:\isaacsim` |
| ROS 2 | Humble, Isaac Sim 내장 rclpy (Windows 네이티브, WSL 불필요). RMW `rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=0` |
| 개발 PC | Windows 11, RTX 5060 Laptop 8GB, RAM 32GB |
| 실물 장비 | SO-101 leader/follower, Jetson, 손목 카메라 1대 (Part B-2, R4) |
| SO-101 모델 | TheRobotStudio/SO-ARM100 `Simulation/SO101/so101_new_calib.urdf` → `assets/so101/so101.usd` |

모든 노드는 Isaac Sim의 python 으로 실행함 (`run.bat` 이 ROS 2 환경변수와 경로를 설정). Isaac Sim 의 cmd 실행 특성상 폴더 경로에 한글이 있으면 실패하므로 ASCII 경로(예: `C:\ysj\TA\robotics_final`)에서 실행.

WSL 의 ROS 2 와 섞어 쓰지 않은 이유: 개발 PC 의 WSL 이 mirrored 네트워크 모드라 Windows(Isaac) ↔ WSL 사이 DDS 메시지가 0건 전달됨(토픽 이름만 보임). Isaac 내장 Humble 에 rclpy, std/sensor/geometry 메시지, std_srvs, OpenCV 4.11 이 모두 있어 Windows 단독 구성으로 정리함.

## 2. 인터페이스 표

| 이름 | 종류 · 타입 | 발행자 / 서버 | 구독자 / 클라이언트 | 단위 · 의미 |
|---|---|---|---|---|
| `/duckie/cmd_vel` | topic · geometry_msgs/Twist | line_follower | duckie_sim | 고수준: linear.x [m/s], angular.z [rad/s] (양수 = 왼쪽 회전) |
| `/duckie/wheels_cmd` | topic · std_msgs/Float64MultiArray | r1_check, tools/ros2.py | duckie_sim | 저수준: [왼쪽, 오른쪽] 바퀴 각속도 [rad/s] |
| `/duckie/wheels_cmd_executed` | topic · Float64MultiArray | duckie_sim | - | 실제로 적용된 바퀴 목표 [rad/s] |
| `/duckie/camera/image_raw` | topic · sensor_msgs/Image (rgb8) | duckie_sim | line_follower, mission_manager | 전방 카메라 320x240, 15 Hz |
| `/duckie_led_control/{red,green,blue,off}` | service · std_srvs/Trigger | duckie_sim | mission_manager, tools/ros2.py | LED 색 변경 |
| `/duckie/led_state` | topic · std_msgs/String | duckie_sim | - | 현재 LED 색 |
| `/duckie/follower/enable` | topic · std_msgs/Bool | mission_manager | line_follower | 주행 시작/정지 |
| `/duckie/follower/state` | topic · std_msgs/String | line_follower | mission_manager | FOLLOW / SEARCH / ARRIVED / FAILED / IDLE |
| `/mission/arrived` | topic · std_msgs/Bool | line_follower | mission_manager | 정지선 검출 후 도킹 정지 완료 |
| `/mission/load_cmd` | topic · std_msgs/Bool | mission_manager | so101_pick_place | 적재 시작 명령 |
| `/mission/loaded` | topic · std_msgs/Bool | so101_pick_place | mission_manager | 경로점 실행 종료 (실제 적재 여부는 시험 기록으로 판정) |
| `/mission/state` | topic · std_msgs/String | mission_manager | - | 미션 상태 |
| `/so101/joint_states` | topic · sensor_msgs/JointState | duckie_sim | so101_pick_place, mission_manager | 6관절 위치 [rad], 속도 [rad/s] |
| `/so101/joint_command` | topic · sensor_msgs/JointState | so101_mode_mux | duckie_sim | 6관절 목표 위치 [rad] |
| `/so101/waypoint_cmd` | topic · JointState | so101_pick_place | so101_mode_mux | 경로점 모드 명령 |
| `/so101/teleop_cmd` | topic · JointState | so101_teleop | so101_mode_mux | 원격조작 모드 명령 |
| `/so101/set_mode/{waypoint,teleop}` | service · Trigger | so101_mode_mux | so101_teleop, 사용자 | 명령 소스 전환 |
| `/so101/mode` | topic · String | so101_mode_mux | - | 현재 모드 |
| `/so101/pick_place/start` | service · Trigger | so101_pick_place | 사용자 | 경로점 적재 수동 시작 |
| `/clock` | topic · rosgraph_msgs/Clock | duckie_sim | 모든 노드 (use_sim_time) | 시뮬레이션 시간 |
| `/sim/duckie_gt_pose`, `/sim/cube_gt_pose` | topic · Pose2D / Pose | duckie_sim | r1_check, 시험 채점 | ground truth. 평가 전용, 주행 입력으로 쓰지 않음 |

미션 신호 중복 수신·재실행 방지: mission_manager 는 상태 기계로 각 신호를 그 신호를 기다리는 상태에서만 한 번 처리함. `/mission/arrived` 는 DRIVING 에서만, `/mission/loaded` 는 LOADING 에서만 받고, 그 밖의 상태에서 온 신호는 경고 로그를 남기고 무시함(무시 횟수 누적 출력). so101_pick_place 는 실행 중(busy) 들어온 `/mission/load_cmd` 를 무시함. line_follower 는 ARRIVED 이후 `/mission/arrived` 를 다시 보내지 않음.

## 3. 디렉터리 구조

```
run.bat                      Isaac python + ROS 2 환경으로 스크립트 실행
sim/
  run_sim.py                 장면 생성 + ROS 2 인터페이스 (Duckiebot, SO-101, 큐브)
  duckiebot.py               Duckiebot 모델 (기본 도형 + 관절 + 카메라 + LED + 적재함)
  track.py                   바닥 라인, 정지선, 조명
  arm_scene.py               받침대, SO-101 참조, 큐브
  import_so101.py            SO-101 URDF → USD 변환 (1회)
ros2_ws/src/robotics_final/robotics_final/
  line_follower.py           R2 영상처리 라인 추종 + 정지선 도킹
  so101_kinematics.py        URDF 기반 FK / IK
  so101_pick_place.py        R3 경로점 Pick-and-Place (3차 다항식 보간)
  so101_mode_mux.py          R4 경로점 / 원격조작 모드 분리
  so101_teleop.py            R4 leader arm → 시뮬레이션 SO-101
  leader_udp_sender.py       R4 실물 leader arm 읽기 (LeRobot 환경에서 실행)
  mission_manager.py         R6 상태 기계
  layout.py                  적재 구역 배치 (정지 위치, 팔 위치, 큐브 위치, 도킹 허용 범위)
  r1_check.py, teleop_check.py   R1 / R4 자동 점검
tools/
  run_trial.py, scenarios.py 시험 ID 별 자동 실행 + 채점 → logs/trials/summary_*.csv
  ros2.py                    Windows 용 간이 ros2 CLI (topics, echo, hz, call, cmd_vel ...)
  kill_nodes.ps1             남은 노드·시뮬레이터 프로세스 정리
assets/so101/so101.usd       변환된 SO-101 (SO-ARM100 원본은 assets/SO-ARM100, git 제외)
```

## 4. Isaac Sim 장면 준비

장면은 USD 파일을 여는 대신 `sim/run_sim.py` 가 실행할 때마다 코드로 생성함(바닥, 라인, 정지선, Duckiebot, 받침대, SO-101, 큐브). 배치 값은 `layout.py`, `track.py` 한 곳에서만 관리.

SO-101 USD 는 처음 한 번만 변환:

```powershell
cd C:\ysj\TA\robotics_final
git clone --depth 1 --filter=blob:none --sparse https://github.com/TheRobotStudio/SO-ARM100.git assets\SO-ARM100
git -C assets\SO-ARM100 sparse-checkout set Simulation/SO101
.\run.bat sim\import_so101.py
```

시뮬레이터 실행 (GUI). 아래 절의 노드는 각각 새 PowerShell 창에서 실행:

```powershell
.\run.bat sim\run_sim.py --arm
```

| 인자 | 기본 | 뜻 |
|---|---|---|
| `--headless` | 꺼짐 | 창 없이 실행 (시험 자동화용) |
| `--arm` | 꺼짐 | 받침대·SO-101·큐브 추가 (통합 미션에 필요) |
| `--start X Y YAW_DEG` | `0.15 0 0` | Duckiebot 출발 위치·방향 |
| `--dock-bot` | 꺼짐 | Duckiebot 을 정지 위치에 미리 세워 둠 (팔만 시험) |
| `--arm-home` 6개 | 모두 0 | SO-101 초기 관절각 [rad]. 시험 시나리오는 `-1.3 -0.4 -0.2 1.4 0 0` |
| `--duration` | `0` | N 초(시뮬 시간) 뒤 종료, 0 이면 계속 |
| `--log` | 없음 | ground truth CSV 기록 경로 |
| `--snap DIR` | 없음 | 전방 카메라 + 관찰 카메라 프레임 저장 |

## 5. Part A: Duckiebot 실행

```powershell
.\run.bat -m robotics_final.line_follower
```

R1 인터페이스 점검 (LED 3색, 바퀴 개별 구동, 전진·회전·정지, 카메라 수신을 자동 판정):

```powershell
.\run.bat -m robotics_final.r1_check
```

수동 명령 예:

```powershell
.\run.bat tools\ros2.py call /duckie_led_control/green
.\run.bat tools\ros2.py wheels 4.0 0.0 1.5
.\run.bat tools\ros2.py cmd_vel 0.2 0.0 2
.\run.bat tools\ros2.py hz /duckie/camera/image_raw
```

차동구동 변환: 바퀴 반경 r = 0.0318 m, 윤거 L = 0.10 m, 왼쪽 ω_L = (v − L·ω/2)/r, 오른쪽 ω_R = (v + L·ω/2)/r [rad/s] (`sim/run_sim.py` `on_cmd_vel`).

line_follower 주요 파라미터 (`--ros-args -p 이름:=값`):

| 파라미터 | 기본 | 뜻 |
|---|---|---|
| `roi_top` | 0.55 | 화면 아래 45 % 만 라인 검출에 사용 |
| `black_v_max`, `black_s_max` | 140, 70 | HSV 에서 V, S 가 둘 다 낮은 픽셀 = 검은 라인 |
| `k_p`, `k_d` | 0.012, 0.0006 | 조향 ω = −k_p·e − k_d·de/dt, e = 라인 중심 x − 화면 중심 [px] |
| `v_nom`, `v_min`, `v_approach` | 0.18, 0.06, 0.08 | 직진 속도, 오차가 클 때 속도, 정지선이 보이면 속도 [m/s] |
| `red_s_min`, `red_v_min`, `red_col_band` | 120, 70, 0.25 | 빨간 정지선 검출. 좌우 25 % 열은 무시 (옆의 빨간 큐브 오검출 방지) |
| `stop_row_frac` | 0.80 | 빨간 픽셀 평균 행이 화면 높이의 80 % 에 오면 정지 |
| `min_line_px` | 300 | ROI 안 검은 픽셀이 이보다 적으면 라인 없음 (실제 라인은 수천 픽셀, 화면 끝에 비치는 차체는 100 미만) |
| `w_search`, `search_timeout`, `reacquire_frames` | 1.2, 6.0, 3 | 라인을 놓치면 전진 없이 제자리 회전, 3 프레임 연속 보여야 재획득, 6 초 넘게 못 찾으면 정지(FAILED) |
| `debug_dir` | 없음 | 검출 결과를 그린 프레임 저장 |

## 6. Part B-1: SO-101 시뮬레이션 실행

```powershell
.\run.bat -m robotics_final.so101_mode_mux
.\run.bat -m robotics_final.so101_pick_place
.\run.bat tools\ros2.py call /so101/pick_place/start
```

경로점(팔 베이스 좌표, TCP = 집게 사이 큐브 중심)과 IK 로 구한 관절각은 노드 시작 시 로그로 출력됨. 경로점 사이는 관절 공간 3차 다항식 q(t) = q0 + (q1 − q0)(3s² − 2s³), s = t/T 로 보간 (양 끝 속도 0).

모드 전환: `.\run.bat tools\ros2.py call /so101/set_mode/teleop` / `.../waypoint`. 활성 소스가 0.5 초 안에 명령을 보낸 적이 있으면 전환을 거부함.

원격조작 (R4). leader arm 이 연결된 PC(LeRobot 설치 환경)에서:

```powershell
python leader_udp_sender.py --port COM5 --id my_leader --host <이 PC IP>
```

이 PC 에서 (mux 는 위에서 실행 중):

```powershell
.\run.bat -m robotics_final.so101_teleop
```

변환식: 팔 관절 q = sign·radians(deg) + offset (LeRobot `use_degrees=True` 는 보정 범위 가운데가 0 이며 so101_new_calib URDF 의 0 과 같은 기준), 그리퍼 q = −0.15 + 1.35·(값/100). `sign`, `offset` 은 파라미터 `signs`, `offsets` 로 관절별 조정. 하드웨어 없이 연결만 확인할 때는 `--fake`.

## 7. Part B-2: 실물 SO-101 ACT

(실습실 장비로 진행. 보정·녹화·학습·실행 명령과 데이터셋·모델 링크 추가 예정)

## 8. 통합 미션 실행

창 5개, 이 순서로 실행:

```powershell
.\run.bat sim\run_sim.py --arm --arm-home -1.3 -0.4 -0.2 1.4 0 0
.\run.bat -m robotics_final.so101_mode_mux
.\run.bat -m robotics_final.so101_pick_place
.\run.bat -m robotics_final.line_follower --ros-args -p auto_start:=false
.\run.bat -m robotics_final.mission_manager
```

mission_manager 가 카메라·관절 상태·LED·적재 서비스가 모두 준비된 것을 확인한 뒤 주행을 시작함. 이후 사람 개입 없이 주행 → 정지 (LED green, `/mission/arrived`) → 적재 (`/mission/load_cmd` → `/mission/loaded`) → LED blue.

상태 전이:

```
WAIT_READY -> DRIVING -> ARRIVED -> LOADING -> DONE (LED blue)
DRIVING  -- 라인 6 초 이상 못 찾음 / 주행 90 초 초과 --> FAILED (정지, LED red)
LOADING  -- 적재 40 초 초과 ---------------------------> FAILED (LED red)
DRIVING 중 라인 놓침 -> line_follower 가 전진 없이 제자리 회전으로 재탐색
```

## 9. 시험 방법

시험 ID 별 초기 조건은 `tools/scenarios.py` 에 있음. 한 줄로 시뮬레이터·노드 실행, 종료, 채점, `logs/trials/summary_*.csv` 기록까지 자동 진행:

```powershell
.\run.bat tools\run_trial.py --scenario I-01 --snap
```

창을 띄워 눈으로 보려면 `--gui`, 시연 영상을 만들려면 `--record` (`logs/trials/<ID>/demo.mp4`, 1280x720, 시뮬 시간 기준 30 fps = 실제 속도. 전체 화면 + Duckiebot 카메라 + 적재 구역 화면, 적재가 시작되면 적재 구역이 큰 화면으로 전환):

```powershell
.\run.bat tools\run_trial.py --scenario I-01 --gui
.\run.bat tools\run_trial.py --scenario I-01 --record --after 4
```

| ID | 요구사항 | 초기 조건 | 기대 동작 |
|---|---|---|---|
| R1-01 | R1 | 라인 없는 바닥 | LED 3색, 바퀴 개별 구동, 전진·회전·정지, 카메라 수신 모두 PASS |
| A-01 ~ A-03 | R2 | 출발 위치·방향 3종 (라인 위, 왼쪽 5 cm +15°, 오른쪽 6 cm −20°) | 라인 이탈 없이 주행, 정지선에서 도킹 허용 범위 안 정지 |
| A-04 | R2 | 라인이 안 보이는 방향 | 전진 없이 회전 재탐색 후 주행·정지 |
| A-05 | R2 | 적재 구역(빨간 큐브) 있음 | 큐브를 정지선으로 오검출하지 않음 |
| B-01 ~ B-03 | R3 | Duckiebot 정지 위치 고정, 같은 초기 자세 | 큐브가 적재함 안에 놓이고 그리퍼를 연 뒤에도 유지 |
| T-01 | R4 | 가짜 leader 신호 | 모든 관절이 같은 방향으로 따라옴 |
| I-01 ~ I-03 | R6 | A-01 ~ A-03 과 같은 출발 조건 | 출발부터 LED blue 까지 자동 진행, 큐브 적재함 안 |
| I-04 | R6 | 라인에서 60 cm 떨어져 반대 방향 | 재탐색 실패 → 정지, LED red (실패 처리) |

도킹 허용 범위 (`layout.py`): 적재함 안쪽 7.5 × 6 cm, 큐브 2.5 cm, 여유 5 mm → 진행 방향 ±2.0 cm, 옆 방향 ±1.25 cm, 방향 ±10°. 성공 판정: 마지막 시점 큐브 중심이 Duckiebot 적재함 내부 경계 안, 적재함 바닥 위 4 cm 이내.

시험 결과 (2026-12-01, 최종 코드 기준): R1-01 10/10 PASS, A-01~A-05 모두 정지선 도킹 (정지 위치 편차 수 mm, 방향 오차 1 deg 이내), B-01~B-03 3/3 적재, T-01 6관절 모두 같은 방향 (상관 0.92 이상, 지연 60 ms 이하), I-01~I-03 3/3 미션 완료, I-04 의도한 실패 처리 (정지, LED red). 시도별 기록은 `docs/test_records.md`, 원본 로그는 `logs/trials/`.

ACT 평가 절차와 제한 시간: (Part B-2 진행 후 추가)

발표 라이브 시연용 시나리오 (`--gui` 로 실행, 진행 순서는 `docs/presentation_runbook.md`):

| ID | 내용 |
|---|---|
| DEMO-2 | Duckiebot 정지 상태 장면 + leader arm 원격조작 → 모드 전환 → 경로점 적재 |
| DEMO-4 | 통합 미션. 시뮬레이터가 준비되면 Enter 를 눌러 시작 |

문서: 보고서 초안 `docs/report_draft.md`, 발표자료 초안 `docs/slides_draft.md`, 발표 진행표 `docs/presentation_runbook.md`, 설계 메모 `docs/design_notes.md`, 시험 기록표 `docs/test_records.md` (원본 `logs/trials/summary_R*.csv`), 1분 시연 영상 `docs/demo/demo_1min.mp4` (`tools/make_demo_video.py` 로 생성)

## 10. 팀원 및 역할

(추가 예정)
