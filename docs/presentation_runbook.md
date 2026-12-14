# 발표·시연 진행표 (16주차, 팀당 10분)

구성: 시연 중심 발표 7분 + 질의응답 3분. 7분 넘기면 중단. 라이브 시연이 원칙, 실패하면 1분 영상과 시험 기록으로 보완 (장비 장애와 구현 실패를 구분해 말함)
슬라이드 내용·대본은 `docs/slides_draft.md`. 이 문서는 무엇을 언제 어느 창에서 실행하는지와 실패 대비
역할(예시, 팀에서 확정): 발표자 1명 (슬라이드·설명), 시뮬레이션 조작 1명 (노트북), 실물 조작 1명 (leader arm·follower·Jetson)

## 0. 전날까지

[ ] `docs/demo/demo_1min.mp4` 완성 (실물 구간 넣기: 아래 6절)
[ ] 보고서·발표자료의 기여도 값 일치 확인
[ ] 노트북에서 DEMO-2, DEMO-4 를 각 1회 리허설 (아래 명령 그대로)
[ ] 7분 리허설 2회 (시간 측정), 질의응답 표를 팀원 전원이 읽음

## 1. 발표 30분 전 (앞 팀 질의응답 시간에 장비 설치 마무리)

노트북 (전원 연결, 절전 끔, Wi-Fi 또는 Tailscale 연결 확인)
[ ] Tailscale 에서 Jetson(jetson-orin-nx-01, 100.107.235.44) 이 보이는지: `& "C:\Program Files\Tailscale\tailscale.exe" status`
[ ] PowerShell 창 4개를 미리 열고 `cd C:\ysj\TA\robotics_final` 해 둠 (창 이름: A 시뮬, B 신호, C 예비, D Jetson)
[ ] 발표자료 PDF 와 `docs\demo\demo_1min.mp4` 를 열어 둠 (실패 대비)
실물
[ ] follower·leader 전원, USB 연결, Jetson 에서 leader = /dev/ttyACM0 확인 (`ls -l /dev/serial/by-id/`, 5AB9068935 가 leader)
[ ] follower 보정 상태 확인, 작업 공간 비우기, 상자 고정 위치, 큐브 시작 위치 표시
[ ] 즉시 정지 방법 확인 (프로그램 Ctrl+C, 전원 분리)

## 2. 발표 직전: DEMO-2 장면 띄우기 (1~2분 걸림)

창 A (노트북)
```powershell
.\run.bat tools\run_trial.py --scenario DEMO-2 --gui
```
Isaac Sim 창에 Duckiebot(정지선 앞)과 SO-101, 큐브가 보이고 창 A 에 `so101_teleop ... listening` 이 찍히면 준비 완료
창 D (Jetson): 이 부분은 PowerShell 이 아니라 Jetson container 안에서 실행 (leader arm 과 LeRobot 이 Jetson 에 있음)
```powershell
ssh lerobot@100.107.235.44
```
```bash
docker exec -it lerobot bash
```
container 에 들어간 상태로 대기 (송신 명령은 슬라이드 2에서 실행)

## 3. 진행 (7:00)

| 시간 | 슬라이드 | 하는 일 | 창 · 명령 |
|---|---|---|---|
| 0:00 - 1:00 | 1 | 목표·구조 설명 | 발표자료 |
| 1:00 | 2 | Isaac Sim 창으로 전환, 원격조작 시작 | 창 D: `python /root/so101_lab/leader_udp_sender.py --port /dev/ttyACM0 --id leader_g1 --host 100.64.225.84` |
| 1:00 - 1:40 | 2 | leader 를 움직여 시뮬레이션 팔이 같은 방향으로 따라오는 것 보여 줌 (관절 2~3개, 큐브·적재함 쪽 피함) | 실물 조작자 |
| 1:40 | 2 | 송신 중단 → 경로점 모드 → 적재 시작 | 창 D: Ctrl+C. 0.5 s 뒤 창 B: `.\run.bat tools\ros2.py call /so101/set_mode/waypoint` 이어서 `.\run.bat tools\ros2.py call /so101/pick_place/start` |
| 1:40 - 2:00 | 2 | 큐브를 집어 적재함에 놓는 장면 (약 15 s) | Isaac Sim 창 |
| 2:00 - 3:00 | 2 | 발표자료로 돌아와 라인 추종·경로점·R4 설명 | 발표자료 |
| 3:00 | 3 | 시뮬레이션 장면 교체 시작 (이 슬라이드 동안 뒤에서 로딩) | 창 A: Ctrl+C (DEMO-2 종료). 이어서 `.\run.bat tools\run_trial.py --scenario DEMO-4 --gui` |
| 3:00 - 4:00 | 3 | 실물 ACT 1회 실행 | 실물 조작자, Jetson container: [추가 예정: 평가 때 쓴 lerobot 실행 명령] |
| 4:00 - 5:00 | 3 | 데이터·학습·평가표 설명 | 발표자료 |
| 5:00 | 4 | Isaac Sim 창으로 전환, 창 A 에 `SIMULATOR READY. Press Enter` 확인 후 Enter | 창 A: Enter |
| 5:00 - 5:40 | 4 | 통합 미션 라이브 (출발 → 정지 LED green → 적재 → LED blue, 약 33 s) | Isaac Sim 창. 창 A 에 `MISSION COMPLETE` |
| 5:40 - 6:40 | 4 | 상태 전이·실패 처리·비교·한계 설명 | 발표자료 |
| 6:40 - 7:00 | 5 | 역할·기여도, AI 활용·검증 | 발표자료 |

Ctrl+C 주의: run.bat 이 cmd 배치라 Ctrl+C 뒤 "일괄 작업을 끝내시겠습니까 (Y/N)?" 가 나오면 Y 입력. 시뮬레이터 창이 닫히는 데 몇 초 걸림
발표 후: 창 A Ctrl+C (시뮬레이터·노드 정리). 정리가 안 되면 `powershell -ExecutionPolicy Bypass -File tools\kill_nodes.ps1`. Jetson 은 `exit` 으로 container 에서 나오기만 함. `docker stop lerobot` 은 그날 팀의 마지막 사용자만

## 4. 실패 대비

| 상황 | 바로 할 일 | 말할 것 |
|---|---|---|
| Isaac Sim 창이 안 뜨거나 멈춤 | `demo_1min.mp4` 의 해당 구간 재생 | "장비(렌더링) 문제로 녹화 영상으로 대신함. 같은 시나리오의 시험 기록은 슬라이드 표" |
| 원격조작 신호가 안 옴 (창 A 에 teleop cmd 없음) | 송신 명령의 IP·포트 확인 1회, 안 되면 바로 경로점 적재로 넘어감 | "네트워크 문제. 실물 연동 증빙은 보고서 3.4절 사진·수치" |
| 모드 전환이 거부됨 ("still commanding") | Jetson 송신이 꺼졌는지 확인하고 1 s 뒤 다시 호출 | (설계대로 동작: 동작 중 전환 방지) |
| 경로점 적재 실패 (큐브를 원격조작으로 건드린 경우 등) | 그대로 설명 | "원격조작 중 큐브 위치가 바뀌어 고정 경로점이 맞지 않음. 경로점 방식의 한계" |
| DEMO-4 로딩이 5:00 까지 안 끝남 | 슬라이드 4 설명을 먼저 하고 준비되면 Enter | |
| 통합 미션 중 실패 | 상태 전이 로그 그대로 보여 줌 | 실패 처리(정지, LED red)가 동작한 것 자체가 R6 요구사항 |
| 실물 ACT 실패 | 결과 그대로 인정 | 실패 유형을 평가표 분류로 설명. 성공률 합격선은 없음 |

## 5. 질의응답 예상 질문

| 질문 | 답 (근거) |
|---|---|
| 시뮬레이터 위치(ground truth)를 주행에 썼나 | 안 씀. 주행 입력은 카메라 영상뿐. ground truth 는 시험 채점에만 사용 (보고서 2.4절, line_follower 코드는 영상 토픽만 구독) |
| 라인을 놓치면 어떻게 되나 | 전진하지 않고 마지막에 본 쪽으로 제자리 회전, 3 프레임 연속 보이면 재획득, 6 s 넘으면 정지하고 mission manager 가 LED red. A-04, I-04 로 확인 |
| 도킹 허용 범위는 어떻게 정했나 | 적재함 안쪽 7.5 x 6 cm, 큐브 2.5 cm, 여유 5 mm → 진행 ±2.0 cm, 옆 ±1.25 cm, 방향 ±10 deg. 실제 정지 편차 5 mm |
| 정지 위치를 어떻게 맞췄나 | 빨간 픽셀 평균 행이 화면 높이 80 % 에 오면 정지. 정지선이 보이면 0.08 m/s 로 감속해 정지 오차를 줄임 |
| 차동구동 변환식은 | ω_L = (v − Lω/2)/r, ω_R = (v + Lω/2)/r, r = 0.0318 m, L = 0.10 m. R1 점검에서 전진 0.39 m (이상값 0.40) |
| 경로점 관절각은 어떻게 구했나 | URDF 로 만든 FK 와 수치 IK. FK 는 시뮬레이션 팔끝 위치와 0.0 mm 일치. 보간은 관절 공간 3차 다항식 |
| 왜 받침대 위에 팔을 올렸나 | IK 로 수직 집기 가능한 높이가 베이스 기준 약 6 cm 까지라 바닥에 두면 적재함 위에서 수직 자세 불가 |
| 큐브를 순간이동시키지 않았나 | 실제 파지와 이동. 그리퍼를 연 뒤에도 적재함 안에 있는지 3 s 뒤 위치로 판정 |
| 원격조작 각도 변환은 | LeRobot 각도 모드(보정 범위 가운데 = 0 deg)와 URDF new_calib 0점이 같은 기준. q = radians(deg), 그리퍼는 0~100 → 선형 변환. 한계값 자르기, 속도 제한 |
| 경로점 모드와 원격조작이 동시에 명령하면 | mux 노드가 한 소스만 통과시키고, 활성 소스가 0.5 s 안에 명령했으면 전환 거부 |
| 같은 신호가 두 번 오면 | 상태 기계가 기다리는 상태에서만 한 번 처리, 나머지는 경고 로그 후 무시 |
| 왜 WSL 이 아니라 Windows 에서 ROS 2 를 돌렸나 | WSL mirrored 모드에서 Windows Isaac ↔ WSL 사이 DDS 메시지 0건. Isaac 내장 Humble rclpy 로 Windows 단독 구성 |
| ACT 의 chunk_size 는 무슨 뜻인가 | 한 번 추론에 앞으로 100 스텝(25 fps 로 4 s) 행동을 묶어 예측. 시연의 일관된 동작을 따라 하기 쉽게 하지만 중간 수정이 늦어짐 |
| ACT 새 위치 성공률이 낮은 이유 | [추가 예정: 평가 결과 보고 작성] |
| 경로점과 ACT 중 무엇이 나은가 | 위치 고정·정밀 공정은 경로점, 위치가 바뀌는 작업은 ACT. 근거는 B-01 ~ 03 과 R5 평가표 |
| AI 를 어떻게 썼나 | 코드 초안에 사용, 모든 결과는 자동 시험으로 검증. IK 축 방향, 집게 기준점, 라인 오검출 세 건이 검증으로 찾아 고친 사례 |

## 6. 1분 영상에 실물 구간 넣기

실물 ACT 실행 영상(휴대폰 등)을 노트북으로 옮긴 뒤, 쓸 부분의 시작 시각(초)과 배속을 정해 실행
```powershell
.\run.bat tools\make_demo_video.py --real D:\act_run.mp4 --real-start 3 --speed 2
```
결과 `docs\demo\demo_1min.mp4`. 전체가 60 s 를 넘지 않게 실물 구간을 자동으로 자르고, 배속하면 화면에 "N배속" 표시
