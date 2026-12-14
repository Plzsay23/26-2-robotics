# 시뮬레이션 시험 기록표

tools/run_trial.py 가 자동 기록한 모든 시도 (성공·실패 모두). 위치 단위 cm, 각도 deg. ground truth 는 채점에만 사용.

## R2 라인 추종 · 정지선 도킹

| 시험 ID | 초기 조건 | 기대 동작 | 실제 결과 | 성공 여부 | 실패 원인 |
|---|---|---|---|---|---|
| A-01 | (0.15, 0.0) m, 0.0 deg. nominal start on the line | 라인 이탈 없이 주행, 정지선 앞 도킹 허용 범위 정지 | 정지 (1.4499, 1.09) m, 방향 오차 -0.2 deg, 정지선까지 +11.0 cm, 정지 시 옆 오차 -0.0 cm, 주행 중 최대 라인 이탈 +0.6 cm, 라인 놓침 0 회, 19.6 s | 성공 |  |
| A-02 | (0.1, 0.05) m, 15.0 deg. 5 cm left of the line, +15 deg | 라인 이탈 없이 주행, 정지선 앞 도킹 허용 범위 정지 | 정지 (1.4499, 1.0891) m, 방향 오차 -0.9 deg, 정지선까지 +11.1 cm, 정지 시 옆 오차 -0.0 cm, 주행 중 최대 라인 이탈 +5.2 cm, 라인 놓침 0 회, 20.2 s | 성공 |  |
| A-03 | (0.3, -0.06) m, -20.0 deg. 6 cm right of the line, -20 deg | 라인 이탈 없이 주행, 정지선 앞 도킹 허용 범위 정지 | 정지 (1.4498, 1.0926) m, 방향 오차 -0.1 deg, 정지선까지 +10.7 cm, 정지 시 옆 오차 -0.0 cm, 주행 중 최대 라인 이탈 +6.3 cm, 라인 놓침 0 회, 19.6 s | 성공 |  |
| A-04 | (0.4, 0.0) m, 80.0 deg. facing away: line out of view at start (line-lost handling) | 라인 이탈 없이 주행, 정지선 앞 도킹 허용 범위 정지 | 정지 (1.4502, 1.0927) m, 방향 오차 -1.0 deg, 정지선까지 +10.7 cm, 정지 시 옆 오차 +0.0 cm, 주행 중 최대 라인 이탈 +1.6 cm, 라인 놓침 2 회, 25.8 s | 성공 |  |
| A-05 | (0.15, 0.0) m, 0.0 deg. nominal start, loading zone present (red cube beside the track must not trigger a stop) | 라인 이탈 없이 주행, 정지선 앞 도킹 허용 범위 정지 | 정지 (1.45, 1.0878) m, 방향 오차 0.0 deg, 정지선까지 +11.2 cm, 정지 시 옆 오차 +0.0 cm, 주행 중 최대 라인 이탈 +0.5 cm, 라인 놓침 0 회, 21.6 s | 성공 |  |

## R3 경로점 Pick-and-Place

| 시험 ID | 초기 조건 | 기대 동작 | 실제 결과 | 성공 여부 | 실패 원인 |
|---|---|---|---|---|---|
| B-01 | Duckiebot 정지 위치 고정, 팔 홈 자세. fixed initial pose, run 1 | 큐브가 적재함 안에 놓이고 그리퍼를 연 뒤 유지 | 큐브 최종 위치 적재함 중심 기준 (-0.4, +0.1) cm, 바닥 위 +1.2 cm, Duckiebot 방향 86.0 deg | 성공 |  |
| B-02 | Duckiebot 정지 위치 고정, 팔 홈 자세. fixed initial pose, run 2 | 큐브가 적재함 안에 놓이고 그리퍼를 연 뒤 유지 | 큐브 최종 위치 적재함 중심 기준 (-0.4, +0.1) cm, 바닥 위 +1.2 cm, Duckiebot 방향 86.0 deg | 성공 |  |
| B-03 | Duckiebot 정지 위치 고정, 팔 홈 자세. fixed initial pose, run 3 | 큐브가 적재함 안에 놓이고 그리퍼를 연 뒤 유지 | 큐브 최종 위치 적재함 중심 기준 (-0.4, +0.1) cm, 바닥 위 +1.2 cm, Duckiebot 방향 86.0 deg | 성공 |  |

## R6 통합 미션

| 시험 ID | 초기 조건 | 기대 동작 | 실제 결과 | 성공 여부 | 실패 원인 |
|---|---|---|---|---|---|
| I-01 | (0.15, 0.0) m, 0.0 deg. nominal start | 출발부터 적재 완료(LED blue)까지 자동 진행 | 결과 COMPLETE, LED blue, 상태 전이 DRIVING@2.52 ARRIVED@20.85 LOADING@20.85 DONE@35.35, 정지 방향 오차 -3.9 deg, 큐브 적재함 안 True | 성공 |  |
| I-02 | (0.1, 0.05) m, 15.0 deg. 5 cm left, +15 deg | 출발부터 적재 완료(LED blue)까지 자동 진행 | 결과 COMPLETE, LED blue, 상태 전이 DRIVING@2.22 ARRIVED@20.92 LOADING@20.92 DONE@35.42, 정지 방향 오차 -2.8 deg, 큐브 적재함 안 True | 성공 |  |
| I-03 | (0.3, -0.06) m, -20.0 deg. 6 cm right, -20 deg | 출발부터 적재 완료(LED blue)까지 자동 진행 | 결과 COMPLETE, LED blue, 상태 전이 DRIVING@2.22 ARRIVED@19.85 LOADING@19.85 DONE@34.35, 정지 방향 오차 -3.3 deg, 큐브 적재함 안 True | 성공 |  |
| I-04 | (0.5, -0.6) m, -90.0 deg. failure handling: placed 60 cm off the track facing away -> expect search, stop, LED red | 출발부터 적재 완료(LED blue)까지 자동 진행 | 결과 FAILED, LED red, 상태 전이 , 정지 방향 오차 -132.0 deg, 큐브 적재함 안 False | 실패 | 의도한 실패 처리 확인 |
| I-01 | (0.15, 0.0) m, 0.0 deg. nominal start | 출발부터 적재 완료(LED blue)까지 자동 진행 | 결과 COMPLETE, LED blue, 상태 전이 DRIVING@2.62 ARRIVED@20.58 LOADING@20.58 DONE@35.08, 정지 방향 오차 -4.4 deg, 큐브 적재함 안 True | 성공 |  |
| I-01 | (0.15, 0.0) m, 0.0 deg. nominal start | 출발부터 적재 완료(LED blue)까지 자동 진행 | 결과 -, LED off, 상태 전이 , 정지 방향 오차 -26.1 deg, 큐브 적재함 안 False | 실패 | 확인 필요 |
