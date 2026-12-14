"""logs/trials/summary_*.csv -> docs/test_records.md (report "시험 기록표", every attempt included).

  run.bat tools\make_test_tables.py
"""
import csv
import glob
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "docs", "test_records.md")


def rows(name):
    p = os.path.join(ROOT, "logs", "trials", f"summary_{name}.csv")
    if not os.path.exists(p):
        return []
    raw = list(csv.reader(open(p, encoding="utf-8")))
    head, out = raw[0], []
    for r in raw[1:]:
        # rows written before the column set was fixed may carry extra columns: keep the leading
        # fields in order and take the note from the last field
        d = dict(zip(head[:-1], r[:len(head) - 1]))
        d[head[-1]] = r[-1]
        out.append(d)
    return out


def cm(v):
    return f"{float(v) * 100:+.1f}"


lines = ["# 시뮬레이션 시험 기록표", "",
         "tools/run_trial.py 가 자동 기록한 모든 시도 (성공·실패 모두). 위치 단위 cm, 각도 deg. ground truth 는 채점에만 사용.", ""]

r = rows("R2")
if r:
    lines += ["## R2 라인 추종 · 정지선 도킹", "",
              "| 시험 ID | 초기 조건 | 기대 동작 | 실제 결과 | 성공 여부 | 실패 원인 |", "|---|---|---|---|---|---|"]
    for x in r:
        ok = x["arrived"] == "True" and abs(float(x["lateral_at_stop_m"])) < 0.0125 and abs(float(x["yaw_err_deg"])) < 10
        lines.append(
            f"| {x['id']} | ({x['start_x']}, {x['start_y']}) m, {x['start_yaw_deg']} deg. {x['note']} | 라인 이탈 없이 주행, 정지선 앞 도킹 허용 범위 정지 "
            f"| 정지 ({x['stop_x']}, {x['stop_y']}) m, 방향 오차 {x['yaw_err_deg']} deg, 정지선까지 {cm(x['dist_to_stopline_m'])} cm, "
            f"정지 시 옆 오차 {cm(x['lateral_at_stop_m'])} cm, 주행 중 최대 라인 이탈 {cm(x['max_lateral_err_m'])} cm, 라인 놓침 {x['line_lost_events']} 회, {x['sim_time_s']} s "
            f"| {'성공' if ok else '실패'} | {'' if ok else '확인 필요'} |")
    lines.append("")

r = rows("R3")
if r:
    lines += ["## R3 경로점 Pick-and-Place", "",
              "| 시험 ID | 초기 조건 | 기대 동작 | 실제 결과 | 성공 여부 | 실패 원인 |", "|---|---|---|---|---|---|"]
    for x in r:
        ok = x.get("cube_in_bin") == "True"
        lines.append(
            f"| {x['id']} | Duckiebot 정지 위치 고정, 팔 홈 자세. {x['note']} | 큐브가 적재함 안에 놓이고 그리퍼를 연 뒤 유지 "
            f"| 큐브 최종 위치 적재함 중심 기준 ({cm(x['cube_bin_dx_m'])}, {cm(x['cube_bin_dy_m'])}) cm, 바닥 위 {cm(x['cube_above_floor_m'])} cm, "
            f"Duckiebot 방향 {x['stop_yaw_deg']} deg | {'성공' if ok else '실패'} | {'' if ok else '큐브 미적재'} |")
    lines.append("")

r = rows("R6")
if r:
    lines += ["## R6 통합 미션", "",
              "| 시험 ID | 초기 조건 | 기대 동작 | 실제 결과 | 성공 여부 | 실패 원인 |", "|---|---|---|---|---|---|"]
    for x in r:
        ok = x.get("mission_result") == "COMPLETE" and x.get("cube_in_bin") == "True" and x.get("led_final") == "blue"
        lines.append(
            f"| {x['id']} | ({x['start_x']}, {x['start_y']}) m, {x['start_yaw_deg']} deg. {x['note']} | 출발부터 적재 완료(LED blue)까지 자동 진행 "
            f"| 결과 {x.get('mission_result') or '-'}, LED {x.get('led_final')}, 상태 전이 {x.get('mission_timeline', '-')}, "
            f"정지 방향 오차 {x['yaw_err_deg']} deg, 큐브 적재함 안 {x.get('cube_in_bin')} | {'성공' if ok else '실패'} "
            f"| {'' if ok else ('의도한 실패 처리 확인' if 'failure handling' in x['note'] else '확인 필요')} |")
    lines.append("")

os.makedirs(os.path.dirname(OUT), exist_ok=True)
open(OUT, "w", encoding="utf-8").write("\n".join(lines))
print("wrote", OUT)
