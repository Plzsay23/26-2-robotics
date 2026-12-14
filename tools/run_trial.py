"""One reproducible trial: start the simulator, start ROS 2 nodes, wait for an end marker, score, append to a CSV.

Runs in the foreground and prints the important lines of every process; full logs go to <out>/<id>/.
  run.bat tools\run_trial.py --id A-01 --start 0.15 0 0 --nodes line_follower --end-on "ARRIVED|FAILED"

Ground truth (/sim gt.csv) is used here ONLY to score the trial.
"""
import argparse
import csv
import math
import os
import re
import subprocess
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "sim"))
import track  # noqa: E402  (pure python: geometry of the guide line)

ap = argparse.ArgumentParser()
ap.add_argument("--id", default="")
ap.add_argument("--start", type=float, nargs=3, default=[0.15, 0.0, 0.0], metavar=("X", "Y", "YAW_DEG"))
ap.add_argument("--nodes", nargs="*", default=["line_follower"], help="modules in robotics_final to start")
ap.add_argument("--node-args", default="", help="extra '--ros-args ...' passed to every node")
ap.add_argument("--sim-args", default="", help="extra args for sim/run_sim.py")
ap.add_argument("--end-on", default="ARRIVED|FAILED", help="regex in any node output that ends the trial")
ap.add_argument("--after", type=float, default=3.0, help="seconds to keep running after the end marker")
ap.add_argument("--timeout", type=float, default=120.0, help="sim seconds before giving up")
ap.add_argument("--out", default="logs/trials")
ap.add_argument("--summary", default="logs/trials/summary_R2.csv")
ap.add_argument("--note", default="")
ap.add_argument("--scenario", default="", help="named scenario from tools/scenarios.py (sets the defaults above)")
ap.add_argument("--record", action="store_true", help="save a demo video <out>/<id>/demo.mp4")
ap.add_argument("--gui", action="store_true", help="open the Isaac Sim window to watch the run; stays open 60 s after the end")
ap.add_argument("--wait-start", action="store_true", help="live demo: after the simulator is ready, wait for Enter before starting the nodes")
ap.add_argument("--snap", action="store_true", help="save Duckiebot + overview camera frames every second")
a = ap.parse_args()
if a.scenario:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from scenarios import SCENARIOS
    defaults = ap.parse_args(["--id", "x"])
    for k, v in SCENARIOS[a.scenario].items():
        if getattr(a, k) == getattr(defaults, k):   # explicit command-line values win
            setattr(a, k, v)
    a.id = a.id if a.id != "" else a.scenario
if not a.id:
    ap.error("give --scenario or --id")

out = os.path.join(ROOT, a.out, a.id)
os.makedirs(out, exist_ok=True)
RUN = os.path.join(ROOT, "run.bat")
SHOW = re.compile(r"\[sim\]|\[(INFO|WARN|ERROR)\]|Traceback|Error|PASS|FAIL")
procs, marker = [], threading.Event()
end_re = re.compile(a.end_on) if a.end_on else None


def pump(name, p, path):
    with open(path, "w", encoding="utf-8", errors="replace") as f:
        for raw in iter(p.stdout.readline, b""):
            line = raw.decode("utf-8", errors="replace").rstrip()
            f.write(line + "\n")
            f.flush()
            if SHOW.search(line) and "Warning" not in line:
                print(f"[{name}] {line[-200:]}", flush=True)
            if name != "sim" and end_re and end_re.search(line):
                marker.set()


def start(name, args):
    p = subprocess.Popen(["cmd", "/c", RUN] + args, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    threading.Thread(target=pump, args=(name, p, os.path.join(out, f"{name}.log")), daemon=True).start()
    procs.append(p)
    return p


def kill_all():
    for p in procs:
        subprocess.run(["taskkill", "/T", "/F", "/PID", str(p.pid)], capture_output=True)


gt = os.path.join(out, "gt.csv")
sim_args = ["sim\\run_sim.py"] + ([] if a.gui else ["--headless"]) + ["--duration", str(a.timeout), "--log", gt,
            "--start", *[str(v) for v in a.start]] + (a.sim_args.split() if a.sim_args else [])
if a.record:
    sim_args += ["--record", os.path.join(out, "demo.mp4")]
if a.gui and a.after == 3.0:
    a.after = 60.0
if a.snap:
    sim_args += ["--snap", os.path.join(out, "snap"), "--snap-every", "1.0"]
print(f"== trial {a.id}: start={a.start} nodes={a.nodes}", flush=True)
t0 = time.time()
sim = start("sim", sim_args)
while True:
    if os.path.exists(os.path.join(out, "sim.log")) and "[sim] running" in open(os.path.join(out, "sim.log"), encoding="utf-8", errors="replace").read():
        break
    if sim.poll() is not None:
        print("simulator exited before it was ready", flush=True)
        sys.exit(1)
    time.sleep(1)
if a.wait_start:
    print("\n== SIMULATOR READY. Press Enter to start: " + ", ".join(a.nodes), flush=True)
    input()
for spec in a.nodes:   # "module [own args...]"
    mod, *own = spec.split()
    start(mod, ["-m", f"robotics_final.{mod}"] + own + (a.node_args.split() if a.node_args else []))

ended_by = "timeout"
try:
    while sim.poll() is None:
        if marker.wait(timeout=1.0):
            ended_by = "marker"
            time.sleep(a.after)
            break
except KeyboardInterrupt:
    ended_by = "ctrl-c"
    print("== Ctrl+C: stopping simulator and nodes", flush=True)
kill_all()
time.sleep(1)
if a.record:
    from frames_to_mp4 import join
    join(os.path.join(out, "demo_frames"), os.path.join(out, "demo.mp4"), 30.0)

# ------------------------------------------------------------------ score
rows = list(csv.DictReader(open(gt, encoding="utf-8")))
x, y, yaw = float(rows[-1]["x"]), float(rows[-1]["y"]), float(rows[-1]["yaw_deg"])
(sx, sy), heading = track.stop_line_pose()
along = (sx - x) * math.cos(heading) + (sy - y) * math.sin(heading)      # distance still to the stop line
across = -(sx - x) * math.sin(heading) + (sy - y) * math.cos(heading)    # lateral offset at the stop
yaw_err = (yaw - math.degrees(heading) + 180) % 360 - 180
max_lat = max(float(r["lat_err"]) for r in rows)
logs = "".join(open(os.path.join(out, f"{n.split()[0]}.log"), encoding="utf-8", errors="replace").read() for n in a.nodes)
arrived = "ARRIVED" in logs
lost = logs.count("line lost")
t_end = float(rows[-1]["t"])
res = {
    "id": a.id, "start_x": a.start[0], "start_y": a.start[1], "start_yaw_deg": a.start[2],
    "arrived": arrived, "ended_by": ended_by, "sim_time_s": round(t_end, 1),
    "stop_x": round(x, 4), "stop_y": round(y, 4), "stop_yaw_deg": round(yaw, 1),
    "dist_to_stopline_m": round(along, 4), "lateral_at_stop_m": round(across, 4), "yaw_err_deg": round(yaw_err, 1),
    "max_lateral_err_m": round(max_lat, 4), "line_lost_events": lost, "led_final": rows[-1]["led"],
}
m = re.search(r"MISSION COMPLETE timeline=(.*)", logs)
res["mission_timeline"] = m.group(1).strip() if m else ""   # always present: keeps CSV columns aligned
res["mission_result"] = "COMPLETE" if "MISSION COMPLETE" in logs else ("FAILED" if "MISSION FAILED" in logs else "")
res.update({"cube_in_bin": "", "cube_bin_dx_m": "", "cube_bin_dy_m": "", "cube_above_floor_m": "", "cube_moved_m": ""})
if rows[-1].get("cube_x"):
    # cube final position in the Duckiebot frame -> inside the bin?
    sys.path.insert(0, os.path.join(ROOT, "ros2_ws", "src", "robotics_final"))
    from robotics_final import layout as LA
    cxw, cyw, czw = (float(rows[-1][k]) for k in ("cube_x", "cube_y", "cube_z"))
    c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    lx = c * (cxw - x) + s_ * (cyw - y) - LA.BIN_OFFSET
    ly = -s_ * (cxw - x) + c * (cyw - y)
    dz = czw - LA.BIN_FLOOR_Z
    inside = abs(lx) < LA.BIN_INNER[0] / 2 and abs(ly) < LA.BIN_INNER[1] / 2 and -0.005 < dz < 0.04
    moved = math.hypot(cxw - LA.CUBE_XY[0], cyw - LA.CUBE_XY[1])
    res.update({"cube_in_bin": inside, "cube_bin_dx_m": round(lx, 4), "cube_bin_dy_m": round(ly, 4),
                "cube_above_floor_m": round(dz, 4), "cube_moved_m": round(moved, 3)})
res["note"] = a.note
print("== result: " + ", ".join(f"{k}={v}" for k, v in res.items()), flush=True)
summ = os.path.join(ROOT, a.summary)
new = not os.path.exists(summ)
with open(summ, "a", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=list(res.keys()))
    if new:
        w.writeheader()
    w.writerow(res)
print(f"== appended to {summ} ({time.time() - t0:.0f} s wall)", flush=True)
