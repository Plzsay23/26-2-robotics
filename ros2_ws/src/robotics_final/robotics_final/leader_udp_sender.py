"""Read the REAL SO-101 leader arm with LeRobot and stream its joint values over UDP (no ROS needed here).

Run it in the Python environment that has LeRobot installed (lab PC / Jetson), with the leader on USB:
  python leader_udp_sender.py --port COM5 --id my_leader --host 127.0.0.1
  (Linux: --port /dev/ttyACM0)
Without hardware, for testing the chain:  python leader_udp_sender.py --fake

Packet (JSON, ~50 Hz): {"t": <unix time>, "deg": {"shoulder_pan": .., ..., "wrist_roll": ..}, "gripper": 0..100}
Arm joints are in DEGREES (LeRobot use_degrees=True: 0 = middle of the calibrated range, which is the same
zero as so101_new_calib.urdf); the gripper is LeRobot's 0 (closed) .. 100 (open).
"""
import argparse
import json
import math
import socket
import time

ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="", help="leader arm serial port (COMx or /dev/ttyACMx)")
    ap.add_argument("--id", default="my_leader", help="LeRobot calibration id of the leader arm")
    ap.add_argument("--host", default="127.0.0.1", help="PC running so101_teleop")
    ap.add_argument("--udp-port", type=int, default=5005)
    ap.add_argument("--hz", type=float, default=50.0)
    ap.add_argument("--seconds", type=float, default=0.0, help="stop after N seconds (0 = until Ctrl+C)")
    ap.add_argument("--fake", action="store_true", help="send a slow sine motion instead of reading hardware")
    a, _ = ap.parse_known_args()   # ignore --ros-args when started by tools/run_trial.py

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    leader = None
    if not a.fake:
        try:   # LeRobot >= 2026.03
            from lerobot.teleoperators.so_leader import SOLeaderTeleopConfig as Cfg, SOLeader as Leader
        except ImportError:   # older LeRobot (2025): separate so101_leader module
            from lerobot.teleoperators.so101_leader import SO101LeaderConfig as Cfg, SO101Leader as Leader
        try:
            leader = Leader(Cfg(port=a.port, id=a.id, use_degrees=True))
        except TypeError:     # versions without use_degrees: values come as -100..100 -> see so101_teleop 'units'
            leader = Leader(Cfg(port=a.port, id=a.id))
            print("[leader] WARNING: this LeRobot has no use_degrees; sending -100..100 values", flush=True)
        leader.connect()
        print(f"[leader] connected on {a.port} (calibration id {a.id})", flush=True)
    print(f"[leader] streaming to {a.host}:{a.udp_port} at {a.hz} Hz{' (FAKE sine)' if a.fake else ''}", flush=True)
    t0, n = time.time(), 0
    try:
        while not (a.seconds and time.time() - t0 > a.seconds):
            t = time.time()
            if a.fake:
                s = t - t0
                deg = {"shoulder_pan": -60 + 25 * math.sin(0.6 * s), "shoulder_lift": -10 + 15 * math.sin(0.4 * s),
                       "elbow_flex": 10 * math.sin(0.5 * s), "wrist_flex": 70 + 15 * math.sin(0.7 * s),
                       "wrist_roll": 30 * math.sin(0.3 * s)}
                grip = 50 + 50 * math.sin(0.8 * s)
            else:
                act = leader.get_action()
                deg = {j: float(act[f"{j}.pos"]) for j in ARM}
                grip = float(act["gripper.pos"])
            sock.sendto(json.dumps({"t": t, "deg": deg, "gripper": grip}).encode(), (a.host, a.udp_port))
            n += 1
            if n % int(a.hz * 2) == 0:
                print("[leader] " + " ".join(f"{j}={deg[j]:+6.1f}" for j in ARM) + f" gripper={grip:5.1f}", flush=True)
            time.sleep(max(0.0, 1.0 / a.hz - (time.time() - t)))
    except KeyboardInterrupt:
        pass
    finally:
        if leader is not None:
            leader.disconnect()


if __name__ == "__main__":
    main()
