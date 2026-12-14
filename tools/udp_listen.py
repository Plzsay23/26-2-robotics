"""Check that leader-arm packets from the Jetson reach this PC (no ROS, no Isaac Sim needed).

  run.bat tools\udp_listen.py            (port 5005, Ctrl+C to stop)
"""
import json
import socket
import sys
import time

port = int(sys.argv[1]) if len(sys.argv) > 1 else 5005
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("0.0.0.0", port))
print(f"listening on UDP {port} ... (start leader_udp_sender.py on the Jetson)", flush=True)
n, t0, last = 0, time.time(), 0.0
while True:
    data, addr = s.recvfrom(4096)
    n += 1
    if time.time() - last > 1.0:
        last = time.time()
        p = json.loads(data)
        print(f"from {addr[0]}  {n / (time.time() - t0):5.1f} pkt/s  " +
              " ".join(f"{k}={v:+6.1f}" for k, v in p["deg"].items()) + f"  gripper={p['gripper']:5.1f}", flush=True)
