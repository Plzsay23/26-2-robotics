"""R4: leader arm -> Isaac Sim SO-101 teleoperation (ROS 2 side).

  UDP (from leader_udp_sender.py) --> this node --> /so101/teleop_cmd (sensor_msgs/JointState, rad)
                                                   --> so101_mode_mux (teleop mode) --> /so101/joint_command

Conversion (calibration):
  arm joint  q [rad] = sign_j * radians(deg_j) + offset_j      deg_j from LeRobot use_degrees=True
                       (LeRobot puts 0 at the middle of the calibrated range = the URDF "new_calib" zero)
  gripper    q [rad] = g_closed + (g_open - g_closed) * value/100      value: 0 closed .. 100 open
  every joint is clipped to the URDF limits and rate-limited (max_step rad per tick) for safety.
sign_j / offset_j come from the check in README (move each leader joint, compare directions).

On start it asks the mux for teleop mode; it stops publishing if packets stop for `timeout` s.
"""
import json
import math
import socket

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from robotics_final.so101_kinematics import ALL_JOINTS, ARM_JOINTS, SO101Kinematics

GRIP_LIMITS = (-0.174533, 1.74533)


class Teleop(Node):
    def __init__(self):
        super().__init__("so101_teleop")
        P = self.declare_parameter
        self.port = P("udp_port", 5005).value
        self.signs = list(P("signs", [1.0, 1.0, 1.0, 1.0, 1.0]).value)
        self.offsets = list(P("offsets", [0.0, 0.0, 0.0, 0.0, 0.0]).value)
        self.g_closed = P("gripper_closed", -0.15).value
        self.g_open = P("gripper_open", 1.2).value
        self.max_step = P("max_step", 0.08).value       # rad per 20 ms tick = 4 rad/s
        self.timeout = P("timeout", 0.5).value
        self.limits = SO101Kinematics().limits
        self.limits["gripper"] = GRIP_LIMITS
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", self.port))
        self.sock.setblocking(False)
        self.q_cmd = None
        self.last_rx = None
        self.n_rx = 0
        self.pub = self.create_publisher(JointState, "/so101/teleop_cmd", 10)
        self.cli_mode = self.create_client(Trigger, "/so101/set_mode/teleop")
        self.mode_ok = False
        self.create_timer(0.02, self.tick)
        self.create_timer(1.0, self.ensure_mode)
        self.get_logger().info(f"teleop: listening on UDP {self.port}, signs={self.signs} offsets={self.offsets}")

    def ensure_mode(self):
        if self.mode_ok or not self.cli_mode.service_is_ready():
            return
        fut = self.cli_mode.call_async(Trigger.Request())
        fut.add_done_callback(lambda f: self._mode_done(f))

    def _mode_done(self, f):
        r = f.result()
        self.mode_ok = bool(r and r.success)
        self.get_logger().info(f"set_mode/teleop -> {r.message if r else 'no reply'}")

    def target_from(self, pkt):
        q = {}
        for k, j in enumerate(ARM_JOINTS):
            q[j] = self.signs[k] * math.radians(pkt["deg"][j]) + self.offsets[k]
        q["gripper"] = self.g_closed + (self.g_open - self.g_closed) * max(0.0, min(100.0, pkt["gripper"])) / 100.0
        for j in ALL_JOINTS:
            lo, hi = self.limits[j]
            q[j] = min(hi, max(lo, q[j]))
        return q

    def tick(self):
        pkt = None
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
                pkt = json.loads(data)
            except BlockingIOError:
                break
            except (ValueError, KeyError):
                continue
        now = self.get_clock().now().nanoseconds * 1e-9
        if pkt is not None:
            self.last_rx = now
            self.n_rx += 1
            tgt = self.target_from(pkt)
            if self.q_cmd is None:
                self.q_cmd = dict(tgt)
            for j in ALL_JOINTS:   # rate limit
                d = tgt[j] - self.q_cmd[j]
                self.q_cmd[j] += max(-self.max_step, min(self.max_step, d))
            if self.n_rx % 100 == 1:
                self.get_logger().info("teleop cmd [rad] " + " ".join(f"{j}={self.q_cmd[j]:+.2f}" for j in ALL_JOINTS))
        if self.q_cmd is None or self.last_rx is None or now - self.last_rx > self.timeout or not self.mode_ok:
            return
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(ALL_JOINTS)
        m.position = [float(self.q_cmd[j]) for j in ALL_JOINTS]
        self.pub.publish(m)


def main():
    rclpy.init()
    n = Teleop()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
