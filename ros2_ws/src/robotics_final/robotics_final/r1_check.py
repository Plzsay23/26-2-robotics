"""R1 check: LED service (3 colours), independent wheels, high-level forward/rotate/stop, camera stream.

Run while the simulator is running:
  run.bat -m robotics_final.r1_check
Uses /sim/duckie_gt_pose only to *judge* the motion (evaluation), never to drive.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Pose2D, Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger


class R1Check(Node):
    def __init__(self):
        super().__init__("r1_check", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.pose = None
        self.led = None
        self.n_img = 0
        self.img_shape = None
        self.create_subscription(Pose2D, "/sim/duckie_gt_pose", self._pose, 10)
        self.create_subscription(String, "/duckie/led_state", self._led, 10)
        self.create_subscription(Image, "/duckie/camera/image_raw", self._img, 2)
        self.pub_cmd = self.create_publisher(Twist, "/duckie/cmd_vel", 10)
        self.pub_wheels = self.create_publisher(Float64MultiArray, "/duckie/wheels_cmd", 10)

    def _pose(self, m):
        self.pose = (m.x, m.y, m.theta)

    def _led(self, m):
        self.led = m.data

    def _img(self, m):
        self.n_img += 1
        self.img_shape = (m.height, m.width, m.encoding)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, secs, every=None):
        """Spin for `secs` of SIMULATION time (use_sim_time, /clock from the simulator)."""
        while self.now() == 0.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        end = self.now() + secs
        while self.now() < end:
            if every:
                every()
            rclpy.spin_once(self, timeout_sec=0.02)

    def call(self, srv):
        cli = self.create_client(Trigger, srv)
        if not cli.wait_for_service(timeout_sec=5.0):
            return False, "service not found"
        fut = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        r = fut.result()
        return (r.success, r.message) if r else (False, "timeout")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    rclpy.init()
    n = R1Check()
    results = []

    def check(name, ok, detail):
        results.append((name, ok, detail))
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)

    n.spin_for(3.0)
    if n.pose is None:
        print("simulator not found (/sim/duckie_gt_pose)", flush=True)
        sys.exit(1)

    # camera
    c0 = n.n_img
    n.spin_for(2.0)
    rate = (n.n_img - c0) / 2.0
    check("camera image_raw", rate > 5, f"{rate:.1f} Hz, {n.img_shape}")

    # LED
    for c in ("red", "green", "blue", "off"):
        ok, msg = n.call(f"/duckie_led_control/{c}")
        n.spin_for(0.5)
        check(f"LED {c}", ok and n.led == c, f"service={msg!r} led_state={n.led!r}")

    def wheels(l, r, secs):
        p0 = n.pose
        n.spin_for(secs, every=lambda: n.pub_wheels.publish(Float64MultiArray(data=[l, r])))
        n.spin_for(1.0)
        p1 = n.pose
        return math.hypot(p1[0] - p0[0], p1[1] - p0[1]), math.degrees(wrap(p1[2] - p0[2]))

    # low level: left wheel only -> turns right (cw, negative yaw); right only -> turns left
    d, dyaw = wheels(4.0, 0.0, 1.5)
    check("wheels_cmd left only", dyaw < -10, f"moved {d:.3f} m, yaw {dyaw:+.1f} deg (expect negative)")
    d, dyaw = wheels(0.0, 4.0, 1.5)
    check("wheels_cmd right only", dyaw > 10, f"moved {d:.3f} m, yaw {dyaw:+.1f} deg (expect positive)")

    def drive(v, w, secs):
        p0 = n.pose
        msg = Twist()
        msg.linear.x, msg.angular.z = v, w
        n.spin_for(secs, every=lambda: n.pub_cmd.publish(msg))
        p1 = n.pose
        n.pub_cmd.publish(Twist())
        n.spin_for(1.0)
        p2 = n.pose
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        fwd = dx * math.cos(p0[2]) + dy * math.sin(p0[2])
        coast = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        return fwd, math.degrees(wrap(p1[2] - p0[2])), coast

    fwd, dyaw, coast = drive(0.2, 0.0, 2.0)
    check("cmd_vel forward 0.2 m/s x 2 s", 0.3 < fwd < 0.45 and abs(dyaw) < 5,
          f"forward {fwd:.3f} m (ideal 0.40), yaw {dyaw:+.1f} deg")
    check("stop (zero cmd)", coast < 0.03, f"moved {coast:.3f} m after stop")
    fwd, dyaw, coast = drive(0.0, 1.0, 2.0)
    check("cmd_vel rotate +1.0 rad/s x 2 s", 80 < dyaw < 130 and abs(fwd) < 0.05,
          f"yaw {dyaw:+.1f} deg (ideal +114.6), translation {fwd:.3f} m")

    n_ok = sum(ok for _, ok, _ in results)
    print(f"R1 summary: {n_ok}/{len(results)} PASS", flush=True)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if n_ok == len(results) else 1)


if __name__ == "__main__":
    main()
