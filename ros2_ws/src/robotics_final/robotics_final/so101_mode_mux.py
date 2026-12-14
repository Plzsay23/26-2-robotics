"""R4 mode separation: only ONE source commands the SO-101 at a time.

  sub /so101/waypoint_cmd  (sensor_msgs/JointState)   from so101_pick_place
  sub /so101/teleop_cmd    (sensor_msgs/JointState)   from so101_teleop (leader arm)
  pub /so101/joint_command (sensor_msgs/JointState)   -> simulator
  srv /so101/set_mode/waypoint, /so101/set_mode/teleop (std_srvs/Trigger)
  pub /so101/mode          (std_msgs/String)

Commands from the inactive source are dropped (and counted). Switching mode is refused while the
active source has sent a command in the last `switch_guard` seconds, so a running motion is never cut in half.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger


class ModeMux(Node):
    def __init__(self):
        super().__init__("so101_mode_mux")
        self.mode = self.declare_parameter("default_mode", "waypoint").value
        self.guard = self.declare_parameter("switch_guard", 0.5).value
        self.last_active = -1e9
        self.dropped = {"waypoint": 0, "teleop": 0}
        self.pub = self.create_publisher(JointState, "/so101/joint_command", 10)
        self.pub_mode = self.create_publisher(String, "/so101/mode", 10)
        self.create_subscription(JointState, "/so101/waypoint_cmd", lambda m: self.forward("waypoint", m), 10)
        self.create_subscription(JointState, "/so101/teleop_cmd", lambda m: self.forward("teleop", m), 10)
        for m in ("waypoint", "teleop"):
            self.create_service(Trigger, f"/so101/set_mode/{m}", self.make_switch(m))
        self.create_timer(0.5, lambda: self.pub_mode.publish(String(data=self.mode)))
        self.get_logger().info(f"mode mux ready, mode={self.mode}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def forward(self, src, msg):
        if src != self.mode:
            self.dropped[src] += 1
            if self.dropped[src] in (1, 100, 1000):
                self.get_logger().warn(f"dropping {src} command (mode={self.mode}), dropped={self.dropped[src]}")
            return
        self.last_active = self.now()
        self.pub.publish(msg)

    def make_switch(self, target):
        def cb(req, res):
            if target == self.mode:
                res.success, res.message = True, f"already {target}"
            elif self.now() - self.last_active < self.guard:
                res.success, res.message = False, f"{self.mode} source still commanding; stop it first"
            else:
                self.mode = target
                res.success, res.message = True, f"mode -> {target}"
                self.get_logger().info(res.message)
            self.pub_mode.publish(String(data=self.mode))
            return res
        return cb


def main():
    rclpy.init()
    n = ModeMux()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
