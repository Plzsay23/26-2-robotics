"""R6 mission manager: drive -> dock -> load -> done, with failure handling.

State machine (each signal is accepted ONCE and only in the state that expects it):

  WAIT_READY --(camera, arm joint_states, LED + pick_place services up)--> DRIVING
  DRIVING    --/mission/arrived--------------------------------> ARRIVED  (LED green)
  ARRIVED    --(publish /mission/load_cmd)----------------------> LOADING
  LOADING    --/mission/loaded----------------------------------> DONE     (LED blue, "MISSION COMPLETE")
  DRIVING    --follower FAILED (line not found) or drive_timeout-> FAILED  (follower off, LED red)
  LOADING    --load_timeout-------------------------------------> FAILED  (LED red)
  (line lost while DRIVING is handled inside the follower: rotate in place and re-acquire)

  sub /mission/arrived (Bool), /mission/loaded (Bool), /duckie/follower/state (String),
      /duckie/camera/image_raw (Image, readiness only), /so101/joint_states (readiness only)
  pub /duckie/follower/enable (Bool), /mission/load_cmd (Bool), /mission/state (String)
  cli /duckie_led_control/{green,blue,red} (std_srvs/Trigger)
"""
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

WAIT_READY, DRIVING, ARRIVED, LOADING, DONE, FAILED = "WAIT_READY", "DRIVING", "ARRIVED", "LOADING", "DONE", "FAILED"


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.drive_timeout = self.declare_parameter("drive_timeout", 90.0).value
        self.load_timeout = self.declare_parameter("load_timeout", 40.0).value
        self.state = WAIT_READY
        self.t_state = 0.0
        self.have_img = self.have_js = False
        self.follower_state = ""
        self.ignored = 0
        self.timeline = []

        self.pub_enable = self.create_publisher(Bool, "/duckie/follower/enable", 10)
        self.pub_load = self.create_publisher(Bool, "/mission/load_cmd", 10)
        self.pub_state = self.create_publisher(String, "/mission/state", 10)
        self.create_subscription(Bool, "/mission/arrived", self.on_arrived, 10)
        self.create_subscription(Bool, "/mission/loaded", self.on_loaded, 10)
        self.create_subscription(String, "/duckie/follower/state", self.on_follower, 10)
        self.create_subscription(Image, "/duckie/camera/image_raw", lambda m: setattr(self, "have_img", True), 1)
        self.create_subscription(JointState, "/so101/joint_states", lambda m: setattr(self, "have_js", True), 1)
        self.led = {c: self.create_client(Trigger, f"/duckie_led_control/{c}") for c in ("green", "blue", "red", "off")}
        self.cli_pp = self.create_client(Trigger, "/so101/pick_place/start")
        self.create_timer(0.1, self.tick)
        self.get_logger().info("mission manager ready (WAIT_READY)")

    # ------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def go(self, new, why):
        t = self.now()
        self.timeline.append((new, round(t, 2)))
        self.get_logger().info(f"{self.state} -> {new} ({why}) at t={t:.2f}s")
        self.state, self.t_state = new, t
        self.pub_state.publish(String(data=new))

    def set_led(self, color):
        cli = self.led[color]
        if cli.service_is_ready():
            cli.call_async(Trigger.Request())
        else:
            self.get_logger().error(f"LED service {color} not available")

    def ignore(self, sig):
        self.ignored += 1
        self.get_logger().warn(f"ignored {sig} in state {self.state} (ignored so far: {self.ignored})")

    # ------------------------------------------------------------------
    def on_arrived(self, msg):
        if not msg.data:
            return
        if self.state != DRIVING:
            return self.ignore("/mission/arrived")
        self.pub_enable.publish(Bool(data=False))      # freeze the follower at the dock
        self.set_led("green")
        self.go(ARRIVED, "/mission/arrived")
        self.pub_load.publish(Bool(data=True))
        self.go(LOADING, "sent /mission/load_cmd")

    def on_loaded(self, msg):
        if not msg.data:
            return
        if self.state != LOADING:
            return self.ignore("/mission/loaded")
        self.set_led("blue")
        self.go(DONE, "/mission/loaded")
        self.get_logger().info("MISSION COMPLETE timeline=" + " ".join(f"{s}@{t}" for s, t in self.timeline))

    def on_follower(self, msg):
        self.follower_state = msg.data
        if self.state == DRIVING and msg.data == "FAILED":
            self.fail("follower could not find the line")

    def fail(self, why):
        self.pub_enable.publish(Bool(data=False))
        self.set_led("red")
        self.go(FAILED, why)
        self.get_logger().error(f"MISSION FAILED: {why}")

    def tick(self):
        self.pub_state.publish(String(data=self.state))
        t = self.now()
        if self.state == WAIT_READY:
            ready = (self.have_img and self.have_js and all(c.service_is_ready() for c in self.led.values())
                     and self.cli_pp.service_is_ready() and t > 1.0)
            if ready:
                self.set_led("off")
                self.pub_enable.publish(Bool(data=True))
                self.go(DRIVING, "all nodes ready, follower enabled")
        elif self.state == DRIVING:
            if self.follower_state == "IDLE" and t - self.t_state > 2.0:
                self.pub_enable.publish(Bool(data=True))     # enable message lost -> resend
            if t - self.t_state > self.drive_timeout:
                self.fail(f"drive timeout {self.drive_timeout}s")
        elif self.state == LOADING:
            if t - self.t_state > self.load_timeout:
                self.fail(f"load timeout {self.load_timeout}s")


def main():
    rclpy.init()
    n = MissionManager()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
