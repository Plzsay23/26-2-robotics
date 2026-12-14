"""R3: waypoint Pick-and-Place for the simulated SO-101 (fixed cube position, no vision, no learning).

Waypoints are tool positions in the arm base frame (from robotics_final.layout); each is turned into
joint angles ONCE by IK (so101_kinematics), then the arm moves joint-space with a cubic polynomial
  q(t) = q0 + (q1-q0) * (3 s^2 - 2 s^3),  s = t/T     (zero velocity at both ends)

  pub /so101/waypoint_cmd     sensor_msgs/JointState   (through so101_mode_mux -> /so101/joint_command)
  sub /so101/joint_states     sensor_msgs/JointState
  sub /mission/load_cmd       std_msgs/Bool             start one pick-and-place (from the mission manager)
  srv /so101/pick_place/start std_srvs/Trigger          same, by hand
  pub /mission/loaded         std_msgs/Bool             True when the waypoint sequence has finished
  pub /so101/pick_place/state std_msgs/String

`/mission/loaded` only means "sequence executed"; whether the cube really is in the bin is judged
from the trial record (cube ground truth), see README.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from robotics_final import layout as L
from robotics_final.so101_kinematics import ALL_JOINTS, TCP_OFFSET, SO101Kinematics

GRIP_OPEN = 0.7       # rad: moving-jaw inner face ~35 mm from the fixed jaw (cube 25 mm)
GRIP_CLOSED = -0.15   # rad, beyond contact so the position drive keeps squeezing
GRIP_RELEASE = 0.3    # rad: just enough to let go inside the bin (a full 0.7 swing hits the bin wall)
# rest pose: arm raised over the cube side of the platform (FK tip ~ (0.09, 0.18, 0.16) in the base frame), away from the Duckiebot
HOME = {"shoulder_pan": -1.3, "shoulder_lift": -0.4, "elbow_flex": -0.2, "wrist_flex": 1.4, "wrist_roll": 0.0, "gripper": 0.0}


def build_waypoints(kin, log=print):
    """Returns list of (name, joint dict, duration s). Tool targets in the arm base frame."""
    cx, cy, cz = L.world_to_arm(L.CUBE_XY[0], L.CUBE_XY[1], L.CUBE_Z)
    bx, by = L.nominal_bin_center()
    bx, by, bz = L.world_to_arm(bx, by, L.BIN_FLOOR_Z)
    z_grasp = cz + 0.004
    z_above_cube = cz + 0.05
    z_carry = bz + 0.065          # cube bottom clears the bin wall top (wall 3 cm)
    z_release = bz + L.CUBE_SIZE / 2 + 0.012
    roll_cube = 0.0
    roll_bin = 0.0   # rolling the wrist while carrying dropped the cube (tried pi/2: 0/3)

    # pre_grasp / grasp use a TCP shifted 4 mm further toward the moving jaw: the fixed jaw then comes down
    # 4 mm beside the cube instead of exactly on its face (with zero clearance it landed on the cube edge);
    # closing the moving jaw pushes the cube onto the fixed jaw.
    kin_clear = SO101Kinematics(tcp=(TCP_OFFSET[0] - 0.004, TCP_OFFSET[1], TCP_OFFSET[2]))
    targets = [
        ("pre_grasp*", (cx, cy, z_above_cube), 1.0, roll_cube, GRIP_OPEN, 2.0),
        ("grasp*", (cx, cy, z_grasp), 1.0, roll_cube, GRIP_OPEN, 1.5),
        ("close", None, None, None, GRIP_CLOSED, 1.0),
        ("lift", (cx, cy, z_above_cube), 1.0, roll_cube, GRIP_CLOSED, 1.5),
        ("carry", (bx, by, z_carry), 0.3, roll_bin, GRIP_CLOSED, 2.5),
        ("lower", (bx, by, z_release), 0.6, roll_bin, GRIP_CLOSED, 1.5),
        ("release", None, None, None, GRIP_RELEASE, 1.0),
        ("retreat", (bx, by, z_carry), 0.3, roll_bin, GRIP_RELEASE, 1.5),
        ("home", "HOME", None, None, None, 2.0),
    ]
    wps, q = [], dict(HOME)
    q_seed = None
    log(f"cube (arm frame) = ({cx:.3f}, {cy:.3f}, {cz:.3f}), bin floor (arm frame) = ({bx:.3f}, {by:.3f}, {bz:.3f})")
    for name, pos, down, roll, grip, dur in targets:
        if pos == "HOME":
            q = dict(HOME)
        elif pos is not None:
            solver = kin_clear if name.endswith("*") else kin
            name = name.rstrip("*")
            qi, ep, eo = solver.ik_best(pos, down=down, roll=roll, prefer=q_seed)
            q = {**qi, "gripper": grip}
            q_seed = qi
            log(f"  {name:10s} tool=({pos[0]:.3f},{pos[1]:.3f},{pos[2]:.3f}) ik pos err {ep*1000:.1f} mm, "
                f"tilt {math.degrees(2*math.asin(min(1.0, eo/2))):.0f} deg")
        else:
            q = {**q, "gripper": grip}
        wps.append((name, dict(q), dur))
    return wps


class PickPlace(Node):
    def __init__(self):
        super().__init__("so101_pick_place", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.auto_start = self.declare_parameter("auto_start", False).value
        self.rate = self.declare_parameter("rate_hz", 50.0).value
        self.kin = SO101Kinematics()
        self.wps = build_waypoints(self.kin, log=lambda s: self.get_logger().info(s))
        self.get_logger().info("waypoint table [rad]: " + " | ".join(
            f"{n}: " + ",".join(f"{q[j]:+.2f}" for j in ALL_JOINTS) + f" ({d}s)" for n, q, d in self.wps))
        self.q_now = None
        self.busy = False
        self.seg = None
        self.pub = self.create_publisher(JointState, "/so101/waypoint_cmd", 10)
        self.pub_loaded = self.create_publisher(Bool, "/mission/loaded", 10)
        self.pub_state = self.create_publisher(String, "/so101/pick_place/state", 10)
        self.create_subscription(JointState, "/so101/joint_states", self.on_js, 10)
        self.create_subscription(Bool, "/mission/load_cmd", lambda m: m.data and self.start("load_cmd"), 10)
        self.create_service(Trigger, "/so101/pick_place/start", self.on_srv)
        self.create_timer(1.0 / self.rate, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_js(self, m):
        self.q_now = dict(zip(m.name, m.position))
        if self.auto_start and not self.busy and self.now() > 2.0:
            self.auto_start = False
            self.start("auto_start")

    def on_srv(self, req, res):
        res.success = self.start("service")
        res.message = "started" if res.success else "busy or no joint_states yet"
        return res

    def start(self, why):
        if self.busy or self.q_now is None:
            self.get_logger().warn(f"start ({why}) ignored: busy={self.busy} have_js={self.q_now is not None}")
            return False
        self.busy = True
        self.idx = 0
        self.q_from = {j: self.q_now.get(j, 0.0) for j in ALL_JOINTS}
        self.t0 = self.now()
        self.get_logger().info(f"pick-and-place start ({why})")
        return True

    def tick(self):
        if not self.busy:
            self.pub_state.publish(String(data="IDLE"))
            return
        name, q_to, dur = self.wps[self.idx]
        s = min(1.0, (self.now() - self.t0) / dur)
        b = 3 * s * s - 2 * s ** 3
        q = {j: self.q_from[j] + (q_to[j] - self.q_from[j]) * b for j in ALL_JOINTS}
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ALL_JOINTS)
        msg.position = [float(q[j]) for j in ALL_JOINTS]
        self.pub.publish(msg)
        self.pub_state.publish(String(data=name))
        if s >= 1.0:
            err = max(abs(self.q_now.get(j, 0) - q_to[j]) for j in ALL_JOINTS if j != "gripper") if self.q_now else -1
            self.get_logger().info(f"waypoint {self.idx}:{name} reached (max arm joint err {math.degrees(err):.1f} deg)")
            self.idx += 1
            self.q_from, self.t0 = dict(q_to), self.now()
            if self.idx >= len(self.wps):
                self.busy = False
                self.pub_loaded.publish(Bool(data=True))
                self.get_logger().info("sequence finished -> /mission/loaded")


def main():
    rclpy.init()
    n = PickPlace()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
