"""Isaac Sim scene + ROS 2 interfaces for the Duckiebot (and, later, SO-101).

ROS 2 interface (Duckiebot side):
  sub  /duckie/cmd_vel            geometry_msgs/Twist          high level: linear.x [m/s], angular.z [rad/s]
  sub  /duckie/wheels_cmd         std_msgs/Float64MultiArray   low level: [left, right] wheel speed [rad/s]
  pub  /duckie/camera/image_raw   sensor_msgs/Image (rgb8)     front camera, ~15 Hz
  srv  /duckie_led_control/red|green|blue|off   std_srvs/Trigger
  pub  /duckie/led_state          std_msgs/String
  pub  /duckie/wheels_cmd_executed std_msgs/Float64MultiArray  wheel targets actually applied [rad/s]
  pub  /clock                     rosgraph_msgs/Clock          simulation time (nodes may use use_sim_time)
  pub  /sim/duckie_gt_pose        geometry_msgs/Pose2D         ground truth, EVALUATION ONLY (never used for driving)

Usage:
  run.bat sim\run_sim.py                     (GUI)
  run.bat sim\run_sim.py --headless --duration 60 --log logs\run.csv
"""
import argparse
import csv
import math
import os
import sys
import time

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--duration", type=float, default=0.0, help="stop after N sim seconds (0 = run forever)")
parser.add_argument("--start", type=float, nargs=3, default=[0.15, 0.0, 0.0], metavar=("X", "Y", "YAW_DEG"))
parser.add_argument("--log", default="", help="CSV log of ground-truth pose and wheel commands")
parser.add_argument("--snap", default="", help="save camera frames to this folder every --snap-every s")
parser.add_argument("--snap-every", type=float, default=1.0)
parser.add_argument("--cam-res", type=int, nargs=2, default=[320, 240])
parser.add_argument("--arm", action="store_true", help="add the loading zone: platform, SO-101, cube")
parser.add_argument("--dock-bot", action="store_true", help="spawn the Duckiebot already parked at the nominal dock pose")
parser.add_argument("--arm-home", type=float, nargs=6, default=None, help="initial SO-101 joint targets [rad]")
parser.add_argument("--view", type=float, nargs=6, default=[1.25, 0.62, 0.42, 1.58, 0.98, 0.05],
                    metavar=("EX", "EY", "EZ", "TX", "TY", "TZ"), help="overview camera eye and target (saved with --snap)")
parser.add_argument("--record", default="", help="write a demo video (mp4, 30 fps of SIM time = real-time playback)")
parser.add_argument("--rec-eye", type=float, nargs=6, default=[0.7, -1.3, 1.5, 1.2, 0.5, 0.0],
                    metavar=("EX", "EY", "EZ", "TX", "TY", "TZ"), help="main recording camera eye and target")
parser.add_argument("--realtime", type=float, default=1.0, help="sim/wall speed ratio cap (0 = as fast as possible)")
args = parser.parse_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": args.headless, "width": 1280, "height": 720})

from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.ros2.bridge")
for _ in range(5):
    app.update()

import numpy as np
import omni.usd
import rclpy
import rclpy.executors
from geometry_msgs.msg import Pose2D, Twist
from rosgraph_msgs.msg import Clock
from isaacsim.core.api import World
from isaacsim.core.api.objects import GroundPlane
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.sensors.camera import Camera
from pxr import Gf, Sdf, UsdGeom
from sensor_msgs.msg import Image, JointState
from geometry_msgs.msg import Pose
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

import duckiebot as db
import track
from robotics_final import layout as L
from robotics_final.so101_kinematics import ALL_JOINTS as ARM_JOINTS

PHYS_DT = 1.0 / 120.0
RENDER_DT = 1.0 / 30.0
CMD_TIMEOUT = 0.5
LED_COLORS = {"off": (0.1, 0.1, 0.1), "red": (1.0, 0.05, 0.05), "green": (0.05, 1.0, 0.1), "blue": (0.1, 0.2, 1.0)}

world = World(stage_units_in_meters=1.0, physics_dt=PHYS_DT, rendering_dt=RENDER_DT)
stage = omni.usd.get_context().get_stage()
GroundPlane("/World/Floor", size=20.0, color=np.array([0.78, 0.78, 0.76]))
track.build(stage)
sx, sy, syaw = (L.DOCK_X, L.DOCK_Y, L.DOCK_YAW_DEG) if args.dock_bot else args.start
info = db.build(stage, pos=(sx, sy), yaw=math.radians(syaw))

cam = Camera(prim_path=info["camera"], resolution=tuple(args.cam_res),
             translation=np.array(db.CAM_LOCAL), orientation=np.array(db.camera_quat_world_convention()))
cam_prim = UsdGeom.Camera(stage.GetPrimAtPath(info["camera"]))
cam_prim.GetFocalLengthAttr().Set(db.CAM_FOCAL)
cam_prim.GetClippingRangeAttr().Set(Gf.Vec2f(0.01, 100.0))

bot = world.scene.add(SingleArticulation(prim_path=info["chassis"], name="duckiebot"))
arm = cube = None
if args.arm:
    import arm_scene
    from isaacsim.core.prims import SingleRigidPrim
    ainfo = arm_scene.build(stage, world)
    arm = world.scene.add(SingleArticulation(prim_path=ainfo["arm_root"], name="so101"))
    cube = SingleRigidPrim(ainfo["cube"], name="cube_rb")
    from pxr import Usd as _Usd
    _links = {p.GetName(): str(p.GetPath()) for p in _Usd.PrimRange(stage.GetPrimAtPath("/World/SO101"))
              if p.GetName() in ("gripper_frame_link", "base_link")}
    tool_rb = SingleRigidPrim(_links["gripper_frame_link"], name="tool_rb")
    base_rb = SingleRigidPrim(_links["base_link"], name="base_rb")
def look_cam(path, eye_target, res, focal=18.0):
    ex, ey, ez, tx, ty, tz = eye_target
    vc = UsdGeom.Camera.Define(stage, path)
    vc.CreateFocalLengthAttr(focal)
    vc.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    look = Gf.Matrix4d().SetLookAt(Gf.Vec3d(ex, ey, ez), Gf.Vec3d(tx, ty, tz), Gf.Vec3d(0, 0, 1)).GetInverse()
    UsdGeom.Xformable(vc).AddTransformOp().Set(look)
    return Camera(prim_path=path, resolution=res)


view_cam = None
if args.snap or args.record:
    view_cam = look_cam("/World/ViewCam", args.view, (1280, 720) if args.record else (640, 480))
rec_cam = look_cam("/World/RecCam", args.rec_eye, (1280, 720)) if args.record else None
if not args.headless:
    # GUI: start the viewport looking over the whole track and the loading zone
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=np.array([0.2, -0.9, 1.6]), target=np.array([1.0, 0.6, 0.0]), camera_prim_path="/OmniverseKit_Persp")
world.reset()
if view_cam is not None:
    view_cam.initialize()
if rec_cam is not None:
    rec_cam.initialize()
arm_idx, arm_target = [], {}
if arm is not None:
    print("[sim] so101 root:", ainfo["arm_root"], "dofs:", arm.dof_names, flush=True)
    bp, bq = base_rb.get_world_pose()
    print("[sim] so101 base_link world pose:", np.round(bp, 4), np.round(bq, 4), flush=True)
    arm_idx = [arm.get_dof_index(n) for n in ARM_JOINTS]
    home = args.arm_home if args.arm_home else [0.0] * 6
    arm_target = dict(zip(ARM_JOINTS, home))
    arm.set_joint_positions(np.array(home), joint_indices=np.array(arm_idx))
cam.initialize()
dof_idx = [bot.get_dof_index(n) for n in info["wheel_joints"]]
print("[sim] duckiebot dofs:", bot.dof_names, dof_idx, flush=True)

led_shader = stage.GetPrimAtPath(info["led_material"])


def set_led(color):
    c = LED_COLORS[color]
    led_shader.GetAttribute("inputs:diffuseColor").Set(Gf.Vec3f(*c))
    led_shader.GetAttribute("inputs:emissiveColor").Set(Gf.Vec3f(*(v * 1.5 for v in c)) if color != "off" else Gf.Vec3f(0, 0, 0))


# ------------------------------------------------------------------ ROS 2
rclpy.init()
node = rclpy.create_node("duckie_sim")
state = {"wl": 0.0, "wr": 0.0, "t_cmd": -1e9, "led": "off", "src": "none"}


def on_cmd_vel(msg):
    v, w = msg.linear.x, msg.angular.z
    L, r = db.WHEEL_BASE, db.WHEEL_RADIUS
    state["wl"] = (v - L * w / 2.0) / r
    state["wr"] = (v + L * w / 2.0) / r
    state["t_cmd"] = sim_time()
    state["src"] = "cmd_vel"


def on_wheels(msg):
    if len(msg.data) >= 2:
        state["wl"], state["wr"] = float(msg.data[0]), float(msg.data[1])
        state["t_cmd"] = sim_time()
        state["src"] = "wheels_cmd"


def make_led_cb(color):
    def cb(req, res):
        state["led"] = color
        set_led(color)
        res.success = True
        res.message = f"LED {color}"
        node.get_logger().info(f"LED -> {color}")
        return res
    return cb


node.create_subscription(Twist, "/duckie/cmd_vel", on_cmd_vel, 10)
node.create_subscription(Float64MultiArray, "/duckie/wheels_cmd", on_wheels, 10)
for c in ("red", "green", "blue", "off"):
    node.create_service(Trigger, f"/duckie_led_control/{c}", make_led_cb(c))
pub_img = node.create_publisher(Image, "/duckie/camera/image_raw", 2)
pub_led = node.create_publisher(String, "/duckie/led_state", 10)
pub_exec = node.create_publisher(Float64MultiArray, "/duckie/wheels_cmd_executed", 10)
pub_gt = node.create_publisher(Pose2D, "/sim/duckie_gt_pose", 10)
pub_clock = node.create_publisher(Clock, "/clock", 10)
state["mission"] = "-"
node.create_subscription(String, "/mission/state", lambda m: state.__setitem__("mission", m.data), 10)
if arm is not None:
    def on_arm_cmd(msg):
        for n, q in zip(msg.name, msg.position):
            if n in arm_target:
                arm_target[n] = float(q)
    node.create_subscription(JointState, "/so101/joint_command", on_arm_cmd, 10)
    pub_js = node.create_publisher(JointState, "/so101/joint_states", 10)
    pub_cube = node.create_publisher(Pose, "/sim/cube_gt_pose", 10)
executor = rclpy.executors.SingleThreadedExecutor()
executor.add_node(node)

# ------------------------------------------------------------------ loop
csv_f = csv_w = None
if args.log:
    os.makedirs(os.path.dirname(os.path.abspath(args.log)), exist_ok=True)
    csv_f = open(args.log, "w", newline="", buffering=1)  # line-buffered: survives a hard kill
    csv_w = csv.writer(csv_f)
    csv_w.writerow(["t", "x", "y", "yaw_deg", "lat_err", "wl_cmd", "wr_cmd", "wl_act", "wr_act", "src", "led", "cube_x", "cube_y", "cube_z", "tool_x", "tool_y", "tool_z", "q_arm"])
if args.snap:
    os.makedirs(args.snap, exist_ok=True)


def sim_time():
    return world.current_time


def gt_pose():
    p, q = bot.get_world_pose()
    w, x, y, z = q
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return float(p[0]), float(p[1]), yaw


set_led("off")
import cv2
writer = None
last_rgb = None
if args.record:
    os.makedirs(os.path.dirname(os.path.abspath(args.record)), exist_ok=True)
    # numbered JPEG frames (survive a hard kill); tools/frames_to_mp4.py joins them at the end
    rec_dir = os.path.splitext(args.record)[0] + "_frames"
    os.makedirs(rec_dir, exist_ok=True)
    writer = {"dir": rec_dir, "n": 0}
    print("[sim] recording frames ->", rec_dir, flush=True)
LED_BGR = {"off": (90, 90, 90), "red": (40, 40, 230), "green": (60, 200, 60), "blue": (230, 120, 40)}


def grab(c):
    v = c.get_rgba() if c is not None else None
    return cv2.cvtColor(v[:, :, :3].astype(np.uint8), cv2.COLOR_RGB2BGR) if v is not None and v.size else None


def inset(canvas, img, x, y, w, h, label):
    if img is None:
        return
    canvas[y:y + h, x:x + w] = cv2.resize(img, (w, h))
    cv2.rectangle(canvas, (x - 2, y - 2), (x + w + 1, y + h + 1), (255, 255, 255), 2)
    cv2.rectangle(canvas, (x, y), (x + 8 + 9 * len(label), y + 22), (0, 0, 0), -1)
    cv2.putText(canvas, label, (x + 4, y + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)


def write_frame(t):
    over, close = grab(rec_cam), grab(view_cam)
    loading = state["mission"] in ("ARRIVED", "LOADING", "DONE")
    main, small, small_label = (close, over, "Overview") if loading else (over, close, "Loading zone")
    if main is None:
        return
    f = cv2.resize(main, (1280, 720))
    inset(f, last_rgb, 1280 - 336, 16, 320, 240, "Duckiebot camera (line following input)")
    inset(f, small, 1280 - 336, 280, 320, 180, small_label)
    cv2.rectangle(f, (0, 0), (600, 74), (0, 0, 0), -1)
    cv2.putText(f, "Isaac Sim 5.1 + ROS 2 | Duckiebot + SO-101 | 1x speed", (12, 26),
                cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(f, f"t = {t:5.1f} s   mission: {state['mission']}   LED:", (12, 58),
                cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.circle(f, (452, 52), 10, LED_BGR.get(state["led"], (90, 90, 90)), -1)
    cv2.putText(f, state["led"], (470, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.imwrite(os.path.join(writer["dir"], f"{writer['n']:06d}.jpg"), f, [cv2.IMWRITE_JPEG_QUALITY, 92])
    writer["n"] += 1


world.play()
wall0 = time.time()
last_img = last_snap = last_log = last_js = -1e9
frame = 0
print("[sim] running", flush=True)
while app.is_running():
    world.step(render=True)
    t = sim_time()
    ck = Clock()
    ck.clock.sec = int(t)
    ck.clock.nanosec = int((t - int(t)) * 1e9)
    pub_clock.publish(ck)
    for _ in range(50):  # drain every pending callback, not just one per step
        executor.spin_once(timeout_sec=0.0)

    if t - state["t_cmd"] > CMD_TIMEOUT:
        state["wl"] = state["wr"] = 0.0
    bot.apply_action(ArticulationAction(joint_velocities=np.array([state["wl"], state["wr"]]), joint_indices=np.array(dof_idx)))
    if arm is not None:
        arm.apply_action(ArticulationAction(joint_positions=np.array([arm_target[n] for n in ARM_JOINTS]), joint_indices=np.array(arm_idx)))
        if t - last_js >= 1.0 / 30.0:
            last_js = t
            js = JointState()
            js.header.stamp = node.get_clock().now().to_msg()
            js.name = list(ARM_JOINTS)
            js.position = [float(v) for v in arm.get_joint_positions()[arm_idx]]
            js.velocity = [float(v) for v in arm.get_joint_velocities()[arm_idx]]
            pub_js.publish(js)
            cp, cq = cube.get_world_pose()
            cm = Pose()
            cm.position.x, cm.position.y, cm.position.z = (float(v) for v in cp)
            cm.orientation.w, cm.orientation.x, cm.orientation.y, cm.orientation.z = (float(v) for v in cq)
            pub_cube.publish(cm)

    if t - last_img >= 1.0 / 15.0:
        last_img = t
        rgba = cam.get_rgba()
        if rgba is not None and rgba.size:
            rgb = np.ascontiguousarray(rgba[:, :, :3].astype(np.uint8))
            m = Image()
            m.header.stamp = node.get_clock().now().to_msg()
            m.header.frame_id = "duckie_camera"
            m.height, m.width = rgb.shape[0], rgb.shape[1]
            m.encoding = "rgb8"
            m.step = m.width * 3
            m.data = rgb.tobytes()
            pub_img.publish(m)
            last_rgb = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            if args.snap and t - last_snap >= args.snap_every:
                last_snap = t
                cv2.imwrite(os.path.join(args.snap, f"cam_{t:07.2f}.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                if view_cam is not None:
                    v = view_cam.get_rgba()
                    if v is not None and v.size:
                        cv2.imwrite(os.path.join(args.snap, f"view_{t:07.2f}.png"), cv2.cvtColor(v[:, :, :3].astype(np.uint8), cv2.COLOR_RGB2BGR))
        pub_led.publish(String(data=state["led"]))
        x, y, yaw = gt_pose()
        pub_gt.publish(Pose2D(x=x, y=y, theta=yaw))
        pub_exec.publish(Float64MultiArray(data=[state["wl"], state["wr"]]))

    if writer is not None:
        write_frame(t)

    if csv_w is not None and t - last_log >= 0.1:
        last_log = t
        x, y, yaw = gt_pose()
        csv_w.writerow([f"{t:.2f}", f"{x:.4f}", f"{y:.4f}", f"{math.degrees(yaw):.1f}",
                        f"{track.lateral_error(x, y):.4f}", f"{state['wl']:.3f}", f"{state['wr']:.3f}", *[f"{v:.3f}" for v in bot.get_joint_velocities()[dof_idx]], state["src"], state["led"], *([f"{v:.4f}" for v in cube.get_world_pose()[0]] if cube is not None else ["", "", ""]),
                        *([f"{v:.4f}" for v in tool_rb.get_world_pose()[0]] if cube is not None else ["", "", ""]),
                        " ".join(f"{v:.4f}" for v in arm.get_joint_positions()[arm_idx]) if arm is not None else ""])

    if args.realtime > 0:
        ahead = t / args.realtime - (time.time() - wall0)
        if ahead > 0:
            time.sleep(ahead)
    if args.duration and t >= args.duration:
        break

x, y, yaw = gt_pose()
print(f"[sim] end t={sim_time():.2f} pose=({x:.3f},{y:.3f},{math.degrees(yaw):.1f}deg)", flush=True)
if csv_f:
    csv_f.close()
if writer is not None:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
    from frames_to_mp4 import join
    join(writer["dir"], args.record, 1.0 / RENDER_DT)
node.destroy_node()
rclpy.shutdown()
sys.stdout.flush()
# SimulationApp.close() sometimes hangs after "Shutting Down" in headless runs; exit hard.
os._exit(0)
