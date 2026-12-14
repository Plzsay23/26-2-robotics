"""Smoke test: headless Isaac Sim 5.1 + ROS 2 bridge + rclpy in the same process + camera frame to PNG."""
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "width": 640, "height": 480})

from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.ros2.bridge")
for _ in range(5):
    app.update()

import numpy as np
import rclpy
from std_msgs.msg import String
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.sensors.camera import Camera
import cv2

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
world.scene.add(DynamicCuboid(prim_path="/World/cube", name="cube", position=np.array([0.5, 0, 0.1]),
                              scale=np.array([0.1, 0.1, 0.1]), color=np.array([1.0, 0, 0])))
cam = Camera(prim_path="/World/cam", position=np.array([0.0, 0.0, 0.3]), resolution=(320, 240),
             orientation=np.array([1.0, 0, 0, 0]))
world.reset()
cam.initialize()

rclpy.init()
node = rclpy.create_node("smoke")
pub = node.create_publisher(String, "smoke", 10)

for i in range(60):
    world.step(render=True)
    pub.publish(String(data=f"step {i}"))

rgba = cam.get_rgba()
out = os.path.join(os.path.dirname(__file__), "..", "logs", "smoke.png")
os.makedirs(os.path.dirname(out), exist_ok=True)
if rgba is not None and rgba.size:
    cv2.imwrite(out, cv2.cvtColor(rgba[:, :, :3].astype(np.uint8), cv2.COLOR_RGB2BGR))
    print("[smoke] frame", rgba.shape, "->", os.path.abspath(out), flush=True)
else:
    print("[smoke] no frame", flush=True)
print("[smoke] topics:", node.get_topic_names_and_types(), flush=True)
node.destroy_node()
rclpy.shutdown()
app.close()
