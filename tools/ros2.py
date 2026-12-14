"""Minimal `ros2`-like CLI for Windows using Isaac Sim's internal Humble rclpy (the bundled ros2cli needs
`netifaces`, which Isaac's python does not ship).

  run.bat tools\ros2.py topics                       topic list with types
  run.bat tools\ros2.py nodes | services
  run.bat tools\ros2.py echo /duckie/led_state [--once]
  run.bat tools\ros2.py hz /duckie/camera/image_raw
  run.bat tools\ros2.py call /duckie_led_control/green          (std_srvs/Trigger)
  run.bat tools\ros2.py cmd_vel 0.2 0.0 [seconds]               (geometry_msgs/Twist on /duckie/cmd_vel)
  run.bat tools\ros2.py wheels 4.0 0.0 [seconds]                (left/right rad/s on /duckie/wheels_cmd)
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rosidl_runtime_py import message_to_yaml
from rosidl_runtime_py.utilities import get_message


def wait_graph(n, secs=1.5):
    end = time.time() + secs
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    cmd, args = sys.argv[1], sys.argv[2:]
    rclpy.init()
    n = Node("ros2_tool")
    try:
        if cmd == "topics":
            wait_graph(n)
            for t, ty in sorted(n.get_topic_names_and_types()):
                print(f"{t:40s} {', '.join(ty)}")
        elif cmd == "nodes":
            wait_graph(n)
            for name, ns in sorted(n.get_node_names_and_namespaces()):
                print(f"{ns.rstrip('/')}/{name}")
        elif cmd == "services":
            wait_graph(n)
            for s, ty in sorted(n.get_service_names_and_types()):
                if not any(k in s for k in ("parameter", "/get_type_description")):
                    print(f"{s:40s} {', '.join(ty)}")
        elif cmd in ("echo", "hz"):
            topic = args[0]
            wait_graph(n)
            types = dict(n.get_topic_names_and_types()).get(topic)
            if not types:
                print(f"topic {topic} not found")
                return 1
            cls = get_message(types[0])
            stamps = []

            def cb(m):
                stamps.append(time.time())
                if cmd == "echo":
                    if types[0] == "sensor_msgs/msg/Image":
                        print(f"Image {m.width}x{m.height} {m.encoding} stamp={m.header.stamp.sec}.{m.header.stamp.nanosec:09d}")
                    else:
                        print(message_to_yaml(m) + "---")
            n.create_subscription(cls, topic, cb, 10)
            once = "--once" in args
            t_end = time.time() + (5.0 if cmd == "hz" else 1e9)
            while time.time() < t_end and not (once and stamps):
                rclpy.spin_once(n, timeout_sec=0.1)
            if cmd == "hz":
                if len(stamps) > 1:
                    print(f"{topic}: average rate {(len(stamps) - 1) / (stamps[-1] - stamps[0]):.2f} Hz over {len(stamps)} msgs")
                else:
                    print(f"{topic}: no messages")
        elif cmd == "call":
            from std_srvs.srv import Trigger
            cli = n.create_client(Trigger, args[0])
            if not cli.wait_for_service(timeout_sec=5.0):
                print(f"service {args[0]} not available")
                return 1
            fut = cli.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(n, fut, timeout_sec=5.0)
            r = fut.result()
            print(f"success={r.success} message={r.message!r}" if r else "no response")
        elif cmd in ("cmd_vel", "wheels"):
            from geometry_msgs.msg import Twist
            from std_msgs.msg import Float64MultiArray
            a, b = float(args[0]), float(args[1])
            secs = float(args[2]) if len(args) > 2 else 2.0
            if cmd == "cmd_vel":
                pub = n.create_publisher(Twist, "/duckie/cmd_vel", 10)
                msg = Twist()
                msg.linear.x, msg.angular.z = a, b
                stop = Twist()
            else:
                pub = n.create_publisher(Float64MultiArray, "/duckie/wheels_cmd", 10)
                msg, stop = Float64MultiArray(data=[a, b]), Float64MultiArray(data=[0.0, 0.0])
            wait_graph(n, 1.0)
            t_end = time.time() + secs
            while time.time() < t_end:
                pub.publish(msg)
                rclpy.spin_once(n, timeout_sec=0.05)
            pub.publish(stop)
            print(f"sent {cmd} ({a}, {b}) for {secs} s, then stop")
        else:
            print(__doc__)
            return 1
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
