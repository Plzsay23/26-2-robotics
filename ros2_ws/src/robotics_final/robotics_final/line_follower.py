"""R2: camera-only line following with stop-line docking.

Input : /duckie/camera/image_raw (sensor_msgs/Image, rgb8)   <- the ONLY input used for driving
Output: /duckie/cmd_vel (geometry_msgs/Twist)
        /mission/arrived (std_msgs/Bool, True once per run)  after stopping at the red stop line
        /duckie/follower/state (std_msgs/String)
Enable: /duckie/follower/enable (std_msgs/Bool)  (param auto_start=True starts right away)

Rules
  * black line  = low V, low S pixels inside the lower ROI; e = cx - W/2 [px]; w = -k_p*e - k_d*de/dt
  * forward speed shrinks with |e|; slower once the red stop line is in view
  * stop line   = red pixels (two hue bands); stop when its centre row reaches stop_row_frac*H
  * line lost   = too few black pixels -> NEVER drive forward: rotate in place toward the side
                  the line was last seen, give up and stop after search_timeout seconds
"""
import math
import os

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

FOLLOW, SEARCH, ARRIVED, IDLE, FAILED = "FOLLOW", "SEARCH", "ARRIVED", "IDLE", "FAILED"


class LineFollower(Node):
    def __init__(self):
        super().__init__("line_follower", parameter_overrides=[Parameter("use_sim_time", value=True)])
        P = self.declare_parameter
        self.p = {
            "v_nom": P("v_nom", 0.18).value,              # m/s on a centred line
            "v_min": P("v_min", 0.06).value,              # m/s at large error
            "v_approach": P("v_approach", 0.08).value,    # m/s once the stop line is visible
            "k_p": P("k_p", 0.012).value,                 # rad/s per pixel (320 px wide image)
            "k_d": P("k_d", 0.0006).value,                # rad/s per (pixel/s)
            "w_max": P("w_max", 2.5).value,
            "roi_top": P("roi_top", 0.55).value,          # ROI = rows [roi_top*H, H)
            "black_v_max": P("black_v_max", 140).value,
            "black_s_max": P("black_s_max", 70).value,
            "min_line_px": P("min_line_px", 300).value,        # real line: thousands of px; noise/own body edge: < 100
            "reacquire_frames": P("reacquire_frames", 3).value,  # consecutive detections needed to leave SEARCH
            "red_s_min": P("red_s_min", 120).value,
            "red_v_min": P("red_v_min", 70).value,
            "min_red_px": P("min_red_px", 60).value,
            "red_col_band": P("red_col_band", 0.25).value,   # ignore red in the outer 25 % columns
            "stop_row_frac": P("stop_row_frac", 0.80).value,
            "w_search": P("w_search", 1.2).value,
            "search_timeout": P("search_timeout", 6.0).value,
            "auto_start": P("auto_start", True).value,
            "debug_dir": P("debug_dir", "").value,
            "debug_every": P("debug_every", 0.5).value,
        }
        self.state = FOLLOW if self.p["auto_start"] else IDLE
        self.last_e = 0.0
        self.last_t = None
        self.last_side = 1.0          # +1: line was last seen on the left, -1: right
        self.search_t0 = None
        self.seen = 0                 # consecutive frames with a line while searching
        self.last_dbg = -1e9
        self.n_frames = 0
        if self.p["debug_dir"]:
            os.makedirs(self.p["debug_dir"], exist_ok=True)

        self.pub_cmd = self.create_publisher(Twist, "/duckie/cmd_vel", 10)
        self.pub_arrived = self.create_publisher(Bool, "/mission/arrived", 10)
        self.pub_state = self.create_publisher(String, "/duckie/follower/state", 10)
        self.create_subscription(Image, "/duckie/camera/image_raw", self.on_image, 2)
        self.create_subscription(Bool, "/duckie/follower/enable", self.on_enable, 10)
        self.get_logger().info(f"line follower ready, state={self.state}, params={self.p}")

    # ------------------------------------------------------------------
    def on_enable(self, msg):
        if msg.data and self.state in (IDLE, FAILED):
            self.state, self.search_t0 = FOLLOW, None
            self.get_logger().info("enabled -> FOLLOW")
        elif not msg.data:
            self.state = IDLE
            self.send(0.0, 0.0)

    def send(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub_cmd.publish(t)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------
    def detect(self, rgb):
        """Returns (line_cx or None, n_line_px, red_row or None, n_red_px, masks)."""
        H, W = rgb.shape[:2]
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        y0 = int(self.p["roi_top"] * H)
        black = ((v < self.p["black_v_max"]) & (s < self.p["black_s_max"])).astype(np.uint8)
        black[:y0] = 0
        red = (((h < 10) | (h > 170)) & (s > self.p["red_s_min"]) & (v > self.p["red_v_min"])).astype(np.uint8)
        # the stop line crosses the guide line, so only look at the central columns
        # (keeps the red cube beside the track from triggering a stop)
        c0, c1 = int(self.p["red_col_band"] * W), int((1 - self.p["red_col_band"]) * W)
        red[:, :c0] = 0
        red[:, c1:] = 0
        n_line = int(black.sum())
        cx = None
        if n_line >= self.p["min_line_px"]:
            # weight the lower rows more: they are closest to the robot
            ys, xs = np.nonzero(black)
            wts = (ys - y0 + 1).astype(np.float32)
            cx = float((xs * wts).sum() / wts.sum())
        n_red = int(red.sum())
        red_row = None
        if n_red >= self.p["min_red_px"]:
            ys, _ = np.nonzero(red)
            red_row = float(ys.mean())
        return cx, n_line, red_row, n_red, black, red, y0

    def on_image(self, msg):
        self.n_frames += 1
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        H, W = rgb.shape[:2]
        t = self.now()
        cx, n_line, red_row, n_red, black, red, y0 = self.detect(rgb)
        v = w = 0.0
        e = None

        if self.state == FOLLOW or self.state == SEARCH:
            if red_row is not None and red_row >= self.p["stop_row_frac"] * H:
                self.state = ARRIVED
                self.send(0.0, 0.0)
                self.pub_arrived.publish(Bool(data=True))
                self.get_logger().info(f"stop line reached (row {red_row:.0f}/{H}) -> ARRIVED, /mission/arrived")
            elif cx is not None and self.state == SEARCH and self.seen + 1 < self.p["reacquire_frames"]:
                # line seen while searching: confirm it on a few frames before driving (keep turning slowly)
                self.seen += 1
                w = 0.5 * self.p["w_search"] * self.last_side
                e = cx - W / 2.0
            elif cx is not None:
                if self.state == SEARCH:
                    self.get_logger().info(f"line re-acquired after {t - self.search_t0:.1f} s -> FOLLOW")
                self.state, self.search_t0, self.seen = FOLLOW, None, 0
                e = cx - W / 2.0
                dt = (t - self.last_t) if self.last_t is not None else 0.0
                de = (e - self.last_e) / dt if dt > 1e-3 else 0.0
                w = -self.p["k_p"] * e - self.p["k_d"] * de
                w = max(-self.p["w_max"], min(self.p["w_max"], w))
                frac = min(1.0, abs(e) / (W / 2.0))
                v = self.p["v_nom"] - (self.p["v_nom"] - self.p["v_min"]) * frac
                if red_row is not None:
                    v = min(v, self.p["v_approach"])
                self.last_e, self.last_t = e, t
                self.last_side = 1.0 if e < 0 else -1.0
            else:
                # line lost: never go forward
                self.seen = 0
                if self.state != SEARCH:
                    self.state, self.search_t0 = SEARCH, t
                    self.get_logger().warn("line lost -> SEARCH (rotate in place)")
                if t - self.search_t0 > self.p["search_timeout"]:
                    self.state = FAILED
                    self.get_logger().error("line not found -> FAILED (stopped)")
                else:
                    w = self.p["w_search"] * self.last_side
            if self.state in (FOLLOW, SEARCH):
                self.send(v, w)
            elif self.state == FAILED:
                self.send(0.0, 0.0)
        self.pub_state.publish(String(data=self.state))

        if self.p["debug_dir"] and t - self.last_dbg >= self.p["debug_every"]:
            self.last_dbg = t
            dbg = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR).copy()
            dbg[black > 0] = (255, 0, 255)
            dbg[red > 0] = (0, 255, 255)
            cv2.line(dbg, (0, y0), (W, y0), (0, 200, 0), 1)
            cv2.line(dbg, (0, int(self.p["stop_row_frac"] * H)), (W, int(self.p["stop_row_frac"] * H)), (0, 0, 255), 1)
            cv2.line(dbg, (W // 2, y0), (W // 2, H), (255, 255, 255), 1)
            if cx is not None:
                cv2.circle(dbg, (int(cx), H - 10), 5, (0, 255, 0), -1)
            cv2.putText(dbg, f"{self.state} e={e if e is None else round(e)} v={v:.2f} w={w:+.2f}",
                        (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
            cv2.imwrite(os.path.join(self.p["debug_dir"], f"dbg_{t:07.2f}.png"), dbg)


def main():
    rclpy.init()
    n = LineFollower()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.send(0.0, 0.0)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
