"""R4 check: does the simulated SO-101 follow the teleop command? (direction, error, lag)

Listens to /so101/teleop_cmd and /so101/joint_states for `duration` seconds (sim time) and prints, per joint,
the correlation of command vs. measured motion (sign = same direction), RMS error and best-fit lag.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from robotics_final.so101_kinematics import ALL_JOINTS


class TeleopCheck(Node):
    def __init__(self):
        super().__init__("teleop_check", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.duration = self.declare_parameter("duration", 20.0).value
        self.cmd, self.js = [], []
        self.t0 = None
        self.create_subscription(JointState, "/so101/teleop_cmd", lambda m: self.rec(self.cmd, m), 50)
        self.create_subscription(JointState, "/so101/joint_states", lambda m: self.rec(self.js, m), 50)
        self.create_timer(0.5, self.check_done)
        self.done = False

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def rec(self, buf, m):
        t = self.now()
        if self.t0 is None and buf is self.cmd:
            self.t0 = t
        if self.t0 is not None:
            d = dict(zip(m.name, m.position))
            buf.append((t, [d[j] for j in ALL_JOINTS]))

    def check_done(self):
        if self.done or self.t0 is None or self.now() - self.t0 < self.duration:
            return
        self.done = True
        tc = np.array([t for t, _ in self.cmd]); qc = np.array([q for _, q in self.cmd])
        tj = np.array([t for t, _ in self.js]); qj = np.array([q for _, q in self.js])
        ok_all = True
        for k, j in enumerate(ALL_JOINTS):
            c = np.interp(tj, tc, qc[:, k])
            m = qj[:, k]
            # direction check: correlation of the two position signals (same direction -> close to +1)
            corr = float(np.corrcoef(c, m)[0, 1]) if np.std(c) > 1e-4 else float("nan")
            rms = float(np.sqrt(np.mean((c - m) ** 2)))
            lags = np.arange(0, 0.5, 0.02)
            errs = [np.sqrt(np.mean((np.interp(tj - L, tc, qc[:, k]) - m) ** 2)) for L in lags]
            lag = float(lags[int(np.argmin(errs))])
            same_dir = corr > 0.5 if not math.isnan(corr) else True
            ok_all &= same_dir
            print(f"[TELEOP] {j:13s} corr={corr:+.2f} rms={math.degrees(rms):5.1f} deg lag={lag*1000:4.0f} ms "
                  f"{'same direction' if same_dir else 'WRONG DIRECTION'}", flush=True)
        print(f"TELEOP CHECK {'PASS' if ok_all else 'FAIL'} ({len(self.cmd)} cmds, {len(self.js)} states)", flush=True)


def main():
    rclpy.init()
    n = TeleopCheck()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
