"""SO-101 forward / inverse kinematics straight from the URDF (numpy only).

FK : product of homogeneous transforms  T = prod_i  T_origin_i(xyz, rpy) * R_axis_i(q_i)
IK : damped least squares on a numerical Jacobian, for gripper position (+ optional "point down" constraint)

Frames: base_link of the arm; tool = gripper_frame_link (between the jaws, ~ the grasp point).
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
ALL_JOINTS = ARM_JOINTS + ["gripper"]
DEFAULT_URDF = os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "assets", "SO-ARM100",
                            "Simulation", "SO101", "so101_new_calib.urdf")


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, q):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def homog(R, p):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


# Grasp point (TCP) in the gripper_frame_link frame. From the STL meshes: gripper_frame_link sits on the
# inner face of the FIXED jaw; a cube held against that face has its centre 12.5 mm toward the moving jaw
# (tool -x) and ~5 mm back from the finger tips (tool -z). See docs/so101_notes.md.
TCP_OFFSET = (-0.0125, 0.0, -0.005)


class SO101Kinematics:
    def __init__(self, urdf=DEFAULT_URDF, tip="gripper_frame_link", tcp=TCP_OFFSET):
        root = ET.parse(os.path.abspath(urdf)).getroot()
        joints = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
            ax = j.find("axis")
            lim = j.find("limit")
            joints[j.find("child").get("link")] = {
                "name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
                "T": homog(rpy_matrix(*rpy), np.array(xyz)),
                "axis": [float(v) for v in ax.get("xyz").split()] if ax is not None else [0, 0, 1],
                "lim": (float(lim.get("lower")), float(lim.get("upper"))) if lim is not None else None,
            }
        chain, link = [], tip
        while link in joints:
            chain.append(joints[link])
            link = joints[link]["parent"]
        self.chain = list(reversed(chain))
        self.limits = {j["name"]: j["lim"] for j in self.chain if j["type"] == "revolute"}
        self.T_tcp = homog(np.eye(3), np.array(tcp))

    def fk_tcp(self, q):
        """4x4 base -> grasp point (TCP)."""
        return self.fk(q) @ self.T_tcp

    def fk(self, q):
        """q: dict joint->rad (missing joints = 0). Returns 4x4 base->tip (gripper_frame_link)."""
        T = np.eye(4)
        for j in self.chain:
            T = T @ j["T"]
            if j["type"] == "revolute":
                T = T @ homog(axis_angle(j["axis"], q.get(j["name"], 0.0)), np.zeros(3))
        return T

    def ik(self, target_pos, q0, down=1.0, iters=300, tol=1e-4, roll=0.0):
        """Solve shoulder_pan..wrist_flex (wrist_roll fixed to `roll`) so the tool is at target_pos.
        down = weight of the soft constraint "tool z-axis == -base z" (gripper pointing down); 0 disables it.
        Returns (q, position error [m], pointing error [norm of axis difference])."""
        names = ARM_JOINTS[:4]
        q = dict(q0)
        q["wrist_roll"] = roll
        x = np.array([q[n] for n in names], float)
        lam = 0.02
        for _ in range(iters):
            err = self._err(q, target_pos, down)
            if np.linalg.norm(err[:3]) < tol and (not down or np.linalg.norm(err[3:]) < 1e-3 * down):
                break
            J = np.zeros((len(err), len(names)))
            for k, n in enumerate(names):
                qq = dict(q)
                qq[n] += 1e-5
                J[:, k] = (self._err(qq, target_pos, down) - err) / 1e-5
            dx = -J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(len(err)), err)
            x = x + np.clip(dx, -0.2, 0.2)
            for k, n in enumerate(names):
                lo, hi = self.limits[n]
                x[k] = min(hi, max(lo, x[k]))
                q[n] = x[k]
        res = self._err(q, target_pos, down)
        return q, float(np.linalg.norm(res[:3])), float(np.linalg.norm(self.fk_tcp(q)[:3, 2] - np.array([0, 0, -1.0])))

    def ik_best(self, target_pos, down=1.0, roll=0.0, prefer=None):
        """Multi-start IK. Note: in this URDF a POSITIVE shoulder_pan turns the arm toward -y,
        so both pan signs are tried. Returns the solution with the smallest error
        (ties broken by distance to `prefer`, e.g. the previous waypoint)."""
        az = math.atan2(target_pos[1], target_pos[0])
        best = None
        for pan in (az, -az):
            for lift, elbow, wrist in ((-0.3, 0.6, 1.2), (0.3, 0.1, 1.2), (-0.8, 1.0, 1.0), (0.6, -0.4, 1.4)):
                seed = {"shoulder_pan": pan, "shoulder_lift": lift, "elbow_flex": elbow, "wrist_flex": wrist, "wrist_roll": roll}
                q, ep, eo = self.ik(target_pos, seed, down=down, roll=roll)
                score = ep + 0.01 * eo * down
                if prefer:
                    score += 1e-4 * sum((q[n] - prefer.get(n, 0.0)) ** 2 for n in ARM_JOINTS)
                if best is None or score < best[0]:
                    best = (score, q, ep, eo)
        return best[1], best[2], best[3]

    def _err(self, q, target, down):
        T = self.fk_tcp(q)
        e = T[:3, 3] - np.asarray(target)
        if down:
            # tool approach axis: which tool axis points along the fingers is checked in tests (z of gripper_frame)
            e = np.concatenate([e, 0.3 * down * (T[:3, 2] - np.array([0, 0, -1.0]))])
        return e


if __name__ == "__main__":
    k = SO101Kinematics()
    np.set_printoptions(precision=4, suppress=True)
    print("chain:", [j["name"] for j in k.chain])
    print("limits:", k.limits)
    for q in ({}, {"shoulder_lift": -1.0, "elbow_flex": 1.0}):
        T = k.fk(q)
        print("q=", q, "tip pos", T[:3, 3], "tool z", T[:3, 2])
