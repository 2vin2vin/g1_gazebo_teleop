#!/usr/bin/env python3
"""Right-arm kinematics of the G1 (pelvis -> waist -> right arm -> right_hand_palm_link), from Unitree's URDF.

  fk(q_waist, q_arm)              -> 4x4 pose of the palm in the pelvis frame
  ik(T_target, q_waist, q_seed)   -> arm joint angles (damped least squares, joint limits, position + orientation)

Only numpy. The chain and its limits are read from description/g1_29dof_with_hand_rev_1_0.urdf.
"""
import os
import xml.etree.ElementTree as ET

import numpy as np

URDF = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "description",
                    "g1_29dof_with_hand_rev_1_0.urdf")
WAIST = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
ARM = ["right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint", "right_elbow_joint",
       "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint"]
TIP = "right_hand_palm_link"


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, a):
    x, y, z = axis
    c, s, t = np.cos(a), np.sin(a), 1 - np.cos(a)
    return np.array([[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                     [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                     [t * x * z - s * y, t * y * z + s * x, t * z * z + c]])


def quat_to_matrix(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose_matrix(p, R):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


def rot_error(R_cur, R_des):
    """rotation vector taking R_cur to R_des (world frame)"""
    Re = R_des @ R_cur.T
    a = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
    if a < 1e-9:
        return np.zeros(3)
    v = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    return v * a / (2 * np.sin(a)) if a < np.pi - 1e-6 else np.zeros(3)


class RightArm:
    def __init__(self, urdf=URDF):
        root = ET.parse(urdf).getroot()
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        chain, link = [], TIP
        while link in by_child:
            j = by_child[link]
            chain.append(j)
            link = j.find("parent").get("link")
            if link == "pelvis":
                break
        self.joints = []  # (name, origin 4x4, axis or None)
        for j in reversed(chain):
            o = j.find("origin")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
            ax = j.find("axis")
            axis = np.array([float(v) for v in ax.get("xyz").split()]) if j.get("type") == "revolute" else None
            self.joints.append((j.get("name"), pose_matrix(xyz, rpy_matrix(*rpy)), axis))
        names = [n for n, _, a in self.joints if a is not None]
        assert names == WAIST + ARM, names
        lim = {j.get("name"): j.find("limit") for j in root.findall("joint") if j.find("limit") is not None}
        self.lower = np.array([float(lim[n].get("lower")) for n in ARM])
        self.upper = np.array([float(lim[n].get("upper")) for n in ARM])

    def fk(self, q_waist, q_arm):
        q = dict(zip(WAIST + ARM, list(q_waist) + list(q_arm)))
        T = np.eye(4)
        for name, origin, axis in self.joints:
            T = T @ origin
            if axis is not None:
                T = T @ pose_matrix(np.zeros(3), axis_angle(axis, q[name]))
        return T

    def jacobian(self, q_waist, q_arm, eps=1e-6):
        T0 = self.fk(q_waist, q_arm)
        J = np.zeros((6, 7))
        for i in range(7):
            dq = np.array(q_arm, float)
            dq[i] += eps
            T1 = self.fk(q_waist, dq)
            J[:3, i] = (T1[:3, 3] - T0[:3, 3]) / eps
            J[3:, i] = rot_error(T0[:3, :3], T1[:3, :3]) / eps
        return T0, J

    def ik(self, T_target, q_waist, q_seed, iters=200, rot_weight=0.3, damping=0.02, pos_tol=5e-4, rot_tol=0.01,
           rest=None, rest_weight=0.02):
        """Arm angles putting the palm at T_target (pelvis frame). Returns (q, pos_err m, rot_err rad)."""
        q = np.clip(np.array(q_seed, float), self.lower + 1e-3, self.upper - 1e-3)
        W = np.diag([1, 1, 1, rot_weight, rot_weight, rot_weight])
        for _ in range(iters):
            T, J = self.jacobian(q_waist, q)
            e = np.concatenate([T_target[:3, 3] - T[:3, 3], rot_error(T[:3, :3], T_target[:3, :3])])
            if np.linalg.norm(e[:3]) < pos_tol and np.linalg.norm(e[3:]) < rot_tol:
                break
            Jw, ew = W @ J, W @ e
            dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + damping ** 2 * np.eye(6), ew)
            if rest is not None:  # null-space pull towards a comfortable posture
                N = np.eye(7) - np.linalg.pinv(Jw) @ Jw
                dq += N @ (rest_weight * (np.array(rest) - q))
            n = np.linalg.norm(dq)
            if n > 0.2:
                dq *= 0.2 / n
            q = np.clip(q + dq, self.lower + 1e-3, self.upper - 1e-3)
        T = self.fk(q_waist, q)
        return q, np.linalg.norm(T_target[:3, 3] - T[:3, 3]), np.linalg.norm(rot_error(T[:3, :3], T_target[:3, :3]))


if __name__ == "__main__":  # self-check: IK reproduces FK poses
    arm = RightArm()
    rng = np.random.default_rng(0)
    worst = 0
    for _ in range(20):
        qw = rng.uniform(-0.1, 0.1, 3)
        qt = rng.uniform(arm.lower * 0.6, arm.upper * 0.6)
        T = arm.fk(qw, qt)
        q, pe, re = arm.ik(T, qw, np.zeros(7))
        worst = max(worst, pe)
    print(f"IK self-check: worst position error {worst * 1000:.2f} mm over 20 random reachable poses")
