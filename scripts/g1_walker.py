#!/usr/bin/env python3
"""Unitree G1 walking policy for Gazebo: follows /cmd_vel (teleop_twist_keyboard, Nav2, ...).

The policy is the smooth-gait G1 velocity policy trained in Isaac Lab (Unitree's G1 29-DOF velocity task, legs and
waist only, arms held). It needs nothing but numpy: the weights are in policy/g1_smooth_policy.npz.

  in    /g1/joint_states  (from Gazebo)    /g1/imu  (pelvis IMU)    /cmd_vel  (Twist: x, y, yaw rate)
        /g1/arm_targets   (JointState: arm joint targets from another node; waist joints too with fixed_base)
  out   /g1/<joint>/cmd   Float64 position targets for the 29 body joints, held by Gazebo's PD controllers

  obs (410)  5-step history of: pelvis angular velocity x0.2, projected gravity, command (vx, vy, wz), 29 joint
             positions - default stance, 29 joint velocities x0.05, last action (15). Per term, oldest step first.
  action     15 leg + waist targets = default + 0.25 * action, 50 Hz. Arms are held at 0 (hanging down), as in
             training; the arms' observations are still relative to the stance below.

It balances from the first tick and stands still until /cmd_vel arrives. If it falls, it is removed and spawned
again standing where it fell, facing the same way (the launch passes the robot file as the urdf_file parameter;
without it the node just reports the fall).
"""
import math
import os
import subprocess
import threading
import time

# before numpy: its OpenBLAS otherwise runs every small matrix product of the policy on all cores, which took ~17
# cores here, starved Gazebo and delayed the policy's commands
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
            
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64

POLICY = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "policy", "g1_smooth_policy.npz")
# Isaac Lab's joint order for the G1 (the order the policy was trained with)
BODY_JOINTS = [
    "left_hip_pitch_joint", "right_hip_pitch_joint", "waist_yaw_joint", "left_hip_roll_joint",
    "right_hip_roll_joint", "waist_roll_joint", "left_hip_yaw_joint", "right_hip_yaw_joint", "waist_pitch_joint",
    "left_knee_joint", "right_knee_joint", "left_shoulder_pitch_joint", "right_shoulder_pitch_joint",
    "left_ankle_pitch_joint", "right_ankle_pitch_joint", "left_shoulder_roll_joint", "right_shoulder_roll_joint",
    "left_ankle_roll_joint", "right_ankle_roll_joint", "left_shoulder_yaw_joint", "right_shoulder_yaw_joint",
    "left_elbow_joint", "right_elbow_joint", "left_wrist_roll_joint", "right_wrist_roll_joint",
    "left_wrist_pitch_joint", "right_wrist_pitch_joint", "left_wrist_yaw_joint", "right_wrist_yaw_joint",
]
LEG_WAIST = ("hip", "knee", "ankle", "waist")
ACTION_IDS = np.array([i for i, n in enumerate(BODY_JOINTS) if any(k in n for k in LEG_WAIST)])  # 15
ARM_IDS = np.array([i for i, n in enumerate(BODY_JOINTS) if not any(k in n for k in LEG_WAIST)])  # 14
STANCE = {  # Unitree's G1 default standing pose
    "left_hip_pitch_joint": -0.1, "right_hip_pitch_joint": -0.1, "left_knee_joint": 0.3, "right_knee_joint": 0.3,
    "left_ankle_pitch_joint": -0.2, "right_ankle_pitch_joint": -0.2, "left_shoulder_pitch_joint": 0.3,
    "right_shoulder_pitch_joint": 0.3, "left_shoulder_roll_joint": 0.25, "right_shoulder_roll_joint": -0.25,
    "left_elbow_joint": 0.97, "right_elbow_joint": 0.97, "left_wrist_roll_joint": 0.15,
    "right_wrist_roll_joint": -0.15,
}
DEFAULT = np.array([STANCE.get(n, 0.0) for n in BODY_JOINTS])
HISTORY, ACTION_SCALE, ANG_VEL_SCALE, JOINT_VEL_SCALE = 5, 0.25, 0.2, 0.05
ACTION_CLIP = 5.0  # normal walking stays inside +-3; stops a runaway once fallen
CMD_LIMITS = ((-0.5, 1.0), (-0.4, 0.4), (-1.0, 1.0))  # vx, vy, wz: the training command ranges
CMD_TIMEOUT_S = 1.0  # teleop_twist_keyboard publishes per key press; stop if commands stop
# The policy balances from the first tick, as it did from the first step of every training episode; a passive
# stance hold first just lets the weak PD gains fold up under the robot's weight.
# 1 s: long enough to land and bend into the stance; the passive stance then slowly tips forward (after 2 s often
# past what the policy recovers from, which is what made respawned robots fall again and again)
RATE_HZ, STAND_S = 50.0, 1.0
FALL_TILT = 1.0  # rad
SPAWN_Z = 0.80
GZ_TIMEOUT_MS = "60000"  # spawning loads the 49 meshes, which takes several seconds


def rotate_inverse(q_xyzw, v):
    x, y, z, w = q_xyzw
    xyz = np.array([x, y, z])
    return v * (2 * w * w - 1) - np.cross(xyz, v) * w * 2 + xyz * np.dot(xyz, v) * 2


class G1Walker(Node):
    def __init__(self):
        super().__init__("g1_walker")
        self.urdf_file = self.declare_parameter("urdf_file", "").value
        self.world = self.declare_parameter("world", "g1_world").value
        # pelvis mounted on the world (launch fixed_base:=true): no balancing, just hold the stance
        self.fixed_base = bool(self.declare_parameter("fixed_base", False).value)
        self.pose2d, self.respawning = (0.0, 0.0, 0.0), False
        self.model, self.spawns = "g1", 0  # Gazebo entity name; the topics don't depend on it
        d = np.load(POLICY, allow_pickle=False)
        self.layers = [(d[f"weight_{i}"].astype(np.float64), d[f"bias_{i}"].astype(np.float64)) for i in (0, 2, 4, 6)]
        self.pubs = [self.create_publisher(Float64, f"/g1/{n}/cmd", 10) for n in BODY_JOINTS]
        self.create_subscription(JointState, "/g1/joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Imu, "/g1/imu", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Odometry, "/g1/odom", self.on_odom, 10)
        # arm targets from another node (e.g. power_tool_task.py); an empty message hands the arms back
        self.arm_override = {}
        self.create_subscription(JointState, "/g1/arm_targets", self.on_arm_targets, 10)
        self.q = self.dq = self.quat = self.gyro = None
        self.cmd, self.last_cmd = np.zeros(3), None
        self.action, self.history = np.zeros(len(ACTION_IDS)), None
        self.start, self.fallen = None, False
        self.fallen_model = self.respawned_for = None
        self.hold = DEFAULT.copy()
        self.hold[ARM_IDS] = 0.0  # arms hang down, as in training
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.get_logger().info("fixed base: holding the stance (no walking policy)" if self.fixed_base
                               else "waiting for /g1/joint_states and /g1/imu from Gazebo")

    def on_joints(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n in idx for n in BODY_JOINTS):
            return
        self.q = np.array([m.position[idx[n]] for n in BODY_JOINTS])
        self.dq = np.array([m.velocity[idx[n]] for n in BODY_JOINTS]) if m.velocity else np.zeros(len(BODY_JOINTS))

    def on_arm_targets(self, m):
        # arm joints; with the pelvis mounted (fixed_base) also the waist (power_tool_task.py turns / leans the
        # torso to look at the flange with the D435 and to work on it). Walking, the policy owns the waist: a waist target is ignored there.
        self.arm_override = {n: p for n, p in zip(m.name, m.position) if n in BODY_JOINTS
                             and (BODY_JOINTS.index(n) in ARM_IDS or (self.fixed_base and n.startswith("waist_")))}

    def on_imu(self, m):
        # Gazebo keeps publishing a removed robot's IMU, frozen; frame_id ("<model>/pelvis/imu") tells them apart
        if not m.header.frame_id.startswith(self.model + "/"):
            return
        self.quat = np.array([m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w])
        self.gyro = np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])  # body frame

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose2d = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def model_exists(self, name):
        out = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True, timeout=30).stdout
        return any(line.strip() == f"- {name}" for line in out.splitlines())

    def respawn(self):
        """Replace the fallen robot with a fresh one standing at the same spot (runs in a thread).

        Gazebo answers both requests at once and carries them out later, so wait for the old robot to be gone, and
        give the new one a new entity name: a create with a name still in use is silently dropped."""
        x, y, yaw = self.pose2d
        gz = ["gz", "service", "--reptype", "gz.msgs.Boolean", "--timeout", GZ_TIMEOUT_MS]
        try:
            subprocess.run(gz + ["-s", f"/world/{self.world}/remove", "--reqtype", "gz.msgs.Entity",
                                 "--req", f'name: "{self.model}" type: MODEL'], capture_output=True, timeout=70)


            for _ in range(100):
                if not self.model_exists(self.model):
                    break
                time.sleep(0.1)

            if self.model_exists(self.model):
                self.get_logger().error(f"Old {self.model} model was not removed; cannot respawn")
                self.respawning = False
                return

            # a new name: Gazebo keeps publishing a removed robot's IMU (frozen, fallen), and on_imu tells the
            # robots apart by the model name in the IMU frame_id
            self.spawns += 1
            self.model = f"g1_{self.spawns}"
            self.quat = None  # wait for the new robot's IMU
            subprocess.run(gz + ["-s", f"/world/{self.world}/create", "--reqtype", "gz.msgs.EntityFactory", "--req",
                                 f'sdf_filename: "{self.urdf_file}" name: "{self.model}" pose: {{position: {{x: {x} '
                                 f'y: {y} z: {SPAWN_Z}}} orientation: {{z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}}}'],
                           capture_output=True, timeout=70)
            if self.model_exists(self.model):
                self.get_logger().info(f"respawned standing at ({x:.2f}, {y:.2f})")
            else:
                self.get_logger().error("respawn failed: restart the launch")
        except (subprocess.SubprocessError, OSError) as e:
            self.get_logger().error(f"respawn failed ({e}): restart the launch")
        self.respawning = False

    def on_cmd(self, m):
        self.cmd = np.array([np.clip(v, lo, hi) for v, (lo, hi) in
                             zip((m.linear.x, m.linear.y, m.angular.z), CMD_LIMITS)])
        self.last_cmd = self.get_clock().now()

    def publish(self, targets):
        for pub, t in zip(self.pubs, targets):
            pub.publish(Float64(data=float(t)))

    def tick(self):
        if self.fixed_base:  # legs and waist hold the stance; arms hang (or follow /g1/arm_targets, waist too)
            targets = self.hold.copy()
            for n, p in self.arm_override.items():
                targets[BODY_JOINTS.index(n)] = p
            self.publish(targets)
            return
        if self.q is None or self.quat is None:
            return
        now = self.get_clock().now()
        if self.start is None:
            self.start = now
            self.get_logger().info("policy running; drive it on /cmd_vel")
        if (now - self.start).nanoseconds < STAND_S * 1e9:
            self.publish(DEFAULT)  # the full stance first, as a training episode starts; then the arms drop
            return
        gravity = rotate_inverse(self.quat, np.array([0.0, 0.0, -1.0]))
        tilt = np.arccos(np.clip(-gravity[2], -1, 1))

        if not hasattr(self, "imu_debug_count"):
            self.imu_debug_count = 0

        self.imu_debug_count += 1

        if self.imu_debug_count % 50 == 0:
            self.get_logger().info(
                f"IMU DEBUG: quat={self.quat}, "
                f"gravity={gravity}, tilt={tilt:.4f} rad"
            )
        if np.arccos(np.clip(-gravity[2], -1, 1)) > FALL_TILT:
            if not self.fallen:
                self.fallen_model = self.model
                self.get_logger().warn("fell over" + ("; respawning it where it fell" if self.urdf_file else ""))
            self.fallen = True
            # once per fallen robot; one that falls while the previous respawn is still finishing is replaced next
            if self.urdf_file and not self.respawning and self.respawned_for != self.model:
                self.respawned_for, self.respawning = self.model, True
                threading.Thread(target=self.respawn, daemon=True).start()
            return
        if self.fallen and self.urdf_file and self.model == self.fallen_model:
            return  # the fallen robot's IMU, upright for a moment: wait for the new robot
        if self.fallen:  # upright again: a fresh robot, so start afresh. Right away, as for the first robot: waiting
            # for the respawn thread to finish (1-2 s) leaves the new robot standing passively until it tips over
            self.fallen, self.history, self.action, self.start = False, None, np.zeros(len(ACTION_IDS)), now
            return
        if self.last_cmd is None or (now - self.last_cmd).nanoseconds > CMD_TIMEOUT_S * 1e9:
            self.cmd = np.zeros(3)
        terms = [self.gyro * ANG_VEL_SCALE, gravity, self.cmd, self.q - DEFAULT, self.dq * JOINT_VEL_SCALE,
                 self.action]
        if self.history is None:  # Isaac Lab fills the whole history with the first observation
            self.history = [np.repeat(t[None], HISTORY, axis=0) for t in terms]
        else:
            self.history = [np.concatenate([h[1:], t[None]]) for h, t in zip(self.history, terms)]
        x = np.concatenate([h.reshape(-1) for h in self.history])
        for i, (w, b) in enumerate(self.layers):
            x = w @ x + b
            if i < len(self.layers) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))  # ELU
        self.action = np.clip(np.nan_to_num(x), -ACTION_CLIP, ACTION_CLIP)

        targets = self.hold.copy()
        targets[ACTION_IDS] = DEFAULT[ACTION_IDS] + ACTION_SCALE * self.action
        for n, p in self.arm_override.items():
            targets[BODY_JOINTS.index(n)] = p

        # Print policy output and final joint targets once per second
        if not hasattr(self, "debug_count"):
            self.debug_count = 0

        self.debug_count += 1
        
        if self.debug_count % 50 == 0:
            self.get_logger().info("========== POLICY DEBUG ==========")
        
            for i, joint in enumerate(BODY_JOINTS):
                action_idx = np.where(ACTION_IDS == i)[0]

                if len(action_idx):
                    action_value = self.action[action_idx[0]]
                    self.get_logger().info(
                        f"{joint:30s} "
                        f"action={action_value:+.4f} "
                        f"target={targets[i]:+.4f} "
                        f"current={self.q[i]:+.4f}"
                    )
                else:
                    self.get_logger().info(
                        f"{joint:30s} "
                        f"ARM (held) "
                        f"target={targets[i]:+.4f} "
                        f"current={self.q[i]:+.4f}"
                    )
        
            self.get_logger().info(
                f"Action min={self.action.min():+.4f}, "
                f"max={self.action.max():+.4f}"
            )

        self.publish(targets)


def main():
    rclpy.init()
    node = G1Walker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
