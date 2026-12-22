#!/usr/bin/env python3
"""Power-tool task for the G1 at the bolted flange on table c1: find the bolts by their ArUco markers, pick up the
power screwdriver, tighten / loosen the bolts asked for, put the tool back.

Which bolt is which comes from the camera only: every bolt has an ArUco marker beside it (DICT_4X4_50, id = the bolt's
number) at a fixed 45 mm radially out from the bolt's centre; the robot turns its torso left and leans it (the flange
stands sideways, its face to the robot's right), finds the markers in the D435
colour image, takes each marker's pose from the depth image and goes from the marker to its bolt by that fixed
offset, then refines the bolt's centre on its hex head (scripts/flange_vision.py). Bolt k is the one beside marker k.

Commands on /task/command (std_msgs/String, case-insensitive):
  TIGHTEN <id> [<id> ...]   e.g. TIGHTEN 2, TIGHTEN 0 2 4, TIGHTEN ALL (every marker found): locate the bolts (if not
                            yet), pick up the tool, for each: line the socket up, fit it on the head, drive until the
                            bolt is tight (the motor stalls), back off; then put the tool back
  LOOSEN <id> [<id> ...]    the same, driving anticlockwise `loosen_turns` turns (default 3 = 7.5 mm)
  START TASK                locate, then tighten every bolt whose head the camera sees standing out (loose)
  LOCATE BOLTS              turn / lean the torso, find the markers, report each bolt (position, how far its head stands out)
  WALK TO TABLE             plan a collision-free path (A* around the known crates/tables and walls) and walk it
  PICK UP POWER TOOL        reach, open hand, move around the handle, close, attach (grasp joint), lift
  SELECT BOLT <id>          the bolt the commands below work on (TIGHTEN / LOOSEN set it too)
  ALIGN WITH BOLT           bring the hex socket onto the bolt's axis, a few centimetres short of the hex head
  ENGAGE TOOL               turn the chuck until the socket's hexagon lines up with the head's, then push the socket
                            onto the head along the axis (jogging the motor if the rim lands on the head face)
  SCREW IN [rev/s]          tighten the selected bolt (until it stalls); SCREW OUT [rev/s]: loosen it loosen_turns
  SET TOOL SPEED <rev/s>
  STOP TOOL                 motor off at once
  RELEASE TOOL              withdraw from the bolt, put the tool back where it was, open the hand, let go
  ABORT                     stop everything (walking, motor); the arm holds where it is

What does what:
  bolts              the D435 (/d435/image, /d435/depth_image, /d435/camera_info) and flange_vision.py; the camera
                     pose from the pelvis odometry and the measured waist joints. Looking needs the torso leaned
                     back (waist pitch, sent with the arm targets): the walker allows that with the pelvis mounted
                     (fixed_base, the default)
  walking            the existing learned policy (g1_walker.py) through /cmd_vel
  arm                IK on Unitree's URDF (g1_arm_kinematics.py), closed-loop on the measured palm / tool-tip poses
                     from the ScrewToolSystem plugin, sent to the walker's /g1/arm_targets
  hand               the Dex3 finger position controllers (/g1/<finger>/cmd)
  grasp / contact /  the ScrewToolSystem Gazebo plugin: grasp joint (/power_tool/grasp), the motor (a torque on
  motor              the chuck joint, /power_tool/motor), socket-head contact, seating and hex phase; its
                     status is on /power_tool/status and the poses on /power_tool/poses
  torque transfer    physics only: the socket's walls push on the head's flats
  tight / turns      the tool's own chuck: tight = the motor stalls on the seated bolt; turns = chuck angle
Status: /task/state (std_msgs/String).
"""
import heapq
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Float64, String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flange_vision as fv  # noqa: E402
from g1_arm_kinematics import ARM, WAIST, RightArm, axis_angle, pose_matrix, quat_to_matrix, rot_error  # noqa: E402

# ---- the scene (worlds/warehouse_floor.sdf): static obstacles as (cx, cy, half x, half y, yaw)
OBSTACLES = [(3.0, 2.0, 0.4, 0.4, 0.0),      # table c1 (power tool on it)
             (2.46, 2.43, 0.08, 0.12, 0.0),  # the bolted flange's floor stand, at the front edge of c1
             (-2.5, 3.0, 0.4, 0.4, 0.4),     # table c2
             (1.0, -3.5, 0.6, 0.4, 0.0)]     # table c3
BAY = 7.9                                    # walls at +-8 m (0.2 m thick)
STAND = (2.30, 2.00, 0.0)                    # where the robot stands to work at c1 (x, y, yaw)
STAGING = (2.05, 2.00)                       # planned path ends here; the last 25 cm is a slow, straight approach
PRE_STAGING = (1.70, 2.00)                   # ... coming in along y = 2.0, so the robot arrives facing the table
ROBOT_RADIUS = 0.30                          # clearance kept from obstacles when planning
GRID = 0.05

# ---- the hand (Dex3, right): open and closed finger angles (the closed set is g1_hand_controller.py's)
FINGERS_OPEN = {"right_hand_index_0_joint": 0.0, "right_hand_index_1_joint": 0.0, "right_hand_middle_0_joint": 0.0,
                "right_hand_middle_1_joint": 0.0, "right_hand_thumb_0_joint": 0.0, "right_hand_thumb_1_joint": 0.0,
                "right_hand_thumb_2_joint": 0.0}
FINGERS_CLOSED = {"right_hand_index_0_joint": 0.5, "right_hand_index_1_joint": 0.5, "right_hand_middle_0_joint": 0.5,
                  "right_hand_middle_1_joint": 0.5, "right_hand_thumb_0_joint": 0.0,
                  "right_hand_thumb_1_joint": -0.5, "right_hand_thumb_2_joint": -0.5}
PALM_TO_GRASP = np.array([0.11, 0.045, 0.0])  # handle centre in the palm frame (same as the plugin's palm_to_grasp)
SOCKET_DEPTH = 0.012  # the hex socket's walls past its bottom (tool_tip_frame): the head goes this far in
# Torso postures (waist yaw, + = turned left; waist roll, + = leaning to the right; waist pitch, - = leaned back),
# parameters look_yaw / look_roll / look_pitch / work_yaw. The flange (worlds/warehouse_floor.sdf) stands sideways at
# the front left of the working spot, its face looking to the robot's right: straight ahead the D435 (tilted down
# 0.83 rad on the torso) does not have it in view (it is ~60 deg to the left). Only turned left, the camera sees the
# face 45-65 deg off its normal: the markers nearest the table were not detected, partly hidden behind the bolt heads.
# Leaning to the right as well moves the camera ~20 cm towards the face's normal: every marker within 37 deg.
# Holding the tool pointing left (+y) on the bolts, the right arm reaches all six with the torso turned left (the
# right shoulder comes forward); straight, the bolts nearest the table are at the edge of its reach. 0.6 rad: at 0.3
# the wrist yaw is within 10 deg of its limit on the bolts nearest the table, and the wrist (5 Nm) sagging under the
# tool ran into it (16 mm off on bolt 2); at 0.6 every joint is 15 deg or more inside its range on every bolt.
LOOK_YAW, LOOK_ROLL, LOOK_PITCH, WORK_YAW = 1.0, 0.45, -0.4, 0.6
LOOSE_PROTRUSION = 0.002  # a head standing out of the flange more than this is loose (START TASK tightens it)
FULLY_OUT_PROTRUSION = 0.0185  # a head out this far is at the end of its 20 mm thread (LOOSEN skips it)
DRIVE_STANDOFF = 0.002  # socket bottom this far off the head face while driving (the head 10 mm in)
ARM_REST = np.array([0.0, -0.2, 0.0, 0.8, 0.0, 0.0, 0.0])   # comfortable posture, used as IK seed / null space
# right arm tucked: hand low at the side (Unitree's default stance arm). The walker's own arm hold (all zero) points
# the forearm forward at table height, which near the table puts the hand over the table top and next to the tool.
ARM_TUCK = np.array([0.3, -0.25, 0.0, 0.97, -0.15, 0.0, 0.0])
# the left arm the same way (mirrored), while the torso is turned / leaned: held forward (the walker's hold) the left
# hand swings in front of the camera and hides the lower markers of the flange, which stands to the left
LEFT_ARM = [n.replace("right_", "left_") for n in ARM]
LEFT_TUCK = ARM_TUCK * np.array([1, -1, -1, 1, -1, 1, -1])
RATE = 20.0


class Abort(Exception):
    pass


class Fell(Abort):
    pass


# ------------------------------------------------------------------------------------------------ path planning
def blocked(x, y, r=ROBOT_RADIUS):
    if abs(x) > BAY - r or abs(y) > BAY - r:
        return True
    for cx, cy, hx, hy, yaw in OBSTACLES:
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = c * (x - cx) + s * (y - cy), -s * (x - cx) + c * (y - cy)
        if math.hypot(max(abs(lx) - hx, 0.0), max(abs(ly) - hy, 0.0)) < r:
            return True
    return False


def plan_path(start, goal):
    """A* on a 5 cm grid around the inflated obstacles, then shortcut by line of sight. Returns [(x, y), ...]."""
    to_cell = lambda p: (int(round(p[0] / GRID)), int(round(p[1] / GRID)))  # noqa: E731
    s, g = to_cell(start), to_cell(goal)
    free = lambda c: not blocked(c[0] * GRID, c[1] * GRID)  # noqa: E731
    if not free(g):
        raise Abort(f"goal {goal} is too close to an obstacle")
    moves = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414),
             (-1, -1, 1.414)]
    h = lambda c: math.hypot(c[0] - g[0], c[1] - g[1])  # noqa: E731
    openq, came, cost, closed = [(h(s), s)], {s: None}, {s: 0.0}, set()
    while openq:
        _, c = heapq.heappop(openq)
        if c == g:
            break
        if c in closed:
            continue
        closed.add(c)
        for dx, dy, w in moves:
            n = (c[0] + dx, c[1] + dy)
            if n in closed or not (free(n) or c == s):
                continue
            nc = cost[c] + w
            if nc < cost.get(n, 1e18):
                cost[n], came[n] = nc, c
                heapq.heappush(openq, (nc + h(n), n))
    if g not in came:
        raise Abort("no collision-free path to the table")
    cells = [g]
    while came[cells[-1]] is not None:
        cells.append(came[cells[-1]])
    pts = [(c[0] * GRID, c[1] * GRID) for c in reversed(cells)]
    pts[0], pts[-1] = tuple(start), tuple(goal)

    def clear(a, b):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.02))
        return all(not blocked(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(1, n))

    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not clear(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


# ------------------------------------------------------------------------------------------------ the node
class PowerToolTask(Node):
    def __init__(self):
        super().__init__("power_tool_task")
        p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        self.tool_speed = p("tool_speed", 1.0)        # rev/s
        self.loosen_turns = p("loosen_turns", 3.0)     # turns LOOSEN backs a bolt out
        self.bolt_pitch = p("bolt_pitch", 0.0025)      # m per turn: the plugin's <pitch> in the world file
        self.gazebo_camera = p("gazebo_camera", True)  # half-pixel principal point of Gazebo's camera_info
        self.look_yaw = p("look_yaw", LOOK_YAW)        # torso posture to look at the flange (rad)
        self.look_roll = p("look_roll", LOOK_ROLL)
        self.look_pitch = p("look_pitch", LOOK_PITCH)
        self.work_yaw = p("work_yaw", WORK_YAW)        # torso turned this much while the tool is on the bolts (rad)
        self.walk_speed = p("walk_speed", 0.3)        # m/s
        self.arm = RightArm()

        self.q = {}           # joint positions
        self.base = None      # (p, R) pelvis in the world
        self.poses = {}       # name -> (p, R) from the plugin
        self.tool = {}        # plugin status
        self.job, self.job_name, self.info = None, "idle", "ready"
        self.reply = "-"          # what happened to the last command (accepted / refused and why): in /task/state
        self.logged_phase = None  # the last phase printed to the terminal
        self.q_cmd = None     # arm joint command being sent
        self.palm_goal = None  # last commanded palm pose (world) of a move
        self.arm_active = False
        self.station_moving = False
        self.station_pose = STAND                       # where keep_station holds the robot
        self.vel = np.zeros(3)                          # last /cmd_vel sent by drive()
        self.vel_acc = np.array([0.3, 0.2, 0.8])        # its limits: m/s^2, m/s^2, rad/s^2
        self.station = False  # keep the robot at STAND while it works at the table (see keep_station)
        self.corr_p, self.corr_r = np.zeros(3), np.zeros(3)
        self.last_ik = (0.0, 0.0)
        self.tip_ip, self.tip_ir, self.tip_ia = np.zeros(3), np.zeros(3), 0.0  # tip servo integrators
        self.motor = 0.0
        self.home_grasp = None  # where the tool was picked up (to put it back)
        self.waist_cmd = None   # waist targets sent with the arm's (torso turned to look / work), None = the walker's
        self.img = self.depth = self.cam_k = None  # latest D435 frames
        self.cam = fv.CameraChain()
        self.detector = fv.MarkerDetector()
        self.bolts = {}         # marker / bolt id -> what the camera found (flange_vision.fuse), world frame
        self.target = None      # the bolt being worked on
        self.face_shift = 0.0   # how far the target's head has moved along its axis since it was seen (m, + = in)

        self.create_subscription(JointState, "/g1/joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/g1/odom", self.on_odom, 10)
        self.create_subscription(String, "/power_tool/poses", self.on_poses, 10)
        self.create_subscription(String, "/power_tool/status", self.on_status, 10)
        self.create_subscription(String, "/task/command", self.on_command, 10)
        self.create_subscription(Image, "/d435/image", lambda m: setattr(self, "img", m), qos_profile_sensor_data)
        self.create_subscription(Image, "/d435/depth_image", lambda m: setattr(self, "depth", m),
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/d435/camera_info", self.on_camera_info, qos_profile_sensor_data)
        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_arm = self.create_publisher(JointState, "/g1/arm_targets", 10)
        self.pub_motor = self.create_publisher(Float64, "/power_tool/motor", 10)
        self.pub_grasp = self.create_publisher(Bool, "/power_tool/grasp", 10)
        self.pub_state = self.create_publisher(String, "/task/state", 10)
        self.pub_fingers = {n: self.create_publisher(Float64, f"/g1/{n}/cmd", 10) for n in FINGERS_OPEN}
        self.create_timer(1.0 / RATE, self.tick)
        self.create_timer(0.5, self.report)
        self.get_logger().info("power tool task ready; commands on /task/command (TIGHTEN <id>, LOOSEN <id>, "
                               "LOCATE BOLTS, START TASK, ...)")

    # ---------------------------------------------------------------- inputs
    def on_joints(self, m):
        self.q.update(zip(m.name, m.position))

    def on_odom(self, m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        self.base = (np.array([p.x, p.y, p.z]), quat_to_matrix(o.w, o.x, o.y, o.z))

    def on_poses(self, m):
        for item in m.data.split():
            name, vals = item.split(":")
            v = [float(x) for x in vals.split(",")]
            self.poses[name] = (np.array(v[:3]), quat_to_matrix(*v[3:7]))

    def on_camera_info(self, m):
        K = np.array(m.k).reshape(3, 3)
        self.cam_k = fv.corrected_k(K) if self.gazebo_camera else K

    def on_status(self, m):
        self.tool = dict(kv.split("=", 1) for kv in m.data.split())

    def busy(self, text):
        """a job is running: refuse a command that would start another one (it used to cancel the running job
        without a word, so a second command sent while the first was still working undid it)"""
        if self.job is None:
            return False
        self.reply = f"REFUSED {text}: busy with {self.job_name} ({self.info}); wait for it or send ABORT"
        self.get_logger().warn(self.reply)
        return True

    def accept(self, text):
        self.reply = f"ACCEPTED {text}"
        self.get_logger().info(f"command: {text}")

    def on_command(self, msg):
        text = msg.data.strip()
        words = text.upper().split()
        if words and words[0] in ("TIGHTEN", "LOOSEN"):
            rest = words[1:]
            if rest and rest[0] in ("BOLT", "BOLTS"):
                rest = rest[1:]
            if rest == ["ALL"]:
                ids = "all"
            elif rest and all(w.isdigit() for w in rest):
                ids = [int(w) for w in rest]
            else:
                self.reply = (f"REFUSED {text}: give the marker numbers, e.g. {words[0]} 2 or "
                              f"{words[0]} 0 2 4 or {words[0]} ALL")
                self.get_logger().warn(self.reply)
                return
            if self.busy(text):
                return
            self.start(self.bolt_job(words[0], ids), " ".join(words))
            self.accept(text)
            return
        if len(words) == 3 and words[:2] == ["SELECT", "BOLT"] and words[2].isdigit():
            self.target, self.face_shift = int(words[2]), 0.0
            self.info = f"bolt {self.target} selected" + ("" if self.target in self.bolts else
                                                          " (not located yet: LOCATE BOLTS)")
            self.get_logger().info(self.info)
            self.reply = f"ACCEPTED {text}"
            return
        cmd = " ".join(words)
        num = None
        if words and words[-1].replace(".", "", 1).replace("-", "", 1).isdigit():
            num, cmd = float(words[-1]), " ".join(words[:-1])
        jobs = {"START TASK": self.full_sequence, "RUN FULL SEQUENCE": self.full_sequence,
                "LOCATE BOLTS": self.locate_bolts, "FIND MARKERS": self.locate_bolts,
                "WALK TO TABLE": self.walk_to_table, "PICK UP POWER TOOL": self.pick_up, "PICK UP": self.pick_up,
                "ALIGN WITH BOLT": self.align, "ALIGN WITH SCREW": self.align, "ENGAGE TOOL": self.engage,
                "RELEASE TOOL": self.release}
        if cmd in ("STOP TOOL", "STOP"):
            self.set_motor(0.0)
            if self.job_name.startswith("SCREW"):
                self.start(None, "idle")
            self.info = "tool stopped"
        elif cmd == "ABORT":
            self.set_motor(0.0)
            self.stop_walking()
            self.start(None, "idle")
            self.release_arm()
            self.info = "aborted"
        elif cmd == "SET TOOL SPEED" and num:
            self.tool_speed = abs(num)
            self.info = f"tool speed {self.tool_speed:.2f} rev/s"
            if self.motor:
                self.set_motor(math.copysign(self.tool_speed * 2 * math.pi, self.motor))
        elif cmd in ("SCREW IN", "SCREW OUT"):
            if self.busy(text):
                return
            if num:
                self.tool_speed = abs(num)
            self.start(self.screw(+1) if cmd == "SCREW IN" else self.screw(-1, self.loosen_turns), cmd)
        elif cmd in jobs:
            if self.busy(text):
                return
            self.start(jobs[cmd](), cmd)
        else:
            self.reply = f"REFUSED {text}: unknown command"
            self.get_logger().warn(self.reply)
            return
        self.accept(text)

    def start(self, gen, name):
        if self.job is not None:
            self.job.close()
        if not name.startswith("SCREW"):
            self.set_motor(0.0)
        if self.job is not None and self.waist_cmd is not None:
            if self.tool.get("attached") != "1":  # a job stopped while looking: the walker straightens the torso
                self.waist_cmd = None              # (holding the tool, the torso stays: RELEASE TOOL straightens it)
        self.job, self.job_name = gen, name

    # ---------------------------------------------------------------- outputs
    def set_motor(self, w):
        self.motor = w
        self.pub_motor.publish(Float64(data=float(w)))

    def fingers(self, target):
        for n, v in target.items():
            self.pub_fingers[n].publish(Float64(data=float(v)))

    def stop_walking(self):
        self.vel = np.zeros(3)
        self.pub_cmd_vel.publish(Twist())

    def drive(self, vx, vy, wz):
        """/cmd_vel with acceleration limits: the policy stumbles on steps in its command"""
        want = np.array([vx, vy, wz], float)
        self.vel = self.vel + np.clip(want - self.vel, -self.vel_acc / RATE, self.vel_acc / RATE)
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = (float(v) for v in self.vel)
        self.pub_cmd_vel.publish(t)

    def send_arm(self):
        if self.q_cmd is not None:
            names, pos = list(ARM), [float(v) for v in self.q_cmd]
            if self.waist_cmd is not None:
                names, pos = names + WAIST + LEFT_ARM, pos + [float(v) for v in self.waist_cmd] + list(LEFT_TUCK)
            self.pub_arm.publish(JointState(name=names, position=pos))

    def step_tuck(self, max_joint_speed=0.6):
        """one tick of moving the right arm to ARM_TUCK (joint space, rate limited); True once there"""
        if self.q_cmd is None:
            self.q_cmd = self.arm_q()
        self.arm_active, self.palm_goal = True, None
        step = max_joint_speed / RATE
        self.q_cmd = self.q_cmd + np.clip(ARM_TUCK - self.q_cmd, -step, step)
        return np.max(np.abs(ARM_TUCK - self.arm_q())) < 0.1

    def tuck_arm(self, timeout=6.0):
        for _ in range(int(timeout * RATE)):
            if self.step_tuck():
                return
            yield

    def release_arm(self):
        self.arm_active, self.q_cmd, self.palm_goal, self.waist_cmd = False, None, None, None
        self.pub_arm.publish(JointState())  # the walker holds the arm again

    def tick(self):
        if self.job is not None:
            try:
                next(self.job)
            except StopIteration:
                summary = self.info[len("TASK COMPLETE: "):] if self.info.startswith("TASK COMPLETE: ") else ""
                self.info = f"{self.job_name} done" + (f": {summary}" if summary else "")
                self.get_logger().info(self.info)
                self.job, self.job_name = None, "idle"
            except Abort as e:
                self.set_motor(0.0)
                self.stop_walking()
                if self.tool.get("attached") != "1":  # aborted while looking: the walker straightens the torso;
                    self.waist_cmd = None              # holding the tool (maybe on a bolt) it stays until RELEASE TOOL
                if isinstance(e, Fell):  # the walker respawns the robot: hand it back a free, empty arm
                    self.station = False
                    self.fingers(FINGERS_OPEN)
                    self.release_arm()
                self.info = f"{self.job_name} FAILED: {e}"
                self.get_logger().error(self.info)
                self.job, self.job_name = None, "idle"
        phase = self.info.split(",")[0]
        if self.job is not None and phase != self.logged_phase:  # each new phase / step in the launch terminal
            self.logged_phase = phase
            self.get_logger().info(f"[{self.job_name}] {self.info}")
        if self.job is not None and self.station:  # only while a job runs: idle, /cmd_vel is free for teleop
            self.keep_station()
        if self.arm_active:
            self.send_arm()

    def hold_here(self):
        """keep the robot where it stands now (facing the table): the arm works from any spot near STAND"""
        p = self.base[0]
        self.station_pose, self.station = (float(p[0]), float(p[1]), STAND[2]), True

    def at_stand(self, tol=0.2, yaw_tol=0.2):
        p, R = self.base
        yaw = math.atan2(R[1, 0], R[0, 0])
        return (math.hypot(STAND[0] - p[0], STAND[1] - p[1]) < tol
                and abs(math.atan2(math.sin(STAND[2] - yaw), math.cos(STAND[2] - yaw))) < yaw_tol)

    def keep_station(self):
        """standing still at the table, the policy shuffles as the arm moves and creeps forward into the table:
        walk it back gently whenever it is more than 5 cm / 5 deg off STAND (zero command inside: stand still)"""
        if self.base is None:
            return
        p, R = self.base
        yaw = math.atan2(R[1, 0], R[0, 0])
        sx, sy, syaw = self.station_pose
        ex_w, ey_w = sx - p[0], sy - p[1]
        ex, ey = math.cos(yaw) * ex_w + math.sin(yaw) * ey_w, -math.sin(yaw) * ex_w + math.cos(yaw) * ey_w
        eyaw = math.atan2(math.sin(syaw - yaw), math.cos(syaw - yaw))
        if math.hypot(ex, ey) > (0.03 if self.station_moving else 0.05) or abs(eyaw) > 0.09:
            self.station_moving = True
            self.drive(np.clip(0.8 * ex, -0.1, 0.1), np.clip(0.8 * ey, -0.08, 0.08), np.clip(1.2 * eyaw, -0.3, 0.3))
        else:
            self.station_moving = False
            self.drive(0.0, 0.0, 0.0)

    def report(self):
        t = self.tool
        tilt = (math.degrees(math.acos(max(-1.0, min(1.0, self.poses["tool_grasp"][1][2, 2]))))
                if "tool_grasp" in self.poses else float("nan"))
        self.pub_state.publish(String(data=(
            f"job={self.job_name.replace(' ', '_')} info=\"{self.info}\" reply=\"{self.reply}\" attached={t.get('attached', '?')} "
            f"contact={t.get('contact', '?')} aligned={t.get('aligned', '?')} engaged={t.get('engaged', '?')} "
            f"target={self.target if self.target is not None else '-'} on_bolt={t.get('bolt', '?')} "
            f"bolts_seen={','.join(str(k) for k in sorted(self.bolts)) or '-'} "
            f"lateral_mm={float(t.get('lateral', 'nan')) * 1000:.1f} "
            f"angle_deg={float(t.get('angle_deg', 'nan')):.1f} motor_rev_s={self.motor / (2 * math.pi):+.2f} "
            f"tool_tilt_deg={tilt:.1f}")))

    # ---------------------------------------------------------------- helpers (generators: yield = one tick)
    def wait(self, seconds):
        for _ in range(int(seconds * RATE)):
            yield

    def check_upright(self):
        if self.base is None:
            raise Abort("no odometry")
        if self.base[0][2] < 0.5 or self.base[1][2, 2] < math.cos(0.6):
            raise Fell("the robot fell")

    def wait_for_data(self):
        for _ in range(int(30 * RATE)):
            if self.base is not None and all(n in self.q for n in WAIST + ARM) and "tool_tip" in self.poses \
                    and "chuck_angle" in self.tool:
                return
            yield
        missing = [k for k, ok in (("odometry /g1/odom", self.base is not None),
                                   ("arm joints /g1/joint_states", all(n in self.q for n in WAIST + ARM)),
                                   ("tool pose /power_tool/poses", "tool_tip" in self.poses),
                                   ("tool status /power_tool/status", "chuck_angle" in self.tool)) if not ok]
        raise Abort("no data from the robot / plugin: missing " + ", ".join(missing))

    def pelvis(self):
        p, R = self.base
        return pose_matrix(p, R)

    def arm_q(self):
        return np.array([self.q[n] for n in ARM])

    def waist_q(self):
        return np.array([self.q[n] for n in WAIST])

    def palm_measured(self):
        return self.poses.get("palm")

    def command_palm(self, p_w, R_w, max_joint_speed=0.8):
        """one control step towards the palm pose (world): IK on a corrected model, then a rate-limited joint command.

        The model offset (measured palm vs forward kinematics of the MEASURED joints: odometry / URDF-merge
        offsets), low-pass filtered, is taken off the target. It does not feed the arm's own tracking lag back (an
        earlier loop on the commanded pose did, and the arm overshot). Steady sag is taken out where precision
        matters, on the tool tip (servo_step).
        """
        if self.q_cmd is None:
            self.q_cmd = self.arm_q()
        self.arm_active = True
        q_meas = self.arm_q()
        meas = self.palm_measured()
        if meas is not None:
            T_fk = self.pelvis() @ self.arm.fk(self.waist_q(), q_meas)
            self.corr_p += 0.05 * ((meas[0] - T_fk[:3, 3]) - self.corr_p)
            self.corr_r += 0.05 * (rot_error(T_fk[:3, :3], meas[1]) - self.corr_r)
        n = np.linalg.norm(self.corr_r)
        R_off = axis_angle(self.corr_r / n, n) if n > 1e-9 else np.eye(3)
        T = np.linalg.inv(self.pelvis()) @ pose_matrix(p_w - self.corr_p, R_off.T @ R_w)
        q, pe, re = self.arm.ik(T, self.waist_q(), self.q_cmd, iters=30, rest=ARM_REST)
        step = max_joint_speed / RATE
        self.q_cmd = self.q_cmd + np.clip(q - self.q_cmd, -step, step)
        self.last_ik = (pe, re)
        return pe, re

    def move_palm(self, p_goal, R_goal, speed=0.08, tol=0.012, rot_tol=0.08, timeout=20.0, settle=0.5):
        """move the palm along a straight line (world) to the goal, then wait until the measured palm is there"""
        meas = self.palm_measured()
        if meas is None:
            raise Abort("palm pose unknown")
        p0, R0 = meas
        if self.q_cmd is not None and self.palm_goal is not None:
            p0, R0 = self.palm_goal
        d = np.linalg.norm(p_goal - p0)
        rv = rot_error(R0, R_goal)
        n = max(1, int(max(d / speed, np.linalg.norm(rv) / 0.6) * RATE))
        for i in range(1, n + 1):
            self.check_upright()
            a = i / n
            ang = np.linalg.norm(rv) * a
            R = (axis_angle(rv / np.linalg.norm(rv), ang) if np.linalg.norm(rv) > 1e-9 else np.eye(3)) @ R0
            self.palm_goal = (p0 + (p_goal - p0) * a, R)
            self.command_palm(*self.palm_goal)
            yield
        ok_since = None
        for k in range(int(timeout * RATE)):
            self.check_upright()
            self.command_palm(p_goal, R_goal)
            m = self.palm_measured()
            ok = m is not None and np.linalg.norm(m[0] - p_goal) < tol and \
                np.linalg.norm(rot_error(m[1], R_goal)) < rot_tol
            ok_since = (k if ok_since is None else ok_since) if ok else None
            if ok_since is not None and k - ok_since >= settle * RATE:
                return
            yield
        m = self.palm_measured()
        dq = np.abs(self.q_cmd - self.arm_q())
        raise Abort(f"arm did not reach the target ({np.linalg.norm(m[0] - p_goal) * 1000:.0f} mm, "
                    f"{np.degrees(np.linalg.norm(rot_error(m[1], R_goal))):.1f} deg off; IK residual "
                    f"{self.last_ik[0] * 1000:.0f} mm {np.degrees(self.last_ik[1]):.1f} deg, worst joint lag "
                    f"{ARM[int(np.argmax(dq))]} {np.degrees(dq.max()):.1f} deg, model offset "
                    f"{np.linalg.norm(self.corr_p) * 1000:.0f} mm {np.degrees(np.linalg.norm(self.corr_r)):.1f} deg)")

    # ---- tool-tip servoing (after the grasp the tool is rigid in the hand: palm -> tip is measured)
    def palm_for_tip(self, p_tip, R_tip):
        palm, tip = self.poses["palm"], self.poses["tool_tip"]
        T_pt = np.linalg.inv(pose_matrix(*palm)) @ pose_matrix(*tip)
        T = pose_matrix(p_tip, R_tip) @ np.linalg.inv(T_pt)
        return T[:3, 3], T[:3, :3]

    def screw_frame(self):
        """the target bolt as the camera saw it: head face centre (moved along the axis by what the tool has turned
        it since), None, axis (into the flange)"""
        if self.target not in self.bolts:
            raise Abort(f"bolt {self.target} has not been located (LOCATE BOLTS)")
        b = self.bolts[self.target]
        ax = b["axis"]
        face = b["face"] if b["face"] is not None else b["bolt"] - ax * (fv.HEAD_HEIGHT - fv.MARKER_LIFT)
        return face + ax * self.face_shift, None, ax

    def tip_target(self, standoff):
        """tip on the screw axis, `standoff` metres before the head face (negative = pressing in), socket coaxial and
        the tool upright (its z as close to world up as the axis allows: handle down).

        The screw link's own orientation must not be used for the roll: it turns with the screw, and the arm would
        twirl the tool with it."""
        p, _, ax = self.screw_frame()
        up = np.array([0.0, 0.0, 1.0])
        z = up - ax * ax.dot(up)
        if np.linalg.norm(z) < 1e-6:  # a vertical screw: keep the tool's current roll
            z = self.poses["tool_tip"][1][:, 2] - ax * ax.dot(self.poses["tool_tip"][1][:, 2])
        z /= np.linalg.norm(z)
        R_t = np.column_stack([ax, np.cross(z, ax), z])
        return p - ax * standoff, R_t

    def servo_step(self, standoff):
        """one tick of closed loop on the measured tool tip: on the screw axis, `standoff` before the head face.

        P + slow, bounded I on the tip error; the I part (across the axis and in rotation) takes out the steady sag
        of the wrist under the tool's weight (its motors are 5 Nm). Along the axis it is P only, so a socket held
        against the head presses lightly instead of winding up and skidding off. Returns the (position, rotation)
        error."""
        self.check_upright()
        p_t, R_t = self.tip_target(standoff)
        tip = self.poses["tool_tip"]
        e_p, e_r = p_t - tip[0], rot_error(tip[1], R_t)
        ax = self.screw_frame()[2]
        e_ax = e_p.dot(ax)
        e_lat = e_p - ax * e_ax
        self.tip_ip = np.clip(self.tip_ip + 0.04 * e_lat, -0.03, 0.03)
        if self.tool.get("contact") != "1":  # along the axis only until the socket touches: then it just presses
            self.tip_ia = float(np.clip(self.tip_ia + 0.04 * e_ax, -0.01, 0.01))
        self.tip_ir = np.clip(self.tip_ir + 0.04 * e_r, -0.15, 0.15)
        c_r = 0.3 * e_r + self.tip_ir
        n = np.linalg.norm(c_r)
        R_c = (axis_angle(c_r / n, n) if n > 1e-9 else np.eye(3)) @ R_t
        p_palm, R_palm = self.palm_for_tip(p_t + 0.3 * e_p + self.tip_ip + ax * self.tip_ia, R_c)
        self.command_palm(p_palm, R_palm)
        return e_p, e_r

    def servo_tip(self, standoff, tip_tol=0.003, rot_tol=0.05, axial_tol=0.006, timeout=15.0, settle=0.5):
        """servo the tip until it is on the axis (within tip_tol across it, rot_tol in angle) at the standoff (within
        axial_tol along it), for `settle` seconds"""
        ok_since = None
        ax = self.screw_frame()[2]
        for k in range(int(timeout * RATE)):
            e_p, e_r = self.servo_step(standoff)
            e_ax = e_p.dot(ax)
            ok = (np.linalg.norm(e_p - ax * e_ax) < tip_tol and abs(e_ax) < axial_tol
                  and np.linalg.norm(e_r) < rot_tol)
            ok_since = (k if ok_since is None else ok_since) if ok else None
            if ok_since is not None and k - ok_since >= settle * RATE:
                return
            yield
        raise Abort(f"could not align the tool (tip {np.linalg.norm(e_p) * 1000:.1f} mm, "
                    f"{math.degrees(np.linalg.norm(e_r)):.1f} deg off)")

    # ---------------------------------------------------------------- phases
    def walk_to_table(self):
        self.station = False
        self.info = "PHASE 1 APPROACH: planning"
        yield from self.wait_for_data()
        if self.at_stand():  # spawned (or left) at the working spot: nothing to walk
            self.hold_here()
            self.info = "PHASE 1 APPROACH: already at the table"
            return
        start = (float(self.base[0][0]), float(self.base[0][1]))
        if math.hypot(start[0] - STAND[0], start[1] - STAND[1]) < 0.6:
            path = [start]  # already in front of the table (the default spawn): only the slow final approach
        elif math.hypot(start[0] - STAGING[0], start[1] - STAGING[1]) < 0.4:
            path = [start, STAGING]
        else:
            path = plan_path(start, PRE_STAGING) + [STAGING]
        self.info = "PHASE 1 APPROACH: walking " + " -> ".join(f"({x:.2f},{y:.2f})" for x, y in path)
        self.get_logger().info(self.info)
        wp = 1
        self.vel = np.zeros(3)
        for _ in range(int(240 * RATE) if len(path) > 1 else 0):
            self.check_upright()
            p, R = self.base
            yaw = math.atan2(R[1, 0], R[0, 0])
            gx, gy = path[-1]
            if math.hypot(gx - p[0], gy - p[1]) < 0.15:
                break
            while wp < len(path) - 1 and math.hypot(path[wp][0] - p[0], path[wp][1] - p[1]) < 0.3:
                wp += 1
            tx, ty = path[wp]
            err = math.atan2(math.sin(math.atan2(ty - p[1], tx - p[0]) - yaw), math.cos(math.atan2(ty - p[1], tx - p[0]) - yaw))
            self.drive(self.walk_speed * max(0.0, math.cos(err)) ** 2 if abs(err) < 0.8 else 0.0, 0.0,
                       np.clip(1.5 * err, -0.6, 0.6))
            yield
        else:
            if len(path) > 1:
                raise Abort("walking timed out")
        # stop, tuck the right hand low (standing still: the policy balances the changed arm best that way), turn
        # to face the table, then close the last 25 cm slowly; the tucked hand passes under the table edge, clear
        # of the tool. Gentle commands: the policy is least stable with sideways steps and turning combined.
        self.info = "PHASE 1 APPROACH: slowing down"
        for _ in range(int(2 * RATE)):
            self.check_upright()
            self.drive(0.0, 0.0, 0.0)
            yield
        self.stop_walking()
        self.info = "PHASE 1 APPROACH: at the table, tucking the right arm"
        self.q_cmd = None
        for _ in range(int(6 * RATE)):
            self.check_upright()
            self.pub_cmd_vel.publish(Twist())
            if self.step_tuck():
                break
            yield
        self.info = "PHASE 1 APPROACH: facing the table"
        for _ in range(int(20 * RATE)):
            self.check_upright()
            self.step_tuck()
            yaw = math.atan2(self.base[1][1, 0], self.base[1][0, 0])
            eyaw = math.atan2(math.sin(STAND[2] - yaw), math.cos(STAND[2] - yaw))
            if abs(eyaw) < 0.06:
                break
            self.drive(0.0, 0.0, np.clip(1.2 * eyaw, -0.3, 0.3))
            yield
        for _ in range(int(1 * RATE)):  # ramp the turn down before stepping
            self.check_upright()
            self.step_tuck()
            self.drive(0.0, 0.0, 0.0)
            yield
        self.info = "PHASE 1 APPROACH: stepping up to the table"
        good = 0
        # close enough already (the default spawn): no step at all. Small steps next to the table, sideways
        # especially, are where the policy falls; the arm reaches the tool and the screw from anywhere near STAND
        for _ in range(0 if self.at_stand() else int(60 * RATE)):
            self.check_upright()
            self.step_tuck()
            p, R = self.base
            yaw = math.atan2(R[1, 0], R[0, 0])
            ex_w, ey_w = STAND[0] - p[0], STAND[1] - p[1]
            ex, ey = math.cos(yaw) * ex_w + math.sin(yaw) * ey_w, -math.sin(yaw) * ex_w + math.cos(yaw) * ey_w
            eyaw = math.atan2(math.sin(STAND[2] - yaw), math.cos(STAND[2] - yaw))
            self.drive(np.clip(0.8 * ex, -0.1, 0.15), np.clip(0.8 * ey, -0.08, 0.08), np.clip(1.5 * eyaw, -0.3, 0.3))
            good = good + 1 if math.hypot(ex, ey) < 0.1 and abs(eyaw) < 0.1 else 0
            if good >= RATE:
                break
            yield
        else:
            if not self.at_stand():
                raise Abort("could not settle at the standing spot")
        self.stop_walking()
        self.hold_here()
        p, R = self.base
        yaw = math.atan2(R[1, 0], R[0, 0])
        self.info = f"PHASE 1 APPROACH: at the table ({p[0]:.2f}, {p[1]:.2f}, yaw {math.degrees(yaw):.0f} deg)"
        yield from self.wait(2.0)

    def lean(self, pitch, yaw=0.0, roll=0.0, speed=0.3, timeout=12.0):
        """turn / lean the torso to waist yaw `yaw`, roll `roll`, pitch `pitch` (rate limited), the arm's joints held where they
        are (a held tool moves with the torso); True once the torso is there. The waist stays commanded (sent with
        the arm targets) until waist_cmd is set to None: then the walker straightens it."""
        if self.q_cmd is None:
            self.q_cmd = self.arm_q()
        self.arm_active = True
        w = self.waist_q()
        cur = np.array(self.waist_cmd if self.waist_cmd is not None else [w[0], w[1], w[2]], float)
        goal = np.array([yaw, roll, pitch])
        ok = False
        for _ in range(int(timeout * RATE)):
            self.check_upright()
            cur = cur + np.clip(goal - cur, -speed / RATE, speed / RATE)
            self.waist_cmd = cur
            wq = self.waist_q()
            if np.allclose(cur, goal) and np.max(np.abs(np.array(wq) - goal)) < 0.05:
                ok = True
                break
            yield
        self.palm_goal = None  # the palm moved with the torso: the next straight-line move starts where it is now
        return ok

    def work_posture(self):
        """the torso turned to work_yaw (upright) for the tool on the bolts, if it is not already"""
        w = self.waist_q()
        if abs(w[0] - self.work_yaw) > 0.03 or abs(w[1]) > 0.03 or abs(w[2]) > 0.03 or self.waist_cmd is None:
            self.info = f"PHASE 3 POSITIONING: turning the torso to {self.work_yaw:+.2f} rad"
            if not (yield from self.lean(0.0, self.work_yaw)):
                self.get_logger().warn(f"the torso did not turn (waist yaw {self.waist_q()[0]:+.2f} rad: the walker takes "
                                       f"waist targets only with fixed_base)")

    def straighten(self):
        """torso back to upright, facing ahead (then handed back to the walker)"""
        if self.waist_cmd is not None:
            yield from self.lean(0.0, 0.0)
            self.waist_cmd = None

    def camera_pose(self):
        return self.pelvis() @ self.cam.pelvis_to_camera(self.q)

    def locate_bolts(self, frames=8, timeout=20.0):
        """turn and lean the torso, find the ArUco markers, and from each the bolt beside it (flange_vision); straighten up"""
        yield from self.wait_for_data()
        if self.at_stand() and not self.station:
            self.hold_here()
        self.info = "PHASE 0 LOOKING: turning / leaning back to see the flange"
        leaned = yield from self.lean(self.look_pitch, self.look_yaw, self.look_roll)
        if not leaned:
            w = self.waist_q()
            self.get_logger().warn(f"the torso did not turn / lean (waist yaw {w[0]:+.2f}, roll {w[1]:+.2f}, pitch {w[2]:+.2f} rad: the "
                                   f"walker takes waist targets only with fixed_base); looking from here")
        yield from self.wait(1.0)  # settle
        self.info = "PHASE 0 LOOKING: finding the ArUco markers"
        samples, got, seen_frames = {}, 0, 0
        last = None
        for _ in range(int(timeout * RATE)):
            self.check_upright()
            if got >= frames:
                break
            if self.img is not None and self.img is not last and self.depth is not None and self.cam_k is not None:
                last = self.img
                try:
                    m = fv.measure(self.cam_k, fv.image_to_bgr(self.img), fv.depth_to_m(self.depth), self.detector)
                except ValueError as e:
                    raise Abort(f"camera image: {e}")
                T = self.camera_pose()
                for k, v in m.items():
                    samples.setdefault(k, []).append(fv.to_world(T, v))
                got += 1
                seen_frames += bool(m)
            yield
        self.info = "PHASE 0 LOOKING: straightening up"
        yield from self.straighten()
        if got == 0:
            raise Abort("no images from the D435 (/d435/image, /d435/depth_image, /d435/camera_info)")
        found = {k: fv.fuse(v) for k, v in samples.items() if len(v) >= max(2, got // 2)}
        self.bolts.update(found)
        if not found:
            raise Abort(f"no ArUco marker seen in {got} frames")
        parts = []
        for k in sorted(found):
            b = found[k]
            pr = b["protrusion"]
            state = "?" if pr is None else ("tight" if pr < LOOSE_PROTRUSION else f"loose, head {pr * 1000:.1f} mm out")
            parts.append(f"bolt {k} at ({b['bolt'][0]:.3f}, {b['bolt'][1]:.3f}, {b['bolt'][2]:.3f}) {state}")
            self.get_logger().info(f"marker {k}: centre ({b['centre'][0]:.3f}, {b['centre'][1]:.3f}, "
                                   f"{b['centre'][2]:.3f}), bolt by the marker offset ({b['bolt_marker'][0]:.3f}, "
                                   f"{b['bolt_marker'][1]:.3f}, {b['bolt_marker'][2]:.3f}), refined ({b['bolt'][0]:.3f}, "
                                   f"{b['bolt'][1]:.3f}, {b['bolt'][2]:.3f}) [{b['method']}, {b['frames']} frames], "
                                   f"{state}")
        self.info = "PHASE 0 LOOKING: " + "; ".join(parts)

    def pick_up(self):
        yield from self.wait_for_data()
        if self.tool.get("attached") == "1":
            self.info = "already holding the tool"
            return
        if "tool_grasp" not in self.poses:
            raise Abort("power tool not found")
        g, Rg = self.poses["tool_grasp"]
        if np.linalg.norm(g[:2] - self.base[0][:2]) > 0.75:
            raise Abort("the tool is out of reach: WALK TO TABLE first")
        if self.at_stand() and not self.station:
            self.hold_here()  # hold the spot while the arm works (the policy shuffles forward otherwise)
        self.home_grasp = (g.copy(), Rg.copy())
        R_palm = Rg  # palm axes along the tool's: fingers forward (+x), palm facing the handle (+y), up (+z)
        p_grasp = g - R_palm @ PALM_TO_GRASP
        self.info = "PHASE 2 PICKUP: open hand, pre-grasp"
        self.fingers(FINGERS_OPEN)
        self.q_cmd, self.palm_goal = None, None
        back = R_palm @ np.array([-0.10, -0.02, 0.03])
        pre = p_grasp + back
        m = self.palm_measured()
        if m is not None and m[0][2] < pre[2] - 0.03:
            # the hand is tucked low, below the table top: lift it straight up first (it is short of the table's
            # edge there); a straight line to the pre-grasp would cut through the edge and shove the robot
            yield from self.move_palm(np.array([min(m[0][0], pre[0] - 0.08), m[0][1], pre[2] + 0.03]), m[1],
                                      speed=0.08, tol=0.03, rot_tol=0.3)
            m = self.palm_measured()
        if m is not None and m[0][0] > pre[0] - 0.03:
            # the hand starts level with the tool (the walker's forearm-forward hold): pull it straight back first,
            # a sideways move from there would sweep the fingers through the handle
            yield from self.move_palm(np.array([pre[0] - 0.08, m[0][1], max(m[0][2], pre[2])]), m[1], speed=0.08,
                                      tol=0.03, rot_tol=0.3)
        yield from self.move_palm(pre, R_palm, speed=0.10, tol=0.02)
        self.info = "PHASE 2 PICKUP: around the handle"
        yield from self.move_palm(p_grasp + R_palm @ np.array([-0.10, 0.0, 0.0]), R_palm, speed=0.05, tol=0.015)
        yield from self.move_palm(p_grasp, R_palm, speed=0.03, tol=0.012)
        self.info = "PHASE 2 PICKUP: close hand, grasp"
        self.fingers({n: 0.6 * v for n, v in FINGERS_CLOSED.items()})
        yield from self.wait(0.5)
        for _ in range(int(3 * RATE)):
            self.pub_grasp.publish(Bool(data=True))  # repeated: one message can be lost on the way through the bridge
            self.command_palm(p_grasp, R_palm)
            if self.tool.get("attached") == "1":
                break
            yield
        else:
            self.fingers(FINGERS_OPEN)
            raise Abort(f"grasp not made ({self.tool.get('event')})")
        self.fingers(FINGERS_CLOSED)
        self.tip_ip, self.tip_ir, self.tip_ia = np.zeros(3), np.zeros(3), 0.0  # a new grasp: learn the sag afresh
        yield from self.wait(0.5)
        self.info = "PHASE 2 PICKUP: lift"
        yield from self.move_palm(p_grasp + np.array([0, 0, 0.08]), R_palm, speed=0.04, tol=0.02)
        if self.tool.get("attached") != "1":
            raise Abort("the tool came loose")
        self.info = "PHASE 2 PICKUP: holding the tool"

    def align(self):
        yield from self.wait_for_data()
        if self.tool.get("attached") != "1":
            raise Abort("not holding the tool: PICK UP POWER TOOL first")
        self.screw_frame()  # the target must be known
        self.set_motor(0.0)
        yield from self.work_posture()
        self.info = f"PHASE 3 POSITIONING: towards bolt {self.target}"
        # well clear of the head first (the socket's rim 58 mm short of it). Not further back: the palm is 0.30 m
        # behind the tip, and from 100 mm the hand had to come within 15 cm of the chest, where the arm cannot hold
        # the tool level in front of the upper bolts
        p, R = self.tip_target(0.07)
        p_palm, R_palm = self.palm_for_tip(p + np.array([0, 0, 0.02]), R)
        yield from self.move_palm(p_palm, R_palm, speed=0.06, tol=0.03, rot_tol=0.15)
        p_palm, R_palm = self.palm_for_tip(p, R)
        yield from self.move_palm(p_palm, R_palm, speed=0.04, tol=0.02, rot_tol=0.1)
        # onto the axis 45 mm back first (the socket's rim, 12 mm ahead of the tip, then clears the head by 33 mm,
        # more than the arm ever swings while settling: the 50 mm wide socket must not catch on the side of the
        # head), then in along the axis to 30 mm
        self.info = f"PHASE 3 POSITIONING: aligning the socket with bolt {self.target}'s axis"
        try:
            yield from self.servo_tip(0.045, tip_tol=0.005, settle=0.3)
        except Abort:
            # still swinging about the axis: start the integrators afresh and give it one more go
            self.tip_ip, self.tip_ir, self.tip_ia = np.zeros(3), np.zeros(3), 0.0
            self.info = f"PHASE 3 POSITIONING: aligning the socket with bolt {self.target}'s axis (second try)"
            yield from self.servo_tip(0.045, tip_tol=0.005, settle=0.3)
        yield from self.servo_tip(0.03)
        t = self.tool
        self.info = (f"PHASE 3 POSITIONING: aligned, socket {float(t['axial']) * 1000 - SOCKET_DEPTH * 1000:.0f} mm from the head, "
                     f"lateral {float(t['lateral']) * 1000:.1f} mm, angle {float(t['angle_deg']):.1f} deg")

    def index_socket(self, standoff, tol_deg=3.0, timeout=6.0):
        """turn the chuck slowly until the socket's hexagon lines up with the head's (plugin's phase_deg), holding
        the tool on the axis at `standoff`"""
        for _ in range(int(timeout * RATE)):
            ph = math.radians(float(self.tool.get("phase_deg", 0.0)))
            if abs(ph) < math.radians(tol_deg):
                break
            # + motor turns the socket + about the axis, which increases the phase
            self.set_motor(float(np.clip(-4.0 * ph, -1.5, 1.5)))
            yield from self._servo_once(standoff)
        self.set_motor(0.0)
        yield from self._servo_once(standoff)

    def engage(self):
        """push the hex socket onto the hex head: line the hexagons up, then advance along the axis until the head
        is seated in the socket (plugin: engaged). If the rim lands on the head face (phase off), jog the motor
        both ways while pressing lightly, so the socket drops on, like a real socket being fitted."""
        yield from self.wait_for_data()
        if self.tool.get("attached") != "1":
            raise Abort("not holding the tool")
        self.set_motor(0.0)
        for attempt in range(3):
            yield from self.servo_tip(0.03, tip_tol=0.002)
            self.info = "PHASE 4 CONTACT: lining the socket up with the hex head"
            yield from self.index_socket(0.03)
            self.info = "PHASE 4 CONTACT: pushing the socket onto the head"
            standoff = 0.03
            while standoff > -0.003 and self.tool.get("engaged") != "1":
                standoff -= 0.005 / RATE  # 5 mm/s along the axis, staying on it
                yield from self._servo_once(standoff)
            jog = 0
            for k in range(int(4 * RATE)):  # the tip trails the ramp; the rim may sit on the face: jog the motor
                if self.tool.get("engaged") == "1":
                    break
                on_rim = self.tool.get("contact") == "1" and float(self.tool.get("axial", 1)) > 0.006
                if on_rim:
                    jog += 1
                    self.set_motor(0.8 if (jog // RATE) % 2 == 0 else -0.8)
                else:
                    self.set_motor(0.0)
                yield from self._servo_once(-0.003)
            self.set_motor(0.0)
            # sit on the head, pressing lightly (2 mm past the face: the arm is compliant), and check it holds
            for _ in range(int(1.5 * RATE)):
                yield from self._servo_once(-0.002)
            t = self.tool
            if t.get("engaged") == "1" and t.get("bolt") != str(self.target):
                raise Abort(f"the socket went onto bolt {t.get('bolt')}, not bolt {self.target}")
            if t.get("engaged") == "1":
                self.info = (f"PHASE 4 CONTACT: socket on bolt {self.target}'s head, {SOCKET_DEPTH * 1000 - float(t['axial']) * 1000:.1f} mm "
                             f"deep, lateral {float(t['lateral']) * 1000:.1f} mm, angle {float(t['angle_deg']):.1f} deg: "
                             f"ready to drive")
                return
            self.info = f"PHASE 4 CONTACT: socket not seated (attempt {attempt + 1}), backing off"
            yield from self.servo_tip(0.03, tip_tol=0.005)
        raise Abort("could not fit the socket onto the head")

    def _servo_once(self, standoff):
        """one tick of tip servoing at the standoff (no completion check)"""
        self.servo_step(standoff)
        yield

    def chuck_angle(self):
        return float(self.tool.get("chuck_angle", "nan"))

    def screw(self, direction, turns=None):
        """run the tool on the selected bolt; the socket turns the head (physics), the hand follows the head along
        its axis (pitch x the chuck's turns), holding the socket bottom 2 mm off the head face (the head stays 10 mm
        deep in the socket; pressing on it would only add friction and slow the motor).
        direction +1 tightens until the bolt is tight: the head seats on the flange and the motor stalls (the chuck
        stops at full torque); -1 loosens `turns` turns (counted on the chuck). Also stops on STOP TOOL, the bolt's end
        of travel or the socket coming off the head."""
        yield from self.wait_for_data()
        self.screw_frame()
        if self.tool.get("engaged") != "1":
            yield from self.engage()  # backs off, re-aligns on the axis and fits the socket again
        w_cmd = direction * self.tool_speed * 2 * math.pi
        a0 = a_prev = self.chuck_angle()
        f0 = self.face_shift
        # the head cannot go further in than it stood out when the camera saw it (+ 1 mm): bounds the estimate if
        # the chuck turns without the bolt
        pr = self.bolts[self.target]["protrusion"]
        max_in = (pr + 0.001) if pr is not None else None
        self.set_motor(w_cmd)
        what = "tightening" if direction > 0 else "loosening"
        self.info = f"PHASE 5 OPERATION: {what} bolt {self.target} at {self.tool_speed:.2f} rev/s"
        lost = drift = stalled = 0
        result = "stopped"
        for k in range(int(120 * RATE)):
            yield from self._servo_once(DRIVE_STANDOFF)
            t = self.tool
            a = self.chuck_angle()
            if math.isfinite(a) and t.get("engaged") == "1":
                self.face_shift += self.bolt_pitch * (a - a_prev) / (2 * math.pi)  # + turn = head further in
                if max_in is not None:
                    self.face_shift = min(self.face_shift, max_in)
            a_prev = a
            turned = (a - a0) / (2 * math.pi) * direction
            if t.get("engaged") != "1":
                lost += 1
                if lost > 1.0 * RATE:  # the socket is off the head: give up after 1 s
                    self.set_motor(0.0)
                    raise Abort(f"the socket came off the head (contact={t.get('contact')}, aligned={t.get('aligned')}, "
                                f"lateral {float(t['lateral']) * 1000:.1f} mm, axial {float(t['axial']) * 1000:.1f} mm, angle {float(t['angle_deg']):.1f} deg)")
            else:
                lost = 0
            # stalled: the chuck (nearly) stopped while the motor pushes; tight when tightening, the end of the
            # thread when loosening
            if k > 1.0 * RATE and abs(float(t.get("chuck_w", 0))) < 0.15 * abs(w_cmd):
                stalled += 1
            else:
                stalled = 0
            if stalled > 0.5 * RATE:
                result = "tight" if direction > 0 else "at the end of its travel"
                break
            # stop cleanly before the socket comes off: seating degrading (75 % of the plugin's tolerances) or the
            # arm out of reach of the moving head
            if t.get("engaged") == "1" and (float(t["lateral"]) > 0.003 or float(t["angle_deg"]) > 4.5
                                            or abs(float(t["axial"])) > 0.0045 or self.last_ik[0] > 0.005):
                drift += 1
            else:
                drift = 0
            if drift > 0.2 * RATE:
                self.set_motor(0.0)
                raise Abort(f"the arm cannot keep the socket on the head (lateral {float(t['lateral']) * 1000:.1f} mm, "
                            f"axial {float(t['axial']) * 1000:.1f} mm, angle {float(t['angle_deg']):.1f} deg, IK "
                            f"residual {self.last_ik[0] * 1000:.0f} mm)")
            if direction < 0 and turns is not None and turned >= turns:
                result = f"loosened {turned:.2f} turns"
                break
            self.info = (f"PHASE 5 OPERATION: {what} bolt {self.target}, {turned:.2f} turns, head moved "
                         f"{(self.face_shift - f0) * 1000:+.1f} mm")
        else:
            result = "timed out"
        self.set_motor(0.0)
        yield from self.wait(0.5)
        self.info = (f"PHASE 6 COMPLETION: bolt {self.target} {result} ({(self.chuck_angle() - a0) / (2 * math.pi):+.2f} "
                     f"turns, head moved {(self.face_shift - f0) * 1000:+.1f} mm)")
        self.get_logger().info(self.info)
        return result

    def withdraw(self, standoff=0.06):
        """back the socket off the head along the bolt's axis"""
        self.set_motor(0.0)
        yield from self.servo_tip(standoff, tip_tol=0.01, rot_tol=0.1, axial_tol=0.01, settle=0.0)

    def bolt_job(self, action, ids):
        """TIGHTEN / LOOSEN: the bolts by their marker ids, in the order given"""
        yield from self.wait_for_data()
        if not self.at_stand():
            yield from self.walk_to_table()
        yield from self.locate_bolts()  # always a fresh look: bolts may have been turned since the last one
        if ids == "all":
            ids = sorted(self.bolts)
        missing = [i for i in ids if i not in self.bolts]
        if missing:
            raise Abort(f"no marker with id {', '.join(map(str, missing))} found (seen: "
                        f"{', '.join(map(str, sorted(self.bolts))) or 'none'})")
        done = []
        if action == "TIGHTEN":  # nothing to do on a bolt whose head the camera sees seated
            skip = [i for i in ids if self.bolts[i]["protrusion"] is not None
                    and self.bolts[i]["protrusion"] <= LOOSE_PROTRUSION]
        else:  # a bolt already backed out to the end of its thread can't be loosened further
            skip = [i for i in ids if self.bolts[i]["protrusion"] is not None
                    and self.bolts[i]["protrusion"] >= FULLY_OUT_PROTRUSION]
        for i in skip:
            msg = f"bolt {i} already {'tight' if action == 'TIGHTEN' else 'loose'}, skipped"
            self.get_logger().warn(msg)
            done.append(msg)
        ids = [i for i in ids if i not in skip]
        if not ids:
            self.info = f"TASK COMPLETE: {'; '.join(done)} (nothing to do)"
            return
        yield from self.pick_up()
        for i in ids:
            self.target, self.face_shift = i, 0.0
            yield from self.align()
            yield from self.engage()
            if action == "TIGHTEN":
                r = yield from self.screw(+1)
            else:
                r = yield from self.screw(-1, self.loosen_turns)
            done.append(f"bolt {i} {r}")
            # what the bolt's head did is known from the chuck: keep it for the next look at this bolt
            b = self.bolts[i]
            if b["face"] is not None:
                b["face"] = b["face"] + b["axis"] * self.face_shift
                if b["protrusion"] is not None:
                    b["protrusion"] -= self.face_shift
            self.face_shift = 0.0
            self.info = f"PHASE 6 COMPLETION: {'; '.join(done)}; backing off"
            yield from self.withdraw()
        yield from self.release()
        self.info = f"TASK COMPLETE: {'; '.join(done)}"

    def release(self):
        yield from self.wait_for_data()
        self.set_motor(0.0)
        if self.tool.get("attached") != "1":
            self.fingers(FINGERS_OPEN)
            self.release_arm()
            self.info = "not holding the tool"
            return
        self.info = "PHASE 6 COMPLETION: withdrawing the tool"
        if float(self.tool.get("axial", 1)) < 0.08 and float(self.tool.get("lateral", 1)) < 0.03:
            yield from self.servo_tip(0.08, tip_tol=0.01, rot_tol=0.1, settle=0.0)
        if self.waist_cmd is not None:
            self.info = "PHASE 6 COMPLETION: straightening the torso"
            yield from self.straighten()
        if self.home_grasp is not None:
            g, Rg = self.home_grasp
            p_grasp = g - Rg @ PALM_TO_GRASP + np.array([0, 0, 0.008])
            self.info = "PHASE 6 COMPLETION: putting the tool back"
            yield from self.move_palm(p_grasp + np.array([0, 0, 0.08]), Rg, speed=0.05, tol=0.02)
            try:
                yield from self.move_palm(p_grasp, Rg, speed=0.03, tol=0.015, timeout=8.0)
            except Abort:
                # the hand sags a little under the tool: the tool may already rest on the table short of the target
                if self.poses["tool_grasp"][0][2] > g[2] + 0.006:
                    raise
                self.info = "PHASE 6 COMPLETION: tool resting on the table"
        for _ in range(int(1.0 * RATE)):
            self.pub_grasp.publish(Bool(data=False))
            if self.palm_goal is not None:
                self.command_palm(*self.palm_goal)
            yield
        if self.tool.get("attached") == "1":
            raise Abort(f"the plugin did not release the tool (event {self.tool.get('event')}, grasp messages "
                        f"true/false {self.tool.get('grasp_msgs')})")
        self.fingers(FINGERS_OPEN)
        yield from self.wait(1.0)
        m = self.palm_measured()
        if m is not None:
            yield from self.move_palm(m[0] + m[1] @ np.array([-0.12, -0.03, 0.03]), m[1], speed=0.06, tol=0.03)
        self.q_cmd = self.arm_q()
        yield from self.tuck_arm()
        self.info = "PHASE 6 COMPLETION: tool released, arm tucked (ABORT hands the arm back to the walker)"

    def full_sequence(self):
        """START TASK: find the bolts, then tighten every one whose head the camera sees standing out"""
        yield from self.walk_to_table()
        yield from self.locate_bolts()
        loose = [k for k, b in sorted(self.bolts.items())
                 if b["protrusion"] is not None and b["protrusion"] > LOOSE_PROTRUSION]
        if not loose:
            self.info = "TASK COMPLETE: every bolt seen is tight"
            return
        self.get_logger().info(f"loose bolts: {loose}")
        yield from self.bolt_job("TIGHTEN", loose)

def main():
    rclpy.init()
    node = PowerToolTask()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
