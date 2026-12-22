#!/usr/bin/env python3
"""Manual drive for the bolts of the flange joint on table c1 (worlds/warehouse_floor.sdf, model bolted_flange).

The flanges are fixed to the world. Each bolt is a real screw in the simulation: it turns on bolt_<k>_spin_joint
when a torque overcomes the thread friction, and the ScrewToolSystem plugin enforces the thread every physics step
(slide = pitch * spin / 2 pi, right-hand: clockwise seen from the head tightens it). This node is a "hand on a
bolt": it asks the plugin to turn the selected bolt at a speed (torque-limited), and lets go when it is done, so the
thread friction holds it. While the power tool is engaged on that bolt, the tool drives it and this node is ignored.

  in   /screw/command       std_msgs/String  BOLT <id> | MOVE IN | MOVE OUT | ROTATE CLOCKWISE | ROTATE ANTICLOCKWISE
                                             | STOP | SET POSITION <metres>   (case-insensitive; "BOLT 2 MOVE OUT"
                                               selects and commands at once; position 0 = tight, - = loosened,
                                               travel -0.020 .. 0; SET POSITION -0.005 = head 5 mm out)
       /screw/joint_states  sensor_msgs/JointState (from Gazebo)
  out  /screw/drive_vel     std_msgs/Float64 spin speed for the plugin (rad/s), NaN = let go
       /screw/drive_bolt    std_msgs/Int32 the bolt (marker id) the drive turns
       /screw/state         std_msgs/String one-line status of the selected bolt, 5 Hz

MOVE IN = ROTATE CLOCKWISE = tighten; MOVE OUT = ROTATE ANTICLOCKWISE = loosen: a bolt in a fixed nut cannot turn
without moving. Motion is smooth: the speed ramps with `accel`, and SET POSITION slows down to stop on the goal.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Int32, String


def joint_names(bolt):
    return f"bolt_{bolt}_slide_joint", f"bolt_{bolt}_spin_joint"


class ScrewController(Node):
    def __init__(self):
        super().__init__("screw_controller")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.pitch = p("pitch", 0.0025)    # m per revolution; must match <pitch> of the plugin in the world file
        self.speed = p("speed", 0.0025)    # m/s along the axis (0.0025 = 1 rev/s)
        self.accel = p("accel", 0.005)     # m/s^2
        self.lower = p("lower", -0.020)    # travel, as the prismatic joint limits in the world file
        self.upper = p("upper", 0.0)
        self.bolt = p("bolt", 0)           # the bolt (marker id) commanded
        self.tolerance = p("tolerance", 0.0002)  # m, SET POSITION is done within this
        self.rate = p("rate", 50.0)

        self.mode, self.goal, self.dir = "HOLD", None, 0.0  # HOLD | MOVE | STOP | GOAL
        self.u = 0.0                       # commanded speed along the axis, m/s (signed)
        self.meas = None                   # (slide m, spin rad, spin velocity rad/s)
        self.last = None

        self.pub_drive = self.create_publisher(Float64, "/screw/drive_vel", 10)
        self.pub_bolt = self.create_publisher(Int32, "/screw/drive_bolt", 10)
        self.pub_state = self.create_publisher(String, "/screw/state", 10)
        self.create_subscription(String, "/screw/command", self.on_command, 10)
        self.create_subscription(JointState, "/screw/joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(0.2, self.report)
        self.get_logger().info(
            f"bolt drive up (pitch {self.pitch * 1000:.1f} mm/rev, {self.speed * 1000:.1f} mm/s, travel "
            f"{self.lower:+.3f}..{self.upper:+.3f} m, bolt {self.bolt}); commands on /screw/command")

    def on_joints(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        SLIDE, SPIN = joint_names(self.bolt)
        if SLIDE in idx and SPIN in idx:
            v = m.velocity[idx[SPIN]] if len(m.velocity) > idx[SPIN] else 0.0
            self.meas = (m.position[idx[SLIDE]], m.position[idx[SPIN]], v)

    def on_command(self, msg):
        words = msg.data.strip().upper().replace("_", " ").split()
        if len(words) >= 2 and words[0] == "BOLT" and words[1].isdigit():
            if self.mode in ("MOVE", "GOAL") or self.u != 0.0:
                self.pub_drive.publish(Float64(data=float("nan")))  # let go of the one it was turning
            self.bolt, self.meas = int(words[1]), None
            self.mode, self.goal, self.u = "HOLD", None, 0.0
            self.get_logger().info(f"bolt {self.bolt} selected")
            words = words[2:]
            if not words:
                return
        cmd = " ".join(words)
        if cmd in ("MOVE IN", "IN", "ROTATE CLOCKWISE", "ROTATE CW", "CLOCKWISE", "CW"):
            self.mode, self.goal, self.dir = "MOVE", None, +1.0
        elif cmd in ("MOVE OUT", "OUT", "ROTATE ANTICLOCKWISE", "ROTATE COUNTERCLOCKWISE", "ROTATE CCW",
                     "ANTICLOCKWISE", "COUNTERCLOCKWISE", "CCW"):
            self.mode, self.goal, self.dir = "MOVE", None, -1.0
        elif cmd == "STOP":
            self.mode, self.goal = "STOP", None
        elif len(words) == 3 and words[:2] == ["SET", "POSITION"]:
            try:
                x = float(words[2])
            except ValueError:
                return self.get_logger().warn(f"bad position in '{msg.data}'")
            goal = min(max(x, self.lower), self.upper)
            if goal != x:
                self.get_logger().warn(f"{x:+.3f} m is outside the travel; going to {goal:+.3f} m")
            self.mode, self.goal = "GOAL", goal
        else:
            return self.get_logger().warn(
                f"unknown command '{msg.data}' (BOLT <id>, MOVE IN, MOVE OUT, ROTATE CLOCKWISE, ROTATE ANTICLOCKWISE, "
                "STOP, SET POSITION <m>)")
        self.get_logger().info(f"command: {msg.data.strip()}")

    def tick(self):
        if self.meas is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last is None else min(max(now - self.last, 0.0), 0.1)
        self.last = now
        s = self.meas[0]
        a = self.accel
        if self.mode == "MOVE":
            room = (self.upper - s) if self.dir > 0 else (s - self.lower)
            want = self.dir * min(self.speed, math.sqrt(max(0.0, 2 * a * room)))  # brake for the end of travel
            if room <= self.tolerance:
                self.mode = "STOP"
                self.get_logger().info(f"end of travel at {s:+.4f} m")
        elif self.mode == "GOAL":
            err = self.goal - s
            want = math.copysign(min(self.speed, math.sqrt(2 * a * abs(err)), 5.0 * abs(err)), err)
            if abs(err) <= self.tolerance:
                self.mode, want, self.u = "HOLD", 0.0, 0.0
                self.get_logger().info(f"at {s:+.4f} m")
        else:
            want = 0.0
        self.u += max(-a * dt, min(a * dt, want - self.u))
        if self.mode == "STOP" and self.u == 0.0:
            self.mode = "HOLD"
        w = self.u * 2 * math.pi / self.pitch  # rad/s
        # HOLD: let go (NaN), the thread friction holds the bolt and the power tool may drive it
        self.pub_bolt.publish(Int32(data=int(self.bolt)))
        self.pub_drive.publish(Float64(data=float("nan") if self.mode == "HOLD" else w))

    def report(self):
        if self.meas is None:
            return
        s, th, w = self.meas
        self.pub_state.publish(String(data=(
            f"bolt={self.bolt} mode={self.mode} pos={s:+.4f}m angle={th:+.2f}rad turns={th / (2 * math.pi):+.2f} "
            f"speed={w / (2 * math.pi):+.2f}rev/s" + (f" goal={self.goal:+.4f}m" if self.goal is not None else ""))))


def main():
    rclpy.init()
    node = ScrewController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
