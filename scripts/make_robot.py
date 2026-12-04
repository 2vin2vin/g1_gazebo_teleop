#!/usr/bin/env python3
"""Build the Gazebo (Harmonic) version of Unitree's G1 URDF for the walking policy.

Starts from description/g1_29dof_with_hand_rev_1_0.urdf (unitree_ros, unmodified) and, in memory:
  - points the meshes at this folder (absolute file:// paths, so the folder can live anywhere)
  - fixes the 14 Dex3 finger joints in a relaxed pose (the policy doesn't use them)
  - swaps each foot's four 5 mm contact spheres for one thin box over the same corners (steadier contact in DART)
  - adds the motors' rotor inertia (armature) to the links, which the policy was trained with: without it the
    robot creeps forward while standing and curves while walking
  - per body joint: the motor's torque limit, its PD damping as joint damping (applied implicitly by the physics,
    so it stays stable on light links like the wrists), and a JointPositionController for the P part on
    /g1/<joint>/cmd (std_msgs/Float64 through ros_gz_bridge); gains are the ones the policy was trained with
  - a 200 Hz IMU in the pelvis, a joint state publisher and a ground-truth odometry publisher (odom -> pelvis TF)

  python3 make_robot.py > g1_gazebo.urdf     # to inspect the result
"""
import os
import re
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
URDF = os.path.join(ROOT, "description", "g1_29dof_with_hand_rev_1_0.urdf")
MESHES = os.path.join(ROOT, "description", "meshes")

# (joint regex, kp, kd, max torque): Unitree's motor models as trained (unitree_rl_lab UNITREE_G1_29DOF_CFG,
# arms stiffened to 80/2 so they hold still). First match wins. Must match MOTORS in g1_walker.py.
MOTORS = [
    (r".*_hip_(pitch|yaw)_joint", 100.0, 2.0, 88.0),
    (r"waist_yaw_joint", 200.0, 5.0, 88.0),
    (r".*_hip_roll_joint", 100.0, 2.0, 139.0),
    (r".*_knee_joint", 150.0, 4.0, 139.0),
    (r".*_ankle_.*_joint", 40.0, 2.0, 25.0),
    (r"waist_(roll|pitch)_joint", 40.0, 5.0, 25.0),
    (r".*_(shoulder_.*|elbow|wrist_roll)_joint", 80.0, 2.0, 25.0),
    (r".*_wrist_(pitch|yaw)_joint", 80.0, 2.0, 5.0),
]
# Relaxed, slightly curled fingers (inside every finger joint's limits)
FINGERS = {
    "left_hand_index_0_joint": -0.2, "left_hand_index_1_joint": -0.2, "left_hand_middle_0_joint": -0.2,
    "left_hand_middle_1_joint": -0.2, "left_hand_thumb_0_joint": 0.0, "left_hand_thumb_1_joint": 0.0,
    "left_hand_thumb_2_joint": 0.2, "right_hand_index_0_joint": 0.2, "right_hand_index_1_joint": 0.2,
    "right_hand_middle_0_joint": 0.2, "right_hand_middle_1_joint": 0.2, "right_hand_thumb_0_joint": 0.0,
    "right_hand_thumb_1_joint": 0.0, "right_hand_thumb_2_joint": -0.2,
}
FOOT_BOX = ("0.035 0 -0.03", "0.19 0.07 0.01")
# Motor rotor inertia the policy was trained with (Isaac Lab armature, kg m^2). SDF has no armature, so each body
# joint's child link gets a rotor disc's inertia instead: the armature about the joint axis, half of it about the
# other two (which keeps the inertia physically valid).
ARMATURE = 0.01  # centre, size: covers the four contact spheres' footprint


def motor(name):
    return next(m[1:] for m in MOTORS if re.fullmatch(m[0], name))


def _rot(axis, angle):
    """RPY for a rotation of `angle` about a unit axis that is x, y or z (finger joints are)."""
    ax = [float(v) for v in axis.split()]
    return " ".join(f"{angle * a:.6f}" for a in ax)


def build(model_name="g1"):
    tree = ET.parse(URDF)
    robot = tree.getroot()
    robot.set("name", model_name)
    for m in robot.iter("mesh"):
        m.set("filename", "file://" + os.path.join(MESHES, os.path.basename(m.get("filename"))))
    for e in list(robot):
        if e.tag == "mujoco":
            robot.remove(e)

    # body_joints = []
    # for j in robot.findall("joint"):
    #     name = j.get("name")
    #     if name in FINGERS:  # freeze the finger in its relaxed pose
    #         j.set("type", "fixed")
    #         origin = j.find("origin")
    #         rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]
    #         add = [float(v) for v in _rot(j.find("axis").get("xyz"), FINGERS[name]).split()]
    #         origin.set("rpy", " ".join(f"{a + b:.6f}" for a, b in zip(rpy, add)))  # small angles: fine to add
    #         for tag in ("axis", "limit"):
    #             if j.find(tag) is not None:
    #                 j.remove(j.find(tag))
    #     elif j.get("type") == "revolute":
    #         kp, kd, effort = motor(name)
    #         j.find("limit").set("effort", str(effort))
    #         ET.SubElement(j, "dynamics", damping=str(kd), friction="0.0")
    #         body_joints.append((name, kp, effort))
    #         axis = [abs(float(v)) for v in j.find("axis").get("xyz").split()]
    #         inertia = robot.find(f"link[@name='{j.find('child').get('link')}']/inertial/inertia")
    #         for key, a in zip(("ixx", "iyy", "izz"), axis):
    #             inertia.set(key, str(float(inertia.get(key)) + ARMATURE * (a * a + (1 - a * a) / 2)))
    body_joints = []
    finger_joints = []

    for j in robot.findall("joint"):

        name = j.get("name")

        # -----------------------------------------
        # FINGER JOINTS: keep them movable
        # -----------------------------------------
        if name in FINGERS:

            if j.get("type") == "revolute":

                limit = j.find("limit")
                effort = float(limit.get("effort", "5.0"))

                # Keep original URDF position limits.
                # Add a little damping for stable finger movement.
                dynamics = j.find("dynamics")

                if dynamics is None:
                    dynamics = ET.SubElement(j, "dynamics")

                dynamics.set("damping", "0.1")
                dynamics.set("friction", "0.0")

                finger_joints.append((name, effort))

        # -----------------------------------------
        # BODY JOINTS: preserve original walking
        # -----------------------------------------
        elif j.get("type") == "revolute":

            kp, kd, effort = motor(name)

            j.find("limit").set("effort", str(effort))

            ET.SubElement(
                j,
                "dynamics",
                damping=str(kd),
                friction="0.0"
            )

            body_joints.append((name, kp, kd, effort))

            # IMPORTANT:
            # Restore rotor inertia used by the original
            # walking-policy simulation.
            axis = [
                abs(float(v))
                for v in j.find("axis").get("xyz").split()
            ]

            child_link = j.find("child").get("link")

            inertia = robot.find(
                f"link[@name='{child_link}']/inertial/inertia"
            )

            if inertia is None:
                raise RuntimeError(
                    f"Missing inertia for child link of {name}: {child_link}"
                )

            for key, a in zip(("ixx", "iyy", "izz"), axis):

                old_value = float(inertia.get(key))

                inertia.set(
                    key,
                    str(
                        old_value
                        + ARMATURE * (a * a + (1 - a * a) / 2)
                    )
                )

    for side in ("left", "right"):
        foot = robot.find(f"link[@name='{side}_ankle_roll_link']")
        for c in foot.findall("collision"):
            foot.remove(c)
        c = ET.SubElement(foot, "collision", name=f"{side}_foot")
        ET.SubElement(c, "origin", xyz=FOOT_BOX[0], rpy="0 0 0")
        ET.SubElement(ET.SubElement(c, "geometry"), "box", size=FOOT_BOX[1])
        g = ET.SubElement(robot, "gazebo", reference=f"{side}_ankle_roll_link")
        ET.SubElement(g, "mu1").text = "1.0"
        ET.SubElement(g, "mu2").text = "1.0"

    # IMU in the pelvis (the URDF's imu_in_pelvis frame is fixed to it and gets merged into it)
    g = ET.SubElement(robot, "gazebo", reference="pelvis")
    s = ET.SubElement(g, "sensor", name="imu", type="imu")
    ET.SubElement(s, "always_on").text = "1"
    ET.SubElement(s, "update_rate").text = "200"
    ET.SubElement(s, "topic").text = f"/{model_name}/imu"
    
    plugins = ET.SubElement(robot, "gazebo")

    # -----------------------------------------
    # BODY CONTROLLERS
    # Preserve original walking gains
    # -----------------------------------------

    for name, kp, kd, effort in body_joints:

        p = ET.SubElement(
            plugins,
            "plugin",
            filename="gz-sim-joint-position-controller-system",
            name="gz::sim::systems::JointPositionController"
        )

        for tag, val in (
            ("joint_name", name),
            ("topic", f"/{model_name}/{name}/cmd"),
            ("p_gain", str(kp + 170)),
            ("i_gain", "0.0"),
            ("d_gain", str(kd)),
            ("cmd_max", str(effort)),
            ("cmd_min", str(-effort))
        ):
            ET.SubElement(p, tag).text = str(val)

    # -----------------------------------------
    # FINGER CONTROLLERS
    # Separate gains from walking motors
    # -----------------------------------------

    for name, effort in finger_joints:

        p = ET.SubElement(
            plugins,
            "plugin",
            filename="gz-sim-joint-position-controller-system",
            name="gz::sim::systems::JointPositionController"
        )

        for tag, val in (
            ("joint_name", name),
            ("topic", f"/{model_name}/{name}/cmd"),
            ("p_gain", "100.0"),
            ("i_gain", "0.0"),
            ("d_gain", "0.5"),
            ("cmd_max", str(effort)),
            ("cmd_min", str(-effort))
        ):
            ET.SubElement(p, tag).text = str(val)

    # plugins = ET.SubElement(robot, "gazebo")
    # for name, kp,kd, effort in body_joints:
    #     p = ET.SubElement(plugins, "plugin", filename="gz-sim-joint-position-controller-system",
    #                       name="gz::sim::systems::JointPositionController")
    #     for tag, val in (("joint_name", name), ("topic", f"/{model_name}/{name}/cmd"), ("p_gain", str(kp+170)),
    #                      ("i_gain", 0.0), ("d_gain", str(kd)), ("cmd_max", effort), ("cmd_min", -effort)):
    #         ET.SubElement(p, tag).text = str(val)
    p = ET.SubElement(plugins, "plugin", filename="gz-sim-joint-state-publisher-system",
                      name="gz::sim::systems::JointStatePublisher")
    ET.SubElement(p, "topic").text = f"/{model_name}/joint_states"
    p = ET.SubElement(plugins, "plugin", filename="gz-sim-odometry-publisher-system",
                      name="gz::sim::systems::OdometryPublisher")
    for tag, val in (("odom_frame", "odom"), ("robot_base_frame", "pelvis"), ("dimensions", 3),
                     ("odom_publish_frequency", 50), ("odom_topic", f"/{model_name}/odom"),
                     ("tf_topic", f"/{model_name}/tf")):
        ET.SubElement(p, tag).text = str(val)
        all_joints = (
        [name for name, _, _, _ in body_joints]
        + [name for name, _ in finger_joints]
    )

    print(
        f"Body joints: {len(body_joints)}, "
        f"Finger joints: {len(finger_joints)}",
        file=sys.stderr
    )

    return ET.tostring(robot, encoding="unicode"), all_joints
    # return ET.tostring(robot, encoding="unicode"), [n for n, _, _, _ in body_joints]


if __name__ == "__main__":
    urdf, joints = build()
    print(urdf)
    print(f"<!-- {len(joints)} body joints -->", file=sys.stderr)
