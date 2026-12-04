"""Unitree G1 walking in Gazebo Harmonic (ROS 2 Humble with ros-humble-ros-gzharmonic), driven by /cmd_vel.

  ros2 launch ~/g1_gazebo_teleop/launch/g1_gazebo.launch.py            # Gazebo window
  ros2 launch ~/g1_gazebo_teleop/launch/g1_gazebo.launch.py gui:=false # headless

Starts Gazebo with worlds/warehouse_floor.sdf, spawns the G1 built by scripts/make_robot.py, bridges its topics to
ROS 2 (ros_gz_bridge), publishes its TF (robot_state_publisher) and runs the walking policy (scripts/g1_walker.py).
Then drive it from another terminal:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.4 -p turn:=0.6
"""
import os
import sys
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import make_robot  # noqa: E402

WORLD_NAME = "g1_world"  # the <world name> in the world file
SPAWN_Z = 0.80  # pelvis height with straight legs; it settles into the stance


def launch_setup(context):
    urdf, joints = make_robot.build("g1")
    fd, urdf_file = tempfile.mkstemp(prefix="g1_gazebo_", suffix=".urdf")
    with os.fdopen(fd, "w") as f:
        f.write(urdf)
    # tool_urdf = os.path.join(ROOT, "description", "power_tool.urdf")

    world = LaunchConfiguration("world").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
              "/g1/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
              "/g1/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
              "/g1/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
              "/g1/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"]
    bridge += [f"/g1/{j}/cmd@std_msgs/msg/Float64]gz.msgs.Double" for j in joints]
    return [
        ExecuteProcess(cmd=["gz", "sim", "-r", world] if gui else ["gz", "sim", "-r", "-s", world],
                       output="screen"),
        # Gazebo's own create service, with a long timeout: loading the 49 meshes takes longer than the 5 s
        # ros_gz_sim's create waits
        TimerAction(period=3.0, actions=[ExecuteProcess(output="screen", cmd=[
            "gz", "service", "-s", f"/world/{WORLD_NAME}/create", "--reqtype", "gz.msgs.EntityFactory",
            "--reptype", "gz.msgs.Boolean", "--timeout", "60000",
            "--req", f'sdf_filename: "{urdf_file}" name: "g1" pose: {{position: {{z: {SPAWN_Z}}}}}'])]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="g1_bridge", output="screen",
             arguments=bridge, parameters=[{"use_sim_time": True}], remappings=[("/g1/tf", "/tf")]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": urdf, "use_sim_time": True}],
             remappings=[("joint_states", "/g1/joint_states")]),
        ExecuteProcess(cmd=["python3", os.path.join("/home/sohithvulipe/ws_livox/src/g1_gazebo_teleop", "scripts", "g1_walker.py"), "--ros-args",
                            "-p", "use_sim_time:=true", "-p", f"urdf_file:={urdf_file}", "-p", f"world:={WORLD_NAME}"],
                       output="screen",
                       condition=IfCondition(LaunchConfiguration("walker"))),
    #     ExecuteProcess(
    #     cmd=[
    #         "gz", "service",
    #         "-s", f"/world/{WORLD_NAME}/create",
    #         "--reqtype", "gz.msgs.EntityFactory",
    #         "--reptype", "gz.msgs.Boolean",
    #         "--timeout", "60000",
    #         "--req",
    #         f'sdf_filename: "{tool_urdf}" name: "power_tool" '
    #         'pose: {position: {x: 0, y: 0, z: 1}}'
    #     ],
    #     output="screen"
    # )
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="false: run Gazebo headless"),
        DeclareLaunchArgument("walker", default_value="true", description="false: no walking policy (debugging)"),
        DeclareLaunchArgument("world", default_value=os.path.join(ROOT, "worlds", "warehouse_floor.sdf")),
        # Gazebo finds the robot's meshes through their absolute file:// paths; this covers anything relative
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                               os.path.join(ROOT, "description") + os.pathsep +
                               os.environ.get("GZ_SIM_RESOURCE_PATH", "")),
        OpaqueFunction(function=launch_setup),
    ])
