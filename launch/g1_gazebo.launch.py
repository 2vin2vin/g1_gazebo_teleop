"""Unitree G1 walking in Gazebo Harmonic (ROS 2 Humble with ros-humble-ros-gzharmonic), driven by /cmd_vel.

  ros2 launch ~/g1_gazebo_teleop/launch/g1_gazebo.launch.py            # Gazebo window
  ros2 launch ~/g1_gazebo_teleop/launch/g1_gazebo.launch.py gui:=false # headless

Starts Gazebo with worlds/warehouse_floor.sdf, spawns the G1 built by scripts/make_robot.py, bridges its topics to
ROS 2 (ros_gz_bridge), publishes its TF (robot_state_publisher) and runs the walking policy (scripts/g1_walker.py).
Then drive it from another terminal:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.4 -p turn:=0.6
"""
import os
import subprocess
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
FIXED_Z = 0.78  # fixed_base: pelvis height in the stance, feet just on the floor


def launch_setup(context):
    urdf, joints = make_robot.build("g1")
    fixed_base = LaunchConfiguration("fixed_base").perform(context).lower() == "true"
    if fixed_base:
        # mount the pelvis on the world where it is spawned (a robot on a workstation stand): the legs only hold
        # their stance, the arm works; the robot cannot walk or fall
        head = '<robot name="g1">'
        assert head in urdf
        urdf = urdf.replace(head, head + '\n  <link name="world"/>\n  <joint name="fixed_base_joint" type="fixed">'
                            '<parent link="world"/><child link="pelvis"/></joint>', 1)
    fd, urdf_file = tempfile.mkstemp(prefix="g1_gazebo_", suffix=".urdf")
    with os.fdopen(fd, "w") as f:
        f.write(urdf)
    # tool_urdf = os.path.join(ROOT, "description", "power_tool.urdf")

    world = LaunchConfiguration("world").perform(context)
    spawn_x = float(LaunchConfiguration("spawn_x").perform(context))
    spawn_y = float(LaunchConfiguration("spawn_y").perform(context))
    spawn_z = FIXED_Z if fixed_base else SPAWN_Z
    if fixed_base and spawn_x == 2.05 and spawn_y == 2.00:
        spawn_x = 2.30  # the default spawn: mounted right at the working spot, in front of table c1
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
              "/g1/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
              "/g1/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
              "/g1/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
              "/g1/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
              "/d435/image@sensor_msgs/msg/Image[gz.msgs.Image",
              "/d435/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
              "/d435/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
              "/d435/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
              "/wrist_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
              "/wrist_cam/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
              "/wrist_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"]
    bridge += [f"/g1/{j}/cmd@std_msgs/msg/Float64]gz.msgs.Double" for j in joints]
    # the bolted flange and the power tool on table c1 (ScrewToolSystem world plugin, plugins/screw_tool): in a
    # bridge of their own, started once the world is loaded. Bridged from launch start (before the world plugin
    # advertised them), one of these topics now and then never got through for the whole run (/power_tool/poses
    # silent while /power_tool/status flowed: 1 launch in 4, and 4 in 6 in a bridge of their own started at once);
    # a bridge started after the plugin is up got them every time. The task cannot work without them.
    tool_bridge = ["/screw/drive_vel@std_msgs/msg/Float64]gz.msgs.Double",
                   "/screw/drive_bolt@std_msgs/msg/Int32]gz.msgs.Int32",
                   "/screw/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
                   "/power_tool/motor@std_msgs/msg/Float64]gz.msgs.Double",
                   "/power_tool/grasp@std_msgs/msg/Bool]gz.msgs.Boolean",
                   "/power_tool/status@std_msgs/msg/String[gz.msgs.StringMsg",
                   "/power_tool/poses@std_msgs/msg/String[gz.msgs.StringMsg"]
    # Gazebo's own create service, with a long timeout: loading the 49 meshes takes longer than the 5 s
    # ros_gz_sim's create waits. It answers once the world (and its plugins) is loaded.
    spawn = ExecuteProcess(output="screen", cmd=[
        "gz", "service", "-s", f"/world/{WORLD_NAME}/create", "--reqtype", "gz.msgs.EntityFactory",
        "--reptype", "gz.msgs.Boolean", "--timeout", "60000",
        "--req", f'sdf_filename: "{urdf_file}" name: "g1" pose: {{position: {{x: {spawn_x} y: {spawn_y} '
                 f'z: {spawn_z}}}}}'])
    return [
        ExecuteProcess(cmd=["gz", "sim", "-r", world] if gui else ["gz", "sim", "-r", "-s", world],
                       output="screen"),
        TimerAction(period=3.0, actions=[spawn]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="g1_bridge", output="screen",
             arguments=bridge, parameters=[{"use_sim_time": True}], remappings=[("/g1/tf", "/tf")]),
        # started once the world is up (the spawn call has returned), so the plugin's topics already exist
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[
            Node(package="ros_gz_bridge", executable="parameter_bridge", name="tool_bridge", output="screen",
                 arguments=tool_bridge, parameters=[{"use_sim_time": True}])])),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": urdf, "use_sim_time": True}],
             remappings=[("joint_states", "/g1/joint_states")]),
        ExecuteProcess(cmd=["python3", os.path.join("/home/sohithvulipe/ws_livox/src/g1_gazebo_teleop", "scripts", "g1_walker.py"), "--ros-args",
                            "-p", "use_sim_time:=true", "-p", f"urdf_file:={urdf_file}", "-p", f"world:={WORLD_NAME}",
                            "-p", f"fixed_base:={str(fixed_base).lower()}"],
                       output="screen",
                       condition=IfCondition(LaunchConfiguration("walker"))),
        # manual bolt drive: commands on /screw/command (BOLT <id>, MOVE IN, MOVE OUT, SET POSITION, ...)
        ExecuteProcess(cmd=["python3", os.path.join(ROOT, "scripts", "screw_controller.py"), "--ros-args",
                            "-p", "use_sim_time:=true"],
                       output="screen",
                       condition=IfCondition(LaunchConfiguration("screw"))),
        # power-tool task: commands on /task/command (TIGHTEN <id>, LOOSEN <id>, LOCATE BOLTS, START TASK, ...)
        ExecuteProcess(cmd=["python3", os.path.join(ROOT, "scripts", "power_tool_task.py"), "--ros-args",
                            "-p", "use_sim_time:=true"],
                       output="screen",
                       condition=IfCondition(LaunchConfiguration("task"))),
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

def build_screw_tool_plugin():
    """plugins/screw_tool/build/libScrewToolSystem.so, compiled with cmake if it is missing or older than the source"""
    src = os.path.join(ROOT, "plugins", "screw_tool")
    build = os.path.join(src, "build")
    lib = os.path.join(build, "libScrewToolSystem.so")
    newest = max(os.path.getmtime(os.path.join(src, f)) for f in ("ScrewToolSystem.cc", "CMakeLists.txt"))
    if not os.path.exists(lib) or os.path.getmtime(lib) < newest:
        print("[g1_gazebo] building the ScrewToolSystem plugin ...", flush=True)
        subprocess.run(["cmake", "-S", src, "-B", build, "-DCMAKE_BUILD_TYPE=Release"], check=True)
        subprocess.run(["cmake", "--build", build, "-j4"], check=True)
    return build


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="false: run Gazebo headless"),
        DeclareLaunchArgument("walker", default_value="true", description="false: no walking policy (debugging)"),
        DeclareLaunchArgument("screw", default_value="true", description="false: no screw-and-nut controller"),
        DeclareLaunchArgument("task", default_value="true", description="false: no power-tool task node"),
        DeclareLaunchArgument("world", default_value=os.path.join(ROOT, "worlds", "warehouse_floor.sdf")),
        # default: in front of table c1, facing it, 25 cm back from the working spot (spawned any closer, the
        # forward-held hand starts inside the tool and knocks it off); START TASK then only steps up. spawn_x:=0
        # spawn_y:=0 for the bay centre
        # true (default): the robot is mounted in place at table c1 and only works with its arm; false: it stands
        # on its own (walking policy) and START TASK walks / steps up to the table
        DeclareLaunchArgument("fixed_base", default_value="true", description="mount the robot at its spawn"),
        DeclareLaunchArgument("spawn_x", default_value="2.05", description="robot spawn x (m), facing +x"),
        DeclareLaunchArgument("spawn_y", default_value="2.00", description="robot spawn y (m)"),
        # numpy's OpenBLAS would run each small matrix product of the walker / task nodes on all cores (~17 of
        # them for the walker), starving Gazebo and delaying the policy
        SetEnvironmentVariable("OPENBLAS_NUM_THREADS", "1"),
        SetEnvironmentVariable("OMP_NUM_THREADS", "1"),
        # Gazebo finds the robot's meshes through their absolute file:// paths; this covers anything relative
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                               os.path.join(ROOT, "description") + os.pathsep +
                               os.environ.get("GZ_SIM_RESOURCE_PATH", "")),
        # the ScrewToolSystem world plugin (screw thread, power tool engagement), built on first launch
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH",
                               build_screw_tool_plugin() + os.pathsep +
                               os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")),
        OpaqueFunction(function=launch_setup),
    ])
