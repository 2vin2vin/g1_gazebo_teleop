# G1 humanoid keyboard teleoperation in Gazebo

A Unitree **G1** humanoid that **walks under a learned policy in Gazebo Harmonic** with **ROS 2 Humble**, driven
from the keyboard (or anything that publishes `/cmd_vel`, such as Nav2).

The walking policy was trained in NVIDIA Isaac Lab (Unitree's G1 29-DOF velocity task, retrained for a smooth gait
with the arms held still) and runs here as a small Python node that needs only **numpy**. No Isaac Sim, GPU or
build step is needed.

## What's in this folder

```
g1_gazebo_teleop/
├── README.md                 this file
├── launch/
│   └── g1_gazebo.launch.py   starts everything: Gazebo, the robot, the ROS-Gazebo bridge, TF, the walking policy
├── scripts/
│   ├── g1_walker.py          the walking policy node: /cmd_vel + joint states + IMU in, joint targets out (50 Hz)
│   └── make_robot.py         builds the Gazebo robot from the URDF (plugins, motor gains, IMU), run by the launch
├── policy/
│   └── g1_smooth_policy.npz  the trained policy's weights (410 -> 512 -> 256 -> 128 -> 15, ELU)
├── worlds/
│   └── warehouse_floor.sdf   a 16 x 16 m bay with walls and three crates, 1 kHz physics
└── description/
    ├── g1_29dof_with_hand_rev_1_0.urdf   Unitree's G1 URDF (unmodified)
    ├── meshes/                           its STL meshes
    └── LICENSE_unitree_ros               BSD-3 licence of the URDF and meshes
```

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo **Harmonic** with the Harmonic build of `ros_gz` (`ros-humble-ros-gzharmonic`). The default Humble pairing,
  Gazebo Fortress, will not work: its bridge cannot talk to Harmonic, and the plugin names differ.

## Install

```bash
# ROS 2 Humble: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html

# Gazebo Harmonic and its ROS 2 Humble bridge, from the OSRF apt repository
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list
sudo apt update
sudo apt install gz-harmonic ros-humble-ros-gzharmonic

# the rest
sudo apt install ros-humble-robot-state-publisher ros-humble-teleop-twist-keyboard python3-numpy
```

Copy this folder anywhere (the paths are worked out from where it is), for example to `~/g1_gazebo_teleop`.

## Run

Terminal 1, the simulation (Gazebo opens with the G1 standing in the bay):

```bash
source /opt/ros/humble/setup.bash
ros2 launch ~/g1_gazebo_teleop/launch/g1_gazebo.launch.py
```

Wait for `[g1_walker]: policy running; drive it on /cmd_vel` (the first start can take 10–20 s while Gazebo loads
the meshes). The robot balances on its own and stands still until it gets a command.

Terminal 2, the keyboard:

```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.4 -p turn:=0.6
```

Keep this terminal focused while you drive:

| Key | Motion |
|---|---|
| `i` | forward |
| `,` | backward |
| `j` / `l` | turn left / right |
| `u` / `o` | forward while turning left / right |
| `J` / `L` (Shift) | step sideways left / right |
| `k` | stop |
| `q` / `z` | all speeds up / down 10 % |

The robot stops when keys stop coming in (after 1 s), so hold a key to keep walking.

### Options

```bash
ros2 launch ~/g1_gazebo_teleop/launch/g1_gazebo.launch.py gui:=false        # headless (no Gazebo window)
ros2 launch ~/g1_gazebo_teleop/launch/g1_gazebo.launch.py world:=/path/to/your_world.sdf
```

A custom world must keep the same `<world name="g1_world">` and the Physics, UserCommands, SceneBroadcaster and Imu
system plugins from `worlds/warehouse_floor.sdf`.

### If it falls

It gets back up on its own: the node prints `fell over; respawning it where it fell`, removes the fallen robot and
spawns a fresh one standing at the same spot, facing the same way (a few seconds while Gazebo loads the meshes),
then carries on. Don't use Gazebo's world reset: it removes the robot, because the robot is added after the world
loads. To start over completely, restart the launch.

## ROS 2 interface

| Topic | Type | |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | in: `linear.x` forward, `linear.y` sideways, `angular.z` turn |
| `/g1/odom` | `nav_msgs/Odometry` | ground-truth pose and velocity of the pelvis |
| `/g1/imu` | `sensor_msgs/Imu` | pelvis IMU, 200 Hz |
| `/g1/joint_states` | `sensor_msgs/JointState` | all joint positions and velocities |
| `/tf` | | `odom -> pelvis` (Gazebo) and the whole body (robot_state_publisher) |
| `/robot_description` | `std_msgs/String` | the robot's URDF |
| `/g1/<joint>/cmd` | `std_msgs/Float64` | the 29 body joints' position targets (from the walker) |

Commands are clamped to what the policy was trained on: forward −0.5 to 1.0 m/s, sideways ±0.4 m/s,
turning ±1.0 rad/s.

**RViz:** `rviz2`, set Fixed Frame to `odom`, add **RobotModel** (Description Topic `/robot_description`) and **TF**.

## How it works

- `make_robot.py` loads Unitree's URDF and, in memory, adds what Gazebo needs: a PD controller on each of the 29 body
  joints with the stiffness, damping and torque limits the policy was trained with (P from Gazebo's
  JointPositionController, D as joint damping, applied implicitly by the physics), the motors' rotor inertia,
  a 200 Hz IMU in the pelvis, joint state and odometry publishers, and flat foot contacts. The 14 finger joints are
  frozen in a relaxed pose.
- `g1_walker.py` runs the policy at 50 Hz on Gazebo's clock. Its input is a 5-step history of the pelvis angular
  velocity, the gravity direction, the command, the 29 joint positions and velocities, and its own last output. It
  sets the 15 leg and waist joints' targets; the arms are held hanging down, as in training.
- The launch spawns the robot through Gazebo's create service and bridges the topics with `ros_gz_bridge`.
- After a fall the walker respawns the robot under a new Gazebo name (`g1_1`, `g1_2`, ...). The ROS topics stay
  the same, and it reads only the current robot's IMU, because Gazebo keeps publishing a removed robot's IMU.

## Measured in this Gazebo setup

Headless, on the default world, with no falls (knocked over on purpose, it respawned standing and walked on):

| Command | Result |
|---|---|
| stand | stands still, under 1° of tilt |
| forward 0.5 m/s | 0.52 m/s, keeps its heading |
| turn 0.6 rad/s | 0.32 rad/s |
| backward 0.3 m/s | 0.13 m/s |
| sideways 0.3 m/s | 0.19 m/s |

Turning, backward and sideways walking are slower than commanded, so ask for more (`q` raises the speeds). Turning
is under-tracked in the simulator it was trained in too; backward and sideways are weaker here than there. Walking
forward is the best-tracked motion.

## Credits and licences

- G1 URDF and meshes: [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros), BSD-3-Clause
  (`description/LICENSE_unitree_ros`).
- The walking policy was trained with [unitree_rl_lab](https://github.com/unitreerobotics/unitree_rl_lab) and
  [Isaac Lab](https://github.com/isaac-sim/IsaacLab).
