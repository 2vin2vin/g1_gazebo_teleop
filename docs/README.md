# g1_gazebo_teleop: documentation

These docs follow the package's own layout: every folder of the package has a folder here, with a `README.md`
listing its files, and every important file has its own page. Pages for the main code files describe each
function. To install and run the package, see the [package README](../README.md); every command, with its details,
is in [COMMANDS.md](COMMANDS.md).

```
docs/                                   g1_gazebo_teleop/
├── README.md        (this page)
├── COMMANDS.md      every command, with details
├── launch/                             launch/
│   ├── README.md
│   └── g1_gazebo.launch.py.md          g1_gazebo.launch.py
├── worlds/                             worlds/
│   ├── README.md
│   └── warehouse_floor.sdf.md          warehouse_floor.sdf
│                                       materials/textures/ (ArUco marker images, ids 0-5)
├── plugins/                            plugins/
│   ├── README.md
│   └── screw_tool/                     screw_tool/
│       ├── README.md
│       ├── CMakeLists.txt.md           CMakeLists.txt
│       └── ScrewToolSystem.cc.md       ScrewToolSystem.cc
├── scripts/                            scripts/
│   ├── README.md
│   ├── make_robot.py.md                make_robot.py
│   ├── g1_walker.py.md                 g1_walker.py
│   ├── power_tool_task.py.md           power_tool_task.py
│   ├── g1_arm_kinematics.py.md         g1_arm_kinematics.py
│   ├── flange_vision.py.md             flange_vision.py
│   ├── task_cmd.py.md                  task_cmd.py
│   ├── screw_controller.py.md          screw_controller.py
│   ├── screw_cmd.py.md                 screw_cmd.py
│   └── g1_hand_controller.py.md        g1_hand_controller.py
├── policy/                             policy/
│   ├── README.md
│   └── g1_smooth_policy.npz.md         g1_smooth_policy.npz
└── description/                        description/
    ├── README.md                       (URDFs, licence)
    └── meshes/                         meshes/
        └── README.md
```

## Folders

| Folder | What it holds |
|---|---|
| [launch/](launch/README.md) | The launch file that starts everything |
| [worlds/](worlds/README.md) | The world: bay, 3 tables, bolted flange with an ArUco marker per bolt, power tool |
| [plugins/](plugins/README.md) | The `ScrewToolSystem` Gazebo plugin |
| [scripts/](scripts/README.md) | ROS 2 nodes, helper modules and command-line tools |
| [policy/](policy/README.md) | The trained walking policy |
| [description/](description/README.md) | The G1 URDF, its meshes, the standalone power-tool URDF |

## How it fits together

```
task_cmd.py ──/task/command──► power_tool_task.py ──/g1/arm_targets (+ waist)──► g1_walker.py ──/g1/<joint>/cmd──┐
                                 │  ▲  ▲   │                                                                     │
                 /power_tool/motor│  │  │   │/g1/<finger>/cmd, /cmd_vel                                           ▼
                 /power_tool/grasp│  │  └── /d435/image, /d435/depth_image, /d435/camera_info ◄── g1_bridge ◄─► Gazebo
                                 ▼  │/power_tool/status, /power_tool/poses                     tool_bridge ◄─► (robot,
                  ScrewToolSystem (Gazebo plugin) ◄──/screw/drive_vel, /screw/drive_bolt── screw_controller.py  world)
```

1. The launch builds the plugin if needed and starts Gazebo with the world. It generates the robot from the URDF and
   spawns it in front of table c1. By default the robot is mounted in place (`fixed_base:=true`). The launch also
   starts the ROS↔Gazebo bridges (the plugin's topics in a bridge of their own, started once the world is up) and
   three nodes: `g1_walker.py`, `screw_controller.py` and `power_tool_task.py`.
2. `g1_walker.py` sends a position target to every body joint (50 Hz). With a fixed base it holds the stance; when
   walking it runs the learned policy. In both modes it takes the right arm's targets from `/g1/arm_targets` (with a
   fixed base, the waist's too).
3. `power_tool_task.py` (20 Hz) runs the commands from `task_cmd.py`. To find the bolts it turns its torso left and leans it
   (the flange stands sideways, to its front left) and reads the D435: every bolt has an ArUco marker beside it, at a fixed offset, whose number is the bolt's number
   (`flange_vision.py`). It moves the arm with inverse kinematics, working in closed loop on the palm and tool-tip
   poses that the plugin publishes. It opens and closes the fingers, and switches the grasp and the tool motor
   through the plugin.
4. `ScrewToolSystem` runs every physics step (1 kHz). It enforces each bolt's thread, holds a bolt at the end of
   its travel, runs the tool's motor and attaches or detaches the tool to the palm. The tool's socket turns a bolt
   through physics contacts; the plugin adds no torque between them.
