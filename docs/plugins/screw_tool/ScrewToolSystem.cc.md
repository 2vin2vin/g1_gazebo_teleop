# `plugins/screw_tool/ScrewToolSystem.cc`

Source: [plugins/screw_tool/ScrewToolSystem.cc](../../../plugins/screw_tool/ScrewToolSystem.cc) · Folder: [plugins/screw_tool/](README.md) · [Docs index](../../README.md)

A Gazebo world system (`ISystemConfigure`, `ISystemPreUpdate`) for the bolted flange and the power tool.

**The bolts:** every `<bolt>` in the plugin's settings (`id`, `name`, `initial_slide`) is a pair of joints
`<name>_slide_joint` (prismatic) and `<name>_spin_joint` (revolute) with the bolt link `<name>_link`, in the model
`bolt_model`. The id is the number of the ArUco marker beside the bolt; the plugin only uses it to label its reports
(the robot finds the bolts by their markers, with the camera).

**How a bolt is turned:** by physics. The tool's hex socket fits over the bolt's hex head, and the motor turns the
socket; its walls push on the head's flats through ordinary contacts. The plugin applies **no** torque between the
tool and the bolt. It only runs the motor (a torque on `chuck_joint`, `clamp(motor_gain·(w_cmd − w_chuck), ±motor_max_torque)`:
a DC motor's torque-speed line), keeps each thread (slide follows spin), holds a bolt at the end of its travel, and
reports what it sees. The reaction torque reaches the tool body, and the hand holding it, through the chuck joint.

**Topics (Gazebo transport):**
- **In:**
  - `/power_tool/motor` (Double, rad/s; positive = clockwise = tighten)
  - `/power_tool/grasp` (Boolean)
  - `/screw/drive_vel` (Double; NaN = let go) and `/screw/drive_bolt` (Int32: which bolt the manual drive turns)
- **Out, at 20 Hz:**
  - `/power_tool/status` (`key=value` pairs): `attached contact aligned engaged bolt motor chuck_w chuck_angle
    motor_torque screw_w manual_torque thread_torque lateral angle_deg axial phase_deg slide spin blocked slides
    robot event`. `bolt` is the id of the bolt the socket is on (or nearest to, across its axis), −1 for none; the
    socket keys (`contact` … `blocked`, `slide`, `spin`, `screw_w`) refer to that bolt. `slides` lists every bolt as
    `id:slide,…`. `chuck_angle` is the chuck joint's angle (the tool's own encoder: the task counts turns with it).
  - `/power_tool/poses` (`palm`, `tool_grasp`, `tool_tip`, and `truth_bolt_<id>` = each head face, as
    `name:x,y,z,qw,qx,qy,qz`). The `truth_bolt_*` poses are for checking the robot's own estimates; the task does not
    use them.

| Function | What it does |
|---|---|
| `Configure(...)` | Reads every parameter from the world file: `bolt_model` and the `<bolt>` list; the collision name prefixes `head_collision` (bolt links) and `socket_collision` (chuck link), `hex_sides` (6), `head_face` (bolt link frame), `screw_axis`, `tip_offset`, `grasp_frame`, `palm_link` with its `palm_parent_link`/`palm_offset` fallback, `palm_to_grasp`, `grasp_max_dist`, `pitch` (2.5 mm), the tolerances, `engage_delay`, `motor_gain` and `motor_max_torque`, the manual-drive gain and torque limit, `slide_gain`, `thread_stiffness` and `thread_damping`, `hold_stiffness`/`hold_damping`/`hold_max_torque`, `slide_lower` (−0.020) and `slide_upper` (0). Subscribes to the four input topics and advertises the two output topics. |
| `PreUpdate(info, ecm)` | Runs every physics step, in this order. **Poses:** palm, tool grasp frame, tool tip. **Grasp joint:** creates a fixed joint palm→tool when a grasp is requested and the palm is within `grasp_max_dist` of the handle; removes it on release. **The socket against every bolt:** `lateral` (socket bottom distance from the bolt's axis), `angle` (between the tool and bolt axes) and `axial` (socket bottom distance before the head face); the bolt reported on is the one the socket is engaged on, else the nearest across its axis. **Contact:** the physics contacts of every `socket*` collision of the chuck with every `head_collision*` of a bolt, debounced, for the reported bolt. **Seating:** `aligned` when all three are within tolerance (the head is inside the socket). **Engaged:** held and seated for `engage_delay` (the hexagons are then locked together). **Hex phase:** `phase_deg`, the socket's rotation relative to the head about the axis, modulo 60°: 0 means the hexagons line up and the socket slides on; while driving it sits at about ±17°, the play in the 2 mm clearance. **Every bolt:** torque from the manual drive (only the bolt on `/screw/drive_bolt`, only within 0.5 s of the last drive message, only while the socket is not on it) plus the thread-stiffness torque; a velocity servo keeps slide = pitch·spin/2π. At the end of its travel (tight, or fully out) a bolt is held (`blocked`) while something drives it further that way (the manual drive, or the motor with the socket engaged on it), so a socket still driving it stalls its motor. The hold is a stiff torque (PD to the angle it stopped at), not a velocity command: gz-sim's physics ignores a joint's velocity command while it also has a force command, and adding/removing the two commands as the bolt toggled between held and free right after a stall went with another bolt being driven now and then. **Motor:** a torque on `chuck_joint` every step, `clamp(motor_gain·(w_cmd − w_chuck), ±motor_max_torque)` (a command of 0 brakes it). Computed explicitly rather than as a velocity command (in DART that is a constraint, and with the grasp joint it set the held tool shaking) or as joint damping (with the light chuck, DART's implicit damping per step is far from d·ω once contacts couple it to the bolt). **Status:** publishes status and poses at 20 Hz. |
| `JointValue(ecm, joint)` | Reads a joint's position or velocity component, creating it on first use. |
| `SetCmd(ecm, joint, value)` | Writes a joint force or velocity command. |
| `CollisionsOf(ecm, link, prefix)` | The collisions of a link whose names start with `prefix`. |
| `Resolve(ecm)` | Finds the entities by name: every bolt's joints and link and its head collisions (`head_collision*`), and sets each bolt's starting position (`initial_slide`, spin on the thread with it) with joint position resets; the tool's links, chuck joint and socket collisions (`socket*`), turning on contact reporting for each socket collision; and the robot, which is the newest model named `g1` or `g1_<n>` (the walker respawns it under new names), with its palm link or the parent-link fallback. It retries until everything is found. |
| `OnMotor(msg)` | Stores the commanded motor speed (thread-safe). |
| `OnGrasp(msg)` | Stores the grasp request and counts the messages. |
| `OnDriveBolt(msg)` | Stores which bolt the manual drive turns. |
| `OnDrive(msg)` | Stores the manual drive speed and when it arrived. The manual drive only acts within 0.5 s of the last message. |
