# `plugins/screw_tool/ScrewToolSystem.cc`

Source: [plugins/screw_tool/ScrewToolSystem.cc](../../../plugins/screw_tool/ScrewToolSystem.cc) · Folder: [plugins/screw_tool/](README.md) · [Docs index](../../README.md)

A Gazebo world system (`ISystemConfigure`, `ISystemPreUpdate`).

**How the screw is turned:** by physics. The tool's hex socket fits over the screw's hex head, and the motor turns the
socket; its walls push on the head's flats through ordinary contacts. The plugin applies **no** torque between the tool
and the screw. It only runs the motor (a torque on `chuck_joint`, `clamp(motor_gain·(w_cmd − w_chuck), ±motor_max_torque)`:
a DC motor's torque-speed line), keeps the thread (slide follows spin) and reports what it sees. The reaction torque reaches the tool
body, and the hand holding it, through the chuck joint.

**Topics (Gazebo transport):**
- **In:**
  - `/power_tool/motor` (Double, rad/s; positive = clockwise = screw in)
  - `/power_tool/grasp` (Boolean)
  - `/screw/drive_vel` (Double; NaN = let go)
- **Out, at 20 Hz:**
  - `/power_tool/status` (`key=value` pairs): `attached contact aligned engaged motor chuck_w motor_torque screw_w manual_torque
    lateral angle_deg axial phase_deg slide spin blocked robot event`
  - `/power_tool/poses` (`palm`, `tool_grasp`, `tool_tip`, `screw_head`, each as `name:x,y,z,qw,qx,qy,qz`)

| Function | What it does |
|---|---|
| `Configure(...)` | Reads every parameter from the world file. Defaults: names, the collision name prefixes `head_collision` (screw link) and `socket_collision` (chuck link), `hex_sides` (6), `head_face`, `screw_axis`, `tip_offset`, `grasp_frame`, `palm_link` with its `palm_parent_link`/`palm_offset` fallback, `palm_to_grasp`, `grasp_max_dist`, `pitch`, the tolerances, `engage_delay`, `motor_gain` and `motor_max_torque`, the manual-drive gain and torque limit, `slide_gain`, `thread_stiffness` and `thread_damping`, `slide_lower` and `slide_upper`. Subscribes to the three input topics and advertises the two output topics. |
| `PreUpdate(info, ecm)` | Runs every physics step, in this order. **Poses:** palm, tool grasp frame, tool tip and screw head face. **Grasp joint:** creates a fixed joint palm→tool when a grasp is requested and the palm is within `grasp_max_dist` of the handle; removes it on release. **Contact:** reads the physics contacts of every `socket*` collision of the chuck with every `head_collision*` of the screw, debounced. **Seating:** `lateral` (socket bottom distance from the screw axis), `angle` (between the tool and screw axes) and `axial` (socket bottom distance before the head face); `aligned` is true when all three are within tolerance, which means the head is inside the socket. **Engaged:** held and seated for `engage_delay` (the hexagons are then locked together; the motor need not be on). **Hex phase:** `phase_deg`, the socket's rotation relative to the head about the axis, modulo 60°: 0 means the hexagons line up and the socket slides on; while driving it sits at about ±17°, the play in the 2 mm clearance. **Torque on the screw:** only the manual drive from `/screw/drive_vel`, and only while the socket is not on the head, plus the thread-stiffness torque. **Thread:** a velocity servo keeps slide = pitch·spin/2π. At the end of its travel the spin joint is held (`blocked`) while something drives it further that way (the manual drive, or the motor with the socket engaged), so a socket still driving it stalls its motor. **Motor:** a torque on `chuck_joint` every step, `clamp(motor_gain·(w_cmd − w_chuck), ±motor_max_torque)` (a command of 0 brakes it). Computed explicitly rather than as a velocity command (in DART that is a constraint, and with the grasp joint it set the held tool shaking) or as joint damping (with the light chuck, DART's implicit damping per step is far from d·ω once contacts couple it to the screw). **Status:** publishes status and poses at 20 Hz. |
| `JointValue(ecm, joint)` | Reads a joint's position or velocity component, creating it on first use. |
| `SetCmd(ecm, joint, value)` | Writes a joint force or velocity command. |
| `CollisionsOf(ecm, link, prefix)` | The collisions of a link whose names start with `prefix`. |
| `Resolve(ecm)` | Finds the entities by name: the screw model's joints and link, and the head collisions (`head_collision*`); the tool's links, chuck joint and socket collisions (`socket*`), and turns on contact reporting for each socket collision; and the robot, which is the newest model named `g1` or `g1_<n>` (the walker respawns it under new names), with its palm link or the parent-link fallback. It retries until everything is found. |
| `OnMotor(msg)` | Stores the commanded motor speed (thread-safe). |
| `OnGrasp(msg)` | Stores the grasp request and counts the messages. |
| `OnDrive(msg)` | Stores the manual drive speed and when it arrived. The manual drive only acts within 0.5 s of the last message. |
