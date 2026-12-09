# `plugins/screw_tool/ScrewToolSystem.cc`

Source: [plugins/screw_tool/ScrewToolSystem.cc](../../../plugins/screw_tool/ScrewToolSystem.cc) · Folder: [plugins/screw_tool/](README.md) · [Docs index](../../README.md)

A Gazebo world system (`ISystemConfigure`, `ISystemPreUpdate`).

**Topics (Gazebo transport):**
- **In:**
  - `/power_tool/motor` (Double, rad/s; positive = clockwise = screw in)
  - `/power_tool/grasp` (Boolean)
  - `/screw/drive_vel` (Double; NaN = let go)
- **Out, at 20 Hz:**
  - `/power_tool/status` (`key=value` pairs)
  - `/power_tool/poses` (`palm`, `tool_grasp`, `tool_tip`, `screw_head`, each as `name:x,y,z,qw,qx,qy,qz`)

| Function | What it does |
|---|---|
| `Configure(...)` | Reads every parameter from the world file. Defaults: names, `head_face`, `screw_axis`, `tip_offset`, `grasp_frame`, `palm_link` with its `palm_parent_link`/`palm_offset` fallback, `palm_to_grasp`, `grasp_max_dist`, `pitch`, the tolerances, `engage_delay`, the drive gains and torque limits, `slide_gain`, `thread_stiffness` and `thread_damping`, `slide_lower` and `slide_upper`. Subscribes to the three input topics and advertises the two output topics. |
| `PreUpdate(info, ecm)` | Runs every physics step, in this order. **Poses:** palm, tool grasp frame, tool tip and screw head face. **Grasp joint:** creates a fixed joint palm→tool when a grasp is requested and the palm is within `grasp_max_dist` of the handle; removes it on release. **Contact:** reads the physics contacts of the bit collision with the head collision, debounced. **Alignment:** `lateral` (tip distance from the screw axis), `angle` (between the tool and screw axes) and `axial` (tip distance before the head face); `aligned` is true when all three are within tolerance. **Engaged:** held, touching, aligned and motor on for `engage_delay`. **Torque:** with the tool engaged, a slipping-bit torque `clamp(gain·(w_tool − w_screw), ±max_torque)`, with the opposite torque applied to the tool body; with the tool not engaged, the manual drive from `/screw/drive_vel`. Plus the thread-stiffness torque. **Thread:** a velocity servo keeps slide = pitch·spin/2π, and the screw stops at the end of its travel (`blocked`). **Chuck:** spins at the motor speed. **Status:** publishes status and poses at 20 Hz. |
| `JointValue(ecm, joint)` | Reads a joint's position or velocity component, creating it on first use. |
| `SetCmd(ecm, joint, value)` | Writes a joint force or velocity command. |
| `Resolve(ecm)` | Finds the entities by name: the screw model's joints and link, and the head collision; the tool's links, chuck joint and bit collision, and turns on contact reporting for the bit; and the robot, which is the newest model named `g1` or `g1_<n>` (the walker respawns it under new names), with its palm link or the parent-link fallback. It retries until everything is found. |
| `OnMotor(msg)` | Stores the commanded motor speed (thread-safe). |
| `OnGrasp(msg)` | Stores the grasp request and counts the messages. |
| `OnDrive(msg)` | Stores the manual drive speed and when it arrived. The manual drive only acts within 0.5 s of the last message. |
