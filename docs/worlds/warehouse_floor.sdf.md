# `worlds/warehouse_floor.sdf`

Source: [worlds/warehouse_floor.sdf](../../worlds/warehouse_floor.sdf) · Folder: [worlds/](README.md) · [Docs index](../README.md)

- **Physics:** DART at a 1 ms step, real time. The world loads the physics, user-commands, scene-broadcaster and IMU
  systems.
- **floor:** a 40 × 40 m plane, friction 1.0.
- **walls:** 16 × 16 m bay, 1 m high.
- **crates (the 3 tables):**
  - `c1` at (3, 2), 0.8 m cube. This is the work table.
  - `c2` at (−2.5, 3), rotated 0.4 rad.
  - `c3` at (1, −3.5), 1.2 × 0.8 × 0.8 m.
- **`screw_nut_mechanism`:** sits on c1, model frame at (3, 2, 1.05), which is the nut centre. The screw axis is +x.
  - `screw_base`: plate, pillar and nut, fixed to the world.
  - `screw_slide_joint`: prismatic, −0.10 to +0.12 m; `screw_carriage` rides on it.
  - `screw_spin_joint`: revolute; `screw_link` (rod, head, slot) spins on it.
  - Slide 0 means the screw is half inserted; positive slide moves it in.
  - The spin joint's friction is the thread friction.
  - A `JointStatePublisher` publishes `/screw/joint_states` at 100 Hz.
- **`power_tool`:** a pistol-grip screwdriver on c1 at (2.70, 1.80), with its own links:
  - `tool_base_link`: battery and handle.
  - `tool_barrel_link`: the barrel.
  - `tool_chuck_link`: the chuck and bit, on revolute `chuck_joint`.
  - Frames `grasp_frame` (handle centre) and `tool_tip_frame` (bit tip).
  - The bit and the screw head are frictionless, so torque reaches the screw only through the plugin.
- **`ScrewToolSystem` plugin settings:** model, link, joint and collision names; screw pitch 10 mm/rev; the
  alignment tolerances (lateral 6 mm, angle, axial 6 mm); torque limits; thread stiffness; slide range; and the
  palm parent link and offset (`right_wrist_yaw_link`, 0.0415 −0.003 0).
