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
  - `screw_spin_joint`: revolute; `screw_link` (rod and hex head) spins on it.
  - **Hex head:** 32 mm across flats, 12 mm thick, face at x = −0.162 in the screw link. Its collision is three
    boxes (32 × 18.5 mm, turned 0°, 60°, 120° about the axis) whose union is the hexagon; DART has no prism shape.
    Frictionless: it is turned by the socket's form fit, and the socket slides freely along it. A dark mark across
    the face shows its rotation.
  - Slide 0 means the screw is half inserted; positive slide moves it in.
  - The spin joint's friction is the thread friction.
  - A `JointStatePublisher` publishes `/screw/joint_states` at 100 Hz.
  - **ArUco marker** on `screw_base`, standing on top of the nut and facing the robot (−x):
    - Dictionary `DICT_4X4_50`, ID 0, 0.03 m square (black border included), on a white backing plate that leaves a
      7.5 mm white margin.
    - Fixed offset: the marker centre is 0.08 m straight above the nut centre (on the screw axis), at world
      (3.00, 2.00, 1.13); the marker face is at x = 2.999. The screw slides through the nut, but its axis never
      moves, so the marker always sits 0.08 m above the screw axis. The screw head (slide 0) is at x = 2.844.
    - Marker axes (OpenCV pose convention): x = world −y, y = world +z, z (out of the marker) = world −x.
    - Self-lit (emissive): the sun shines towards −x, so this face would otherwise be dark.
    - Texture: `worlds/materials/textures/aruco_4x4_50_id0.png`.
    - The D435 sees it only if its pitch is reduced: at the mounted 0.83 rad (about 48° down) the top of the image
      ends at the screw head. With 0.54 rad, a test camera at the D435's position detected ID 0 at 0.65 m, about
      22 px across.
- **`power_tool`:** a pistol-grip screwdriver on c1 at (2.70, 1.80), with its own links:
  - `tool_base_link`: battery and handle.
  - `tool_barrel_link`: the barrel.
  - `tool_chuck_link`: the chuck (36 mm) and a hex socket, on revolute `chuck_joint`. Its axial inertia (5e-4 kg m²) includes the
    motor's geared drive train, which keeps the plugin's 1 kHz motor torque loop stable.
  - **Hex socket:** shank, a bottom plate (`socket_bottom`) and six 4 mm walls (`socket_wall_0..5`) making a hex
    hole 36 mm across flats and 12 mm deep: 2 mm clearance a side over the head, about ±17° of play. Frictionless.
  - Frames `grasp_frame` (handle centre) and `tool_tip_frame` (the socket bottom, where the head face rests:
    chuck x = 0.08).
  - The socket turns the head through physics contacts only; nothing else transmits torque.
- **`ScrewToolSystem` plugin settings:** model, link, joint and collision names; screw pitch 10 mm/rev; the
  collision prefixes (`head_collision`, `socket`) and `hex_sides`; the seating tolerances (lateral 4 mm, angle 6°,
  axial 6 mm: the head at least 6 mm into the socket); the motor (`motor_gain` 0.25 N m per rad/s,
  `motor_max_torque` 2 N m); the manual-drive gain; thread stiffness; slide range; and the
  palm parent link and offset (`right_wrist_yaw_link`, 0.0415 −0.003 0).
