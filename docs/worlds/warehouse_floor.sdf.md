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
- **`bolted_flange`:** a blind flange bolted to a pipe's flange by six hex-head bolts, **turned sideways** at the
  front edge of c1. Model frame at (2.55, 2.25, 1.07), yaw 90°: the centre of the blind flange's front face. The
  face looks towards −y, i.e. to the right of the robot at its working spot (2.30, 2.00, facing +x), so the bolts
  are horizontal and perpendicular to the robot's facing. Model +x = world +y (into the flange) is every bolt's
  axis. The flange overhangs the table edge (x 2.60); the pipe runs +y, away from the robot.
  - `flange_base` (fixed to the world): the blind flange (270 mm diameter, 20 mm thick, painted blue), a gasket line,
    the pipe's flange, its hub, the pipe (140 mm diameter) running along model +x, a floor stand under the pipe
    (saddle, column and foot plate, just in front of the table), the six nuts behind the pipe flange, and the six
    ArUco markers.
  - **Bolts:** M20-size, on a 60 mm radius bolt circle. Bolt k sits at clock angle 30° + 60°·k seen facing the
    flange face (clockwise from 12 o'clock): bolt 0 at 1 o'clock, 1 at 3, 2 at 5, 3 at 7, 4 at 9, 5 at 11. Facing the
    face you look along +y, so "right" is +x: bolt 1 is the one nearest the table, bolt 4 the one nearest the
    robot. Each is
    `bolt_<k>_slide_joint` (prismatic, −0.020 to 0 m) → `bolt_<k>_carriage` → `bolt_<k>_spin_joint` (revolute) →
    `bolt_<k>_link` (shank and hex head). Slide 0 = tight (head seated on the flange face); negative = loosened,
    the head that far out. Spin positive = clockwise seen from the head = tightening. The spin joint's friction is
    the thread friction. Start: even bolts 8 mm loose, odd bolts tight (set by the plugin's `initial_slide`).
  - **Hex head:** 32 mm across flats, 12 mm thick, its face at x = −0.012 in the bolt link. Its collision is three
    boxes (32 × 18.5 mm, turned 0°, 60°, 120° about the axis) whose union is the hexagon; DART has no prism shape.
    Frictionless: it is turned by the socket's form fit, and the socket slides freely along it. A dark mark across
    the face shows its rotation.
  - **ArUco markers:** one per bolt, `DICT_4X4_50`, id = the bolt's number, 30 mm square (black border included) on
    a 42 mm white backing (6 mm quiet zone), both self-lit (so they read the same in any light). Marker k sits 45 mm radially OUT from bolt k's centre (centre on a 105 mm radius), turned so that its
    top edge points away from the flange centre. So for every marker the same rule finds its bolt: in the marker's
    own frame (OpenCV: x right, y up, z out of the marker), bolt axis = marker centre − 0.045 m · y, direction −z.
    The marker surface is 3 mm in front of the flange face. Textures:
    `worlds/materials/textures/aruco_4x4_50_id<k>.png`.
  - **Seen by the D435:** upright, the camera (tilted 0.83 rad down on the torso) shows the flange only up to about
    1.08 m, so the upper markers are cut off. Leaned back 0.35 rad at the waist (the task does this to look), it
    shows up to about 1.2 m: all six markers, about 20 px across, 0.67–0.70 m away.
  - **Placement:** low enough to be seen, high enough that the tool's battery, 0.175 m below the socket, clears the
    table at the lowest bolts (1.018 m); 3.5 cm left of the tool standing on the table.
  - A `JointStatePublisher` publishes all twelve bolt joints on `/screw/joint_states` at 100 Hz.
- **`power_tool`:** a pistol-grip screwdriver on c1 at (2.70, 1.80), with its own links:
  - `tool_base_link`: battery and handle.
  - `tool_barrel_link`: the barrel.
  - `tool_chuck_link`: the chuck (36 mm) and a hex socket, on revolute `chuck_joint`. Its axial inertia (5e-4 kg m²) includes the
    motor's geared drive train, which keeps the plugin's 1 kHz motor torque loop stable.
  - **Hex socket:** shank, a bottom plate (`socket_bottom`) and six 4 mm walls (`socket_wall_0..5`) making a hex
    hole 36 mm across flats and 12 mm deep: 2 mm clearance a side over the head, about ±17° of play. Frictionless.
  - Frames `grasp_frame` (handle centre) and `tool_tip_frame` (the socket bottom, where the head face rests:
    chuck x = 0.08).
  - The socket turns a bolt's head through physics contacts only; nothing else transmits torque.
- **`ScrewToolSystem` plugin settings:** `bolt_model` and one `<bolt>` per bolt (`id`, `name`, `initial_slide`);
  tool link, joint and collision names; thread pitch 2.5 mm/rev and travel −0.020 to 0; the
  collision prefixes (`head_collision`, `socket`) and `hex_sides`; the seating tolerances (lateral 4 mm, angle 6°,
  axial 6 mm: the head at least 6 mm into the socket); the motor (`motor_gain` 0.25 N m per rad/s,
  `motor_max_torque` 2 N m); the manual-drive gain; thread stiffness; and the
  palm parent link and offset (`right_wrist_yaw_link`, 0.0415 −0.003 0).
