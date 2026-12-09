# `launch/g1_gazebo.launch.py`

Source: [launch/g1_gazebo.launch.py](../../launch/g1_gazebo.launch.py) · Folder: [launch/](README.md) · [Docs index](../README.md)

This launch file starts the whole simulation.

**Arguments:**

| Argument | Default | Effect |
|---|---|---|
| `gui` | `true` | `false` runs Gazebo headless |
| `walker` | `true` | start `g1_walker.py` |
| `screw` | `true` | start `screw_controller.py` |
| `task` | `true` | start `power_tool_task.py` |
| `world` | `worlds/warehouse_floor.sdf` | world file |
| `fixed_base` | `true` | mount the pelvis on the world: the robot stands at the table and only uses its arm. `false`: free-standing, walking robot |
| `spawn_x`, `spawn_y` | `2.05`, `2.00` | spawn position, facing +x. With `fixed_base` the default becomes `2.30, 2.00` (the working spot) |

**Constants:**
- `WORLD_NAME`: the world name inside the world file.
- `SPAWN_Z = 0.80`: spawn height of a free-standing robot (straight legs).
- `FIXED_Z = 0.78`: spawn height of a mounted robot (stance height).

| Function | What it does |
|---|---|
| `launch_setup(context)` | Builds the robot URDF with `make_robot.build("g1")`. With `fixed_base` it adds a `world`→`pelvis` fixed joint. It writes the URDF to a temp file and returns the actions to run: start Gazebo (`gz sim -r [-s]`); spawn the robot through Gazebo's `create` service (3 s after start, 60 s timeout for the meshes); start `ros_gz_bridge`, which handles clock, joint states, IMU, odometry, all joint command topics, and the screw and power-tool topics; start `robot_state_publisher`; and start the three nodes. |
| `build_screw_tool_plugin()` | Runs cmake/make in `plugins/screw_tool/build` if `libScrewToolSystem.so` is missing or older than `ScrewToolSystem.cc`. Returns the folder so it can go on `GZ_SIM_SYSTEM_PLUGIN_PATH`. |
| `generate_launch_description()` | Declares the arguments and sets the environment: `OPENBLAS_NUM_THREADS=1` and `OMP_NUM_THREADS=1` (single-threaded numpy, see the note under `g1_walker.py`), `GZ_SIM_RESOURCE_PATH` and `GZ_SIM_SYSTEM_PLUGIN_PATH`. Then calls `launch_setup`. |
