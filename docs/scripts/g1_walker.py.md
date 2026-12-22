# `scripts/g1_walker.py`

Source: [scripts/g1_walker.py](../../scripts/g1_walker.py) · Folder: [scripts/](README.md) · [Docs index](../README.md)

The walking-policy node. The policy is a 410→512→256→128→15 MLP with ELU, run in numpy. It reads the last 5 steps of
pelvis angular velocity, projected gravity, the velocity command, the joint positions and velocities, and its last
action. It outputs targets for the legs and waist; the arms are held.

- **In:** `/g1/joint_states`, `/g1/imu`, `/cmd_vel`, `/g1/odom`, `/g1/arm_targets`.
- **Out:** `/g1/<joint>/cmd` for 29 body joints, at 50 Hz.
- **Parameters:**
  - `urdf_file`: the robot file, used to respawn it.
  - `world`: the world name.
  - `fixed_base`: just hold the stance, with no policy and no fall handling.

**Constants:**
- `BODY_JOINTS`: Isaac Lab's joint order.
- `ACTION_IDS` (15 leg and waist joints) and `ARM_IDS` (14).
- `STANCE` and `DEFAULT`: the standing pose.
- `HISTORY = 5`.
- `ACTION_SCALE = 0.25`.
- `ACTION_CLIP = 5`.
- `CMD_LIMITS` and `CMD_TIMEOUT_S`.
- `STAND_S = 1.0`: how long the passive stance is held before the policy takes over.
- `FALL_TILT = 1.0` rad.
- `SPAWN_Z`.

The file sets `OPENBLAS_NUM_THREADS`, `OMP_NUM_THREADS` and `MKL_NUM_THREADS` to 1 before importing numpy. Without
that, OpenBLAS runs every small matrix product of the policy on all cores (about 17 here), which starves Gazebo.

| Function | What it does |
|---|---|
| `rotate_inverse(q, v)` | Rotates vector `v` by the inverse of quaternion `q` (x, y, z, w): gravity in the pelvis frame. |
| `G1Walker.__init__()` | Loads the policy weights and creates the 29 command publishers and the subscriptions. Initial state: holds the arms at 0 and the legs at stance. Starts the 50 Hz timer. |
| `on_joints(m)` | Stores the body joints' positions and velocities in `BODY_JOINTS` order. |
| `on_arm_targets(m)` | Stores arm joint overrides (both arms) from the task; with `fixed_base` also waist overrides (the task turns and leans the torso to look at the flange with the D435, and turns it to work on the bolts). Walking, the policy owns the waist and waist targets are ignored. An empty message hands the joints back. |
| `on_imu(m)` | Stores the orientation and gyro, but only from the current robot's IMU (`frame_id` starts with the model name). Gazebo keeps publishing a removed robot's IMU, frozen. |
| `on_odom(m)` | Stores the 2-D pose (x, y, yaw), used for respawning. |
| `model_exists(name)` | Checks `gz model --list` for the model. |
| `respawn()` | Runs in a thread. Removes the fallen robot and waits until it's gone. Then spawns a new one, standing where the old one fell and facing the same way, under a new name `g1_<n>`. |
| `on_cmd(m)` | Clamps `/cmd_vel` to the trained ranges and timestamps it. |
| `publish(targets)` | Sends the 29 joint targets. |
| `tick()` | 50 Hz loop. **Fixed base:** sends the stance plus the arm (and waist) overrides, nothing else. **Otherwise:** holds the full stance for `STAND_S`. Fall detection: tilt beyond `FALL_TILT` starts one respawn per fallen robot. When the new robot's IMU appears, the policy starts afresh immediately. Then it builds the observation history, runs the MLP, and sends targets: legs and waist from the action, arms held or overridden. A debug print runs once per second. |
| `main()` | Spins the node. |
