# `scripts/make_robot.py`

Source: [scripts/make_robot.py](../../scripts/make_robot.py) · Folder: [scripts/](README.md) · [Docs index](../README.md)

Builds the Gazebo version of Unitree's G1 URDF in memory. The launch calls it; run `python3 make_robot.py > out.urdf`
to inspect the result.

**Constants:**
- `MOTORS`: per-joint (regex, kp, kd, torque limit), as the policy was trained.
- `FINGERS`: relaxed finger angles.
- `FOOT_BOX`: the foot contact box.
- The armature table: motor rotor inertia added to the links.
- `TOOL_URDF`, `TOOL_MOUNT_*`: settings for the old tool-on-palm option, now commented out.

| Function | What it does |
|---|---|
| `motor(name)` | Returns (kp, kd, effort) for a joint: the first match in `MOTORS`. |
| `_rot(axis, angle)` | Converts a rotation about the x, y or z axis to RPY. Used for the finger joints. |
| `build(model_name="g1")` | Loads the URDF and returns `(urdf_xml, body_joint_names)`. It:<ul><li>rewrites mesh paths to absolute `file://` paths;</li><li>keeps the finger joints movable, with damping;</li><li>replaces each foot's contact spheres with one thin box, friction 1.0;</li><li>adds rotor inertia;</li><li>sets each body joint's torque limit and damping, and adds a `JointPositionController` on `/g1/<joint>/cmd` (P gain `kp + 170`);</li><li>adds finger position controllers (P 100, D 0.5);</li><li>adds the pelvis IMU (`/g1/imu`, 200 Hz), a `JointStatePublisher` (`/g1/joint_states`) and an `OdometryPublisher` (`/g1/odom`, `/g1/tf`).</li></ul> |

> **Note:** add `<update_rate>200</update_rate>` to the `JointStatePublisher`, one line after its `topic`. Without it,
> joint states are published every 1 ms physics step (about 870 messages/s). Over CycloneDDS/UDP that overflows the
> receive buffers, the walker's commands and data get dropped, and the robot falls.
