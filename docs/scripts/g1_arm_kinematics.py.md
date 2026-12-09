# `scripts/g1_arm_kinematics.py`

Source: [scripts/g1_arm_kinematics.py](../../scripts/g1_arm_kinematics.py) · Folder: [scripts/](README.md) · [Docs index](../README.md)

Right-arm kinematics, read from Unitree's URDF and using only numpy. The chain is pelvis → waist (3) → right arm
(7) → `right_hand_palm_link`.

| Function / class | What it does |
|---|---|
| `rpy_matrix(r, p, y)` | Roll/pitch/yaw angles → rotation matrix. |
| `axis_angle(axis, a)` | Rotation matrix about a unit axis. |
| `quat_to_matrix(w, x, y, z)` | Quaternion → rotation matrix. |
| `pose_matrix(p, R)` | Position and rotation → 4×4 pose. |
| `rot_error(R_cur, R_des)` | Rotation vector that takes `R_cur` to `R_des`. |
| `RightArm.__init__(urdf)` | Parses the joint chain (origins and axes) and the arm's joint limits from the URDF. |
| `RightArm.fk(q_waist, q_arm)` | Palm pose in the pelvis frame. |
| `RightArm.jacobian(q_waist, q_arm)` | 6×7 Jacobian by finite differences, plus the current pose. |
| `RightArm.ik(T, q_waist, q_seed, ...)` | Damped least-squares IK for position and weighted orientation, within joint limits, with an optional null-space pull toward a rest posture. Returns `(q, pos_err, rot_err)`. |
| `__main__` | Self-check: IK reproduces 20 random FK poses. |
