# `description/`

The robot description: Unitree's G1 URDF, its meshes and a standalone power-tool URDF.

[Docs index](../README.md)

| File | What it is |
|---|---|
| `g1_29dof_with_hand_rev_1_0.urdf` | Unitree's G1 URDF (29 DOF plus Dex3 hands), unmodified. `make_robot.py` and `g1_arm_kinematics.py` read it. |
| [`meshes/`](meshes/README.md) | The STL meshes it references. |
| `power_tool.urdf` | A standalone power-tool URDF (`tool_base_link`, `tool_barrel_link`, `tool_chuck_link`, `tool_tcp`). The launch doesn't use it: the power tool in the scene is the `power_tool` model in the world file. |
| `LICENSE_unitree_ros` | BSD-3 licence for the URDF and meshes. |
