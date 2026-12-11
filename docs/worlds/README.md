# `worlds/`

Gazebo world files: the environment the robot works in.

[Docs index](../README.md)

| File | What it is |
|---|---|
| [`warehouse_floor.sdf`](warehouse_floor.sdf.md) | The bay, 3 tables, screw-and-nut mechanism with its ArUco marker, power tool, plugin settings |
| `materials/textures/aruco_4x4_50_id0.png` | The marker image (OpenCV `DICT_4X4_50`, ID 0, 600 px); the world file loads it by a path relative to itself |
