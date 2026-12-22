# `worlds/`

Gazebo world files: the environment the robot works in.

[Docs index](../README.md)

| File | What it is |
|---|---|
| [`warehouse_floor.sdf`](warehouse_floor.sdf.md) | The bay, 3 tables, the bolted flange with an ArUco marker per bolt, power tool, plugin settings |
| `materials/textures/aruco_4x4_50_id0.png` … `id5.png` | The marker images (OpenCV `DICT_4X4_50`, IDs 0–5, 600 px); the world file loads them by a path relative to itself |
