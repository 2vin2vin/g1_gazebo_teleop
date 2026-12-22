# `plugins/`

Gazebo plugins built from source by the launch file.

[Docs index](../README.md)

| Folder | What it is |
|---|---|
| [`screw_tool/`](screw_tool/README.md) | `ScrewToolSystem`: the flange bolts' threads, the tool grasp, the tool's motor, and the socket contact, seating and hex-phase checks |

Each plugin folder is a small CMake project. `g1_gazebo.launch.py` builds it into `<plugin>/build/` the first time
(and again whenever the source is newer than the library), then adds that folder to `GZ_SIM_SYSTEM_PLUGIN_PATH` so
the world file can load it. The `build/` folder is generated and does not need to be kept.
