# `plugins/screw_tool/`

The `ScrewToolSystem` Gazebo plugin: the screw thread, the tool grasp, the tool's motor, and the socket's contact,
seating and hex-phase reporting. The socket turns the screw through physics contacts; the plugin adds no torque
between them.

[Docs index](../../README.md)

| File | What it is |
|---|---|
| [`CMakeLists.txt`](CMakeLists.txt.md) | Builds the Gazebo plugin |
| [`ScrewToolSystem.cc`](ScrewToolSystem.cc.md) | Screw thread, tool grasp, motor (torque on the chuck joint), socket contact / seating / hex phase |
