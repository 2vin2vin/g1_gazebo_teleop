# `scripts/`

ROS 2 nodes, helper modules and command-line tools.

[Docs index](../README.md)

| File | What it is |
|---|---|
| [`make_robot.py`](make_robot.py.md) | Builds the Gazebo robot (URDF) from Unitree's URDF |
| [`g1_walker.py`](g1_walker.py.md) | Walking policy node / stance holder; passes arm targets on to the joints |
| [`power_tool_task.py`](power_tool_task.py.md) | The power-tool task: find bolts by marker, tighten / loosen them (state machine, arm control, path planning) |
| [`g1_arm_kinematics.py`](g1_arm_kinematics.py.md) | Right-arm forward/inverse kinematics (numpy) |
| [`flange_vision.py`](flange_vision.py.md) | Finds the bolts from their ArUco markers in the D435 colour and depth images |
| [`task_cmd.py`](task_cmd.py.md) | CLI: send a command to the task |
| [`screw_controller.py`](screw_controller.py.md) | Manual drive of one flange bolt (without the robot) |
| [`screw_cmd.py`](screw_cmd.py.md) | CLI: send a command to the bolt drive |
| [`g1_hand_controller.py`](g1_hand_controller.py.md) | Open/close both hands (standalone helper) |
