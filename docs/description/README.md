# `description/`

The robot description: Unitree's G1 URDF, its meshes and a standalone power-tool URDF.

[Docs index](../README.md)

| File | What it is |
|---|---|
| `g1_29dof_with_hand_rev_1_0.urdf` | Unitree's G1 URDF (29 DOF plus Dex3 hands), with two cameras added at the end of it. `make_robot.py` and `g1_arm_kinematics.py` read it. |

Cameras added to the URDF (each a link on a fixed joint, an optical frame, and a Gazebo `rgbd_camera` sensor):

| Camera | Mounted on | Image | Topics | Used by |
|---|---|---|---|---|
| D435 (`d435_link`) | `torso_link`, tilted down 0.83 rad | 640×480, 30 Hz, hfov 1.211 rad | `/d435/image`, `/d435/depth_image`, `/d435/camera_info`, `/d435/points` | LOCATE BOLTS (`flange_vision.py`) |
| Wrist camera (`wrist_cam_link`) | `right_wrist_yaw_link` at (0.01, 0, 0.04) m, i.e. right on top of the right wrist (sitting on its top face), looking along the hand, tilted 0.15 rad up | 424×240, 15 Hz, hfov 1.2 rad, depth 0.03–3 m | `/wrist_cam/image`, `/wrist_cam/depth_image`, `/wrist_cam/camera_info` | Nothing yet: for watching |

With the power tool in the hand, the wrist camera sees the tool's barrel and handle on the left, the back of the hand at the bottom, and the flange with its markers beyond. The barrel hides the socket and the bolt it is on: to see those, the camera would have to sit about 8 cm out to the side of the wrist (e.g. at (0.03, −0.08, 0.09) m, turned 0.30 rad in), clear of the barrel. On the side face of the wrist the fingers fill half the image. Its view moves with the arm, so it does not replace the D435 for finding the bolts.
| [`meshes/`](meshes/README.md) | The STL meshes it references. |
| `power_tool.urdf` | A standalone power-tool URDF (`tool_base_link`, `tool_barrel_link`, `tool_chuck_link`, `tool_tcp`). The launch doesn't use it: the power tool in the scene is the `power_tool` model in the world file. |
| `LICENSE_unitree_ros` | BSD-3 licence for the URDF and meshes. |
