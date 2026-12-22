# `scripts/flange_vision.py`

Source: [scripts/flange_vision.py](../../scripts/flange_vision.py) · Folder: [scripts/](README.md) · [Docs index](../README.md)

Finds the flange's bolts from their ArUco markers in the D435's colour and depth images. Used by
`power_tool_task.py`; needs only numpy and OpenCV (`cv2.aruco`).

**The rule that links a marker to its bolt.** Every bolt has its own marker (`DICT_4X4_50`, 30 mm, id = the bolt's
number), 45 mm radially out from the bolt's centre, turned so its top edge points away from the flange centre. In
the marker's own frame (ArUco convention: x right, y up, z out of the marker) that gives the same rule for every
marker:

- bolt point = marker centre − 0.045 m · y
- bolt axis (into the flange) = −z

**How one frame is measured:**
1. ArUco finds the four corners of each marker in the colour image (sub-pixel).
2. The flange plane comes from the depth image: a least-squares plane through the depth points of all the markers'
   pixels, dropping outliers (a bolt head in front of a marker). The colour and depth images share one optical
   frame (Gazebo's `rgbd_camera`).
3. Each corner's viewing ray meets that plane, which gives the marker's 3D corners, centre and x/y axes. Without
   usable depth it falls back to `cv2.solvePnP` on the marker alone (less accurate in depth).
4. The bolt point and axis follow from the rule above. This is accurate to about 1–2 mm: the corners of a 20 px
   marker are not better than that.
5. Refined on the head: the depth points near the predicted axis at the head face's height are the hexagonal face.
   Their centroid lies on the bolt's axis. The marker still decides which bolt it is and where to look.
6. The head face's position along the axis gives how far the head stands out of the flange: 0 = seated (tight),
   8 mm = loose by 8 mm.

Measured in the simulation, flange facing the robot, leaned back: all six markers in every frame; bolt centres
within 0.25–0.6 mm of the truth (1–2.3 mm by the marker rule alone); axis direction within 0.01°; head protrusion
exact to 0.1 mm. Flange turned sideways (the current world), the torso turned and leaned (`look_yaw/roll/pitch`):
all six found, bolt centres within ~1 mm. The module itself does not depend on how the flange is turned.

**Constants:** `MARKER_SIZE` (0.030), `MARKER_TO_BOLT` (0.045), `HEAD_HEIGHT` (0.012), `MARKER_LIFT` (0.003, the
marker surface in front of the flange face), `DICT`, `OPTICAL_FRAME` (`d435_color_optical_frame`) and
`GAZEBO_PIXEL_SHIFT` (0.5: Gazebo's `camera_info` puts the principal point at width/2, height/2, which in OpenCV's
pixel-centre coordinates is half a pixel less; uncorrected, every ray is off by about 0.7 mm at 0.7 m).

| Function / class | What it does |
|---|---|
| `corrected_k(K, shift)` | The camera matrix with the principal point moved by `shift` pixels (Gazebo's half pixel). |
| `CameraChain` | Reads the URDF chain pelvis → `d435_color_optical_frame`. `pelvis_to_camera(q)` gives the optical frame's pose in the pelvis frame for the measured waist joints. |
| `image_to_bgr(msg)` | `sensor_msgs/Image` (rgb8, bgr8, mono8) → BGR array. |
| `depth_to_m(msg)` | `sensor_msgs/Image` 32FC1 (m) or 16UC1 (mm) → metres, NaN where unknown. |
| `MarkerDetector` | ArUco detector for `DICT_4X4_50` with sub-pixel corner refinement. `detect(bgr)` → `{id: 4×2 corners}`. |
| `_plane_from_depth(K, depth, markers)` | The flange plane through the markers' depth points (robust least squares). |
| `_on_plane(K, px, n, d)`, `_rays(K, px)` | Pixel rays and their intersection with the plane. |
| `_depth_at(K, depth, p)` | The surface point seen at a 3D point's pixel (median of a small window). |
| `_refine_on_head(K, depth, bolt, axis, face)` | The bolt's axis through the centroid of its hexagonal face: the face height is the most common height near the first guess (which may hit the 1.5 mm proud mark on the head), then the points at that height within 25 mm of the axis, twice. |
| `measure(K, bgr, depth, detector)` | One frame → per marker id: `centre`, axes `x y z`, `bolt_marker` (the marker rule alone), `bolt` (refined), `axis`, `face`, `size`, `method`. All in the optical frame. A marker whose measured size is more than 20 % off is dropped. |
| `to_world(T, m)` | A `measure()` entry into the world frame. |
| `fuse(samples)` | Several frames of one marker → one: median positions, mean directions, plus `protrusion` (how far the head stands out of the flange face) and `frames`. |
