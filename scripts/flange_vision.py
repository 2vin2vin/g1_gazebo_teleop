#!/usr/bin/env python3
"""Find the flange's bolts from their ArUco markers in the G1's D435 images (used by power_tool_task.py).

Every bolt of the flange (worlds/warehouse_floor.sdf, model bolted_flange) has an ArUco marker beside it,
DICT_4X4_50, 30 mm square, its id = the bolt's number. Each marker sits a fixed MARKER_TO_BOLT = 45 mm radially out
from its bolt, turned so that its top edge points away from the bolt: in the marker's own frame (ArUco convention:
x right, y up = the top edge's side, z out of the marker towards the viewer) the bolt's axis passes through

    bolt point = marker centre - MARKER_TO_BOLT * y,   bolt axis (into the flange) = -z

for every marker alike, wherever it is on the flange.

How a marker is measured (one colour + depth frame of the RGB-D camera, which share one optical frame):
  1. ArUco finds the four corners in the colour image (sub-pixel).
  2. The flange plane comes from the depth image: the 3D points of every detected marker's pixels, a least-squares
     plane with outliers (a bolt head in front of a marker) dropped. Ray-plane intersection is accurate to a
     fraction of a millimetre here, where a single 30 mm marker's own PnP pose is off by millimetres in depth.
  3. The corners' viewing rays meet that plane: the marker's 3D corners, so its centre and its x / y axes.
     (No usable depth: OpenCV's solvePnP on the marker alone, less accurate.)
  4. The bolt point and axis by the rule above (within ~2 mm: the corners of a 20 px marker are not better than
     that); the head's face is where the depth image, on that axis, says the surface is: how far the head stands out
     of the flange (loose) or sits on it (tight).
  5. Refined on the head itself: the depth points near the predicted axis at the face's height are the hexagonal
     face; their centroid is on the bolt's axis (0.2 - 0.6 mm in the simulation, against 1 - 2 mm from the marker
     alone). The marker still decides which bolt it is and where to look; without a clear face the marker's
     estimate stands.
All of it in the camera's optical frame first, then in the world with the camera pose from the robot's kinematics
(pelvis odometry, measured waist joints, URDF): CameraChain.
"""
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from g1_arm_kinematics import URDF, axis_angle, pose_matrix, rpy_matrix

MARKER_SIZE = 0.030      # m, black border included
MARKER_TO_BOLT = 0.045   # m, marker centre to bolt axis, along the marker's -y
HEAD_HEIGHT = 0.012      # m, bolt head thickness: a tight bolt's face stands this far out of the flange face
MARKER_LIFT = 0.003      # m, the marker's surface in front of the flange face (backing plate + marker)
DICT = cv2.aruco.DICT_4X4_50
# Gazebo's camera_info puts the principal point at (width / 2, height / 2), the image centre in coordinates where a
# pixel spans [i, i + 1); OpenCV's pixel coordinates are pixel centres, so the same point is half a pixel less.
# Uncorrected, every ray is off by half a pixel (~0.7 mm at 0.7 m). A real camera's calibration needs no correction.
GAZEBO_PIXEL_SHIFT = 0.5


def corrected_k(K, shift=GAZEBO_PIXEL_SHIFT):
    K = np.array(K, float).reshape(3, 3).copy()
    K[0, 2] -= shift
    K[1, 2] -= shift
    return K
OPTICAL_FRAME = "d435_color_optical_frame"


class CameraChain:
    """pelvis -> D435 colour optical frame from the URDF (waist joints only move it)"""

    def __init__(self, urdf=URDF, frame=OPTICAL_FRAME):
        root = ET.parse(urdf).getroot()
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        chain, link = [], frame
        while link != "pelvis":
            j = by_child[link]
            chain.append(j)
            link = j.find("parent").get("link")
        self.joints = []
        for j in reversed(chain):
            o = j.find("origin")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
            axis = (np.array([float(v) for v in j.find("axis").get("xyz").split()])
                    if j.get("type") == "revolute" else None)
            self.joints.append((j.get("name"), pose_matrix(xyz, rpy_matrix(*rpy)), axis))

    def pelvis_to_camera(self, q):
        """4x4 pose of the optical frame in the pelvis frame; q: joint name -> position (waist joints)"""
        T = np.eye(4)
        for name, origin, axis in self.joints:
            T = T @ origin
            if axis is not None:
                T = T @ pose_matrix(np.zeros(3), axis_angle(axis, q.get(name, 0.0)))
        return T


def image_to_bgr(msg):
    """sensor_msgs/Image (rgb8 / bgr8 / mono8) -> BGR uint8 array"""
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    if msg.encoding in ("rgb8", "bgr8"):
        a = a[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else a.copy()
    if msg.encoding == "mono8":
        return cv2.cvtColor(a[:, :msg.width], cv2.COLOR_GRAY2BGR)
    raise ValueError(f"unsupported image encoding {msg.encoding}")


def depth_to_m(msg):
    """sensor_msgs/Image 32FC1 (m) or 16UC1 (mm) -> float32 metres, NaN where unknown"""
    if msg.encoding == "32FC1":
        d = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width].astype(np.float32)
    elif msg.encoding == "16UC1":
        d = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width] * 0.001
        d = d.astype(np.float32)
        d[d == 0] = np.nan
    else:
        raise ValueError(f"unsupported depth encoding {msg.encoding}")
    d[~np.isfinite(d)] = np.nan
    return d


class MarkerDetector:
    def __init__(self):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 3
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICT), params)

    def detect(self, bgr):
        """{id: 4x2 corners (top-left, top-right, bottom-right, bottom-left of the marker itself)}"""
        corners, ids, _ = self.detector.detectMarkers(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        if ids is not None:
            # Draw detected markers and their IDs
            output = cv2.aruco.drawDetectedMarkers(bgr.copy(), corners, ids)
        else:
            output = bgr.copy()

        cv2.imshow("ArUco Markers", output)
        cv2.waitKey(1)
        if ids is None:
            return {}
        return {int(i): c.reshape(4, 2).astype(np.float64) for i, c in zip(ids.ravel(), corners)}


def _rays(K, px):
    """unit-depth viewing rays (z = 1) of pixels, optical frame"""
    px = np.atleast_2d(px)
    return np.column_stack([(px[:, 0] - K[0, 2]) / K[0, 0], (px[:, 1] - K[1, 2]) / K[1, 1], np.ones(len(px))])


def _plane_from_depth(K, depth, markers):
    """least-squares plane (n, d: n.p = d, n towards the camera) through the depth points of the markers' pixels"""
    mask = np.zeros(depth.shape, np.uint8)
    for c in markers.values():
        centre = c.mean(axis=0)
        shrunk = centre + 0.8 * (c - centre)  # stay off the marker edges (mixed depth there)
        cv2.fillConvexPoly(mask, np.round(shrunk).astype(np.int32), 1)
    v, u = np.nonzero(mask)
    z = depth[v, u]
    ok = np.isfinite(z) & (z > 0.05)
    if ok.sum() < 30:
        return None
    P = _rays(K, np.column_stack([u[ok], v[ok]])) * z[ok, None]
    for _ in range(3):  # fit, drop what is not on the plane (a bolt head in front of a marker), fit again
        c = P.mean(axis=0)
        n = np.linalg.svd(P - c)[2][2]
        r = (P - c) @ n
        keep = np.abs(r) < max(0.002, 3 * np.median(np.abs(r)))
        if keep.all() or keep.sum() < 30:
            break
        P = P[keep]
    if n @ c > 0:
        n = -n  # facing the camera (the camera is at the origin)
    return n, float(n @ c), float(np.sqrt(np.mean(r ** 2)))


def _on_plane(K, px, n, d):
    rays = _rays(K, px)
    return rays * (d / (rays @ n))[:, None]


def _depth_at(K, depth, p_cam, radius=3):
    """3D point (optical frame) of the surface seen at the pixel of p_cam: median depth in a small window"""
    if p_cam[2] <= 0:
        return None
    u = K[0, 0] * p_cam[0] / p_cam[2] + K[0, 2]
    v = K[1, 1] * p_cam[1] / p_cam[2] + K[1, 2]
    iu, iv = int(round(u)), int(round(v))
    h, w = depth.shape
    if not (radius <= iu < w - radius and radius <= iv < h - radius):
        return None
    win = depth[iv - radius:iv + radius + 1, iu - radius:iu + radius + 1]
    z = win[np.isfinite(win)]
    if z.size < 5:
        return None
    return _rays(K, [[u, v]])[0] * float(np.median(z))


def _refine_on_head(K, depth, bolt, axis, face, radius=0.025):
    """the bolt's axis through the centroid of its hexagonal face (depth points near the axis at the face's height);
    returns (bolt point on the marker plane, face point) or None"""
    n = -axis  # towards the camera
    c = bolt + n * 0.015
    u0, v0 = K[0, 0] * c[0] / c[2] + K[0, 2], K[1, 1] * c[1] / c[2] + K[1, 2]
    r = int(np.ceil(K[0, 0] * (radius + 0.01) / c[2]))
    h, w = depth.shape
    v_lo, v_hi, u_lo, u_hi = max(0, int(v0) - r), min(h, int(v0) + r + 1), max(0, int(u0) - r), min(w, int(u0) + r + 1)
    if v_lo >= v_hi or u_lo >= u_hi:
        return None
    vv, uu = np.mgrid[v_lo:v_hi, u_lo:u_hi]
    z = depth[v_lo:v_hi, u_lo:u_hi]
    ok = np.isfinite(z)
    P = _rays(K, np.column_stack([uu[ok], vv[ok]])) * z[ok, None]
    ht = (P - bolt) @ n
    rel = P - bolt
    near = (np.abs(ht - float((face - bolt) @ n)) < 0.004) & \
        (np.linalg.norm(rel - np.outer(rel @ n, n), axis=1) < radius)
    if near.sum() < 20:
        return None
    # the face's height: the most common height near the first guess (that guess may have hit the mark on the
    # head, 1.5 mm proud of the face; the face has far more points)
    hist, edges = np.histogram(ht[near], bins=np.arange(ht[near].min(), ht[near].max() + 0.0005, 0.0005))
    h_face = float(edges[np.argmax(hist)] + 0.00025)
    centre = bolt
    for rad in (radius, 0.8 * radius):  # twice: the second time around the first centroid
        rel = P - centre
        lat = np.linalg.norm(rel - np.outer(rel @ n, n), axis=1)
        sel = (np.abs((P - bolt) @ n - h_face) < 0.0012) & (lat < rad)
        if sel.sum() < 20:
            return None
        m = P[sel].mean(axis=0)
        centre = m - n * float((m - bolt) @ n)
        h_face = float(np.median((P[sel] - bolt) @ n))
    return centre, centre + n * h_face


def measure(K, bgr, depth, detector):
    """one frame -> {id: dict(centre, x, y, z, bolt_marker, bolt, axis, face, size, method)}, all in the optical
    frame. bolt_marker: the bolt point by the marker rule alone; bolt: refined on the head when it could be.
    K: the camera matrix to use (corrected_k(camera_info K) in Gazebo)"""
    markers = detector.detect(bgr)
    if not markers:
        return {}
    plane = _plane_from_depth(K, depth, markers) if depth is not None else None
    out = {}
    for mid, c in markers.items():
        if plane is not None:
            n, d, _ = plane
            P = _on_plane(K, c, n, d)
            centre = P.mean(axis=0)
            x = (P[1] + P[2] - P[0] - P[3]) / 2
            z = n
            method = "depth plane"
        else:
            obj = MARKER_SIZE / 2 * np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]], np.float64)
            ok, rvec, tvec = cv2.solvePnP(obj, c, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            R = cv2.Rodrigues(rvec)[0]
            centre, x, z = tvec.ravel(), R[:, 0], R[:, 2]
            P = (R @ obj.T).T + centre
            method = "PnP"
        x = x - z * (x @ z)
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        size = float(np.mean([np.linalg.norm(P[i] - P[(i + 1) % 4]) for i in range(4)]))
        if abs(size - MARKER_SIZE) > 0.2 * MARKER_SIZE:
            continue  # not a sensible measurement (glancing view, partly hidden)
        bolt_marker = bolt = centre - MARKER_TO_BOLT * y
        axis = -z
        # the head face on the bolt's axis, from depth (it stands out of the marker plane towards the camera)
        face = None
        if depth is not None:
            s = _depth_at(K, depth, bolt + z * (HEAD_HEIGHT + 0.004))
            if s is not None:
                t = float((s - bolt) @ axis)  # < 0: in front of the marker plane
                if -0.06 < t < 0.002:
                    face = bolt + axis * t
        if face is not None:
            r = _refine_on_head(K, depth, bolt, axis, face)
            if r is not None:
                bolt, face = r
                method += " + head"
        out[mid] = dict(centre=centre, x=x, y=y, z=z, bolt_marker=bolt_marker, bolt=bolt, axis=axis, face=face,
                        size=size, method=method)
    return out


def to_world(T_world_cam, m):
    """a measure() entry, optical frame -> world"""
    R, t = T_world_cam[:3, :3], T_world_cam[:3, 3]
    w = {}
    for k, v in m.items():
        if v is None or isinstance(v, (str, float)):
            w[k] = v
        elif k in ("x", "y", "z", "axis"):
            w[k] = R @ v
        else:
            w[k] = R @ v + t
    return w


def fuse(samples):
    """several world measurements of one marker -> one (median of positions, mean of directions)"""
    out = {}
    for k in ("centre", "bolt_marker", "bolt", "face"):
        vals = [s[k] for s in samples if s[k] is not None]
        out[k] = np.median(np.array(vals), axis=0) if vals else None
    for k in ("x", "y", "z", "axis"):
        v = np.mean([s[k] for s in samples], axis=0)
        out[k] = v / np.linalg.norm(v)
    out["size"] = float(np.median([s["size"] for s in samples]))
    out["method"] = samples[0]["method"]
    out["frames"] = len(samples)
    # how far the head stands out of the flange face (0 = seated = tight)
    if out["face"] is not None:
        out["protrusion"] = float((out["bolt"] - out["face"]) @ out["axis"]) + MARKER_LIFT - HEAD_HEIGHT
    else:
        out["protrusion"] = None
    return out
