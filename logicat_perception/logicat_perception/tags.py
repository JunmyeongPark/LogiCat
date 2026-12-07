"""AprilTag 36h11 on the recycle bins (ids 30/31/32), with OpenCV's aruco module (works with 4.6 and >= 4.7 APIs).

Position: depth at the tag centre (median of a small patch) when valid, otherwise solvePnP with the tag size.
Normal: tag z axis from solvePnP (points out of the tag face, toward the camera).
"""
import cv2
import numpy as np


def make_detector():
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, "ArucoDetector"):
        det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        return det.detectMarkers
    params = cv2.aruco.DetectorParameters_create()
    return lambda gray: cv2.aruco.detectMarkers(gray, d, parameters=params)


def depth_at(depth_mm, K, u, v, win=7):
    h, w = depth_mm.shape
    r = win // 2
    u, v = int(round(u)), int(round(v))
    patch = depth_mm[max(0, v - r):min(h, v + r + 1), max(0, u - r):min(w, u + r + 1)].astype(np.float32)
    patch = patch[patch > 0]
    if patch.size < 3:
        return None
    z = float(np.median(patch)) / 1000.0
    return np.array([(u - K[2]) * z / K[0], (v - K[5]) * z / K[4], z])


def find_tags(color, depth_mm, K, size, allowed_ids, detect, border_px=3):
    """Returns [dict(tag_id, xyz, normal_cam, partial)] in the camera optical frame."""
    gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY) if color.ndim == 3 else color
    corners, ids, _ = detect(gray)
    if ids is None:
        return []
    Km = np.array(K, float).reshape(3, 3)
    s = size / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
    h, w = gray.shape[:2]
    out = []
    for c, i in zip(corners, ids.ravel()):
        i = int(i)
        if allowed_ids and i not in allowed_ids:
            continue
        c = c.reshape(4, 2).astype(np.float32)
        ok, rvec, tvec = cv2.solvePnP(obj, c, Km, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        R, _ = cv2.Rodrigues(rvec)
        u, v = c.mean(0)
        xyz = depth_at(depth_mm, K, u, v) if depth_mm is not None else None
        if xyz is None:
            xyz = tvec.ravel()
        partial = bool((c[:, 0] < border_px).any() or (c[:, 1] < border_px).any()
                       or (c[:, 0] > w - 1 - border_px).any() or (c[:, 1] > h - 1 - border_px).any())
        out.append(dict(tag_id=i, xyz=np.asarray(xyz, float), normal_cam=R[:, 2], partial=partial))
    return out
