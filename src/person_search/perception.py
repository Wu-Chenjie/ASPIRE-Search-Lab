"""RGB-D pixel, transform and capture-time helpers shared by both presence modes."""

import numpy as np
from scipy.spatial.transform import Rotation


def person_depth_pixels(depth):
    return (depth > 0.25) & (depth < 8.0)


def matrix(transform):
    t = transform.translation
    q = transform.rotation
    xyzw = np.array([q.x, q.y, q.z, q.w])
    xyz = np.array([t.x, t.y, t.z])
    if not np.isclose(np.linalg.norm(xyzw), 1, atol=1e-5) or not np.isfinite(xyz).all():
        raise ValueError("Invalid map TF")
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
    result[:3, 3] = xyz
    return result


def rgb_pixels(rgb):
    if rgb.encoding not in ("rgb8", "bgr8"):
        raise ValueError("Expected rgb8 or bgr8")
    data = bytes(rgb.data) if isinstance(rgb.data, list) else rgb.data
    pixels = np.ndarray((rgb.height, rgb.width, 3), np.uint8, data, strides=(rgb.step, 3, 1))
    if rgb.encoding == "bgr8":
        pixels = pixels[:, :, ::-1]
    return pixels.copy()


def capture_age_valid(stamp_ns, now_ns, max_age):
    return max_age <= 0 or -50_000_000 <= now_ns - stamp_ns <= max_age * 1e9


def newest_bracketed_capture(stamps, history, now_ns, max_age):
    fresh = (ns for ns in stamps if capture_age_valid(ns, now_ns, max_age))
    if history is None:
        return max(fresh, default=None)
    return next((ns for ns in sorted(fresh, reverse=True) if history.brackets(ns * 1e-9)), None)
