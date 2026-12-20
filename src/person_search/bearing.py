"""RGB-only angular evidence. No range, human truth, or movement commands."""
import math
import numpy as np
from aspire_camera.point_cloud import validate_transform


def bearing_camera(k, camera_to_map):
    k = np.asarray(k, float).reshape(3, 3)
    if not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0:
        raise ValueError("invalid_rgb_intrinsics")
    return k, validate_transform(camera_to_map)


def calibrated_bearing(box, camera, width, height):
    k, t = camera
    x, y, w, h = map(float, box)
    left, right = np.clip([x, x + w], 0, width - 1)
    top, bottom = np.clip([y, y + h], 0, height - 1)
    if right <= left or bottom <= top:
        raise ValueError("empty_visible_box")
    pixels = np.array([
        ((left + right) / 2, (top + bottom) / 2),
        (left, top),
        (left, bottom),
        (right, top),
        (right, bottom),
    ])
    rays = np.ones((5, 3))
    rays[:, :2] = (pixels - k[:2, 2]) / k.diagonal()[:2]
    rays = (rays / np.linalg.norm(rays, axis=1, keepdims=True)) @ t[:3, :3].T
    direction, corners = rays[0], rays[1:]
    half = math.acos(float(np.clip((corners @ direction).min(), -1, 1)))
    hfov = math.atan(max(k[0, 2], width - 1 - k[0, 2]) / k[0, 0])
    return dict(
        origin=t[:3, 3].tolist(),
        direction=direction.tolist(),
        corner_rays=corners.tolist(),
        half_angle_rad=max(half, 0.01),
        camera_half_fov_rad=hfov,
        position=None,
        range_m=None,
    )


def completed_observation(execution, capture_s):
    token = execution.get("token")
    proof = execution.get("observation_proof") or {}
    event = proof.get("completed_at", proof.get("time"))
    when = execution.get("time", -1e9)
    if (
        token
        and execution.get("arrived")
        and proof.get("token") == token
        and event is not None
        and event <= capture_s
        and when - 0.75 <= capture_s <= when + 0.75
    ):
        return str(token), event
    return None
