"""Offline measurements for static guidance. No labels or navigation decisions."""
from dataclasses import dataclass
import json

import numpy as np
from scipy.ndimage import binary_dilation
from scipy.spatial import ConvexHull
from scipy.spatial.distance import pdist

from aspire_camera.point_cloud import cloud
from person_search.perception import person_depth_pixels
from person_search.surface import DEFAULT_SURFACE_CONFIG, depth_components


def envelope(points):
    if len(points) < 2:
        return None
    centered = points - points.mean(axis=0)
    axes = np.linalg.svd(centered, full_matrices=False)[2]
    length = np.ptp(centered @ axes[0])
    return _width(points), points[:, 2].min(), length


def _width(points):
    xy = points[:, :2]
    if np.linalg.matrix_rank(xy - xy[0]) == 2:
        return pdist(xy[ConvexHull(xy).vertices]).max()
    return np.linalg.norm(np.ptp(xy, axis=0))


@dataclass
class Surface:
    source: tuple
    stamp_ns: int
    published_s: float
    depth: np.ndarray
    k: np.ndarray
    transform: np.ndarray
    support: np.ndarray
    points: np.ndarray
    background_gap: float | None
    mask_pixels: int
    clipped: bool
    navigation_start_s: float | None

    def agreement(self, other):
        """Fraction of my retained samples on measured support in the other view."""
        optical = (self.points - other.transform[:3, 3]) @ other.transform[:3, :3]
        x, y, z = optical[optical[:, 2] > 0].T
        u = np.rint(x / z * other.k[0] + other.k[2]).astype(int)
        v = np.rint(y / z * other.k[4] + other.k[5]).astype(int)
        h, w = other.depth.shape
        inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        at = v[inside], u[inside]
        match = other.support[at] & (np.abs(other.depth[at] - z[inside]) <= .25)
        return np.count_nonzero(match) / len(self.points)


def connected_width(surface):
    """Offline veto measurement only. Never expand a person's retained support.

    Follow measured neighbours beyond the mask in the upper half of the
    observed heights. This can reveal a long connected rail while avoiding
    a connection through the floor at the bottom of the detection.
    """
    points = cloud(surface.depth, surface.k, surface.transform)
    z = surface.points[:, 2]
    height = points[:, :, 2]
    valid = person_depth_pixels(surface.depth) & (height >= np.median(z)) & (height <= z.max())
    labels, _ = depth_components(surface.depth, valid, DEFAULT_SURFACE_CONFIG.depth_jump_m)
    touching = np.unique(labels[valid & surface.support])
    return max(_width(points[labels == label]) for label in touching)


def measured_surface(row, published_s, rgb, geometry, supports):
    """Bind one recorded observation to its raw mask and registered depth."""
    if (row['identity_input_state'] != 'completed' or not row.get('support_pixels')
            or row['visual_state'] != 'person_candidate' or not row['has_bearing']
            or row['confidence'] < .50 or row['support_captures'] < 1):
        return None
    robot, session, kind, stamp, index = row['observation_id'].split('/')
    ns, j = int(stamp), int(index)
    reg = json.loads(str(geometry['registration_json']))
    if ((robot, session, kind) != (row['robot'], row['session'], 'rgb')
            or not (ns == round(row['capture_s'] * 1e9) == int(rgb['stamp_ns'])
                    == int(geometry['stamp_ns']) == reg['rgb_stamp_ns'] == reg['depth_stamp_ns'])
            or row['calibration_id'] != reg['calibration_id']):
        return None
    if not 0 <= j < len(supports):
        return None
    mask = rgb['masks'][j]
    depth, k, transform = (geometry[name] for name in ('depth', 'k', 'camera_to_map'))
    valid = person_depth_pixels(depth)
    support = supports[j] & valid & mask
    if support.sum() != row['support_pixels']:
        return None
    ring = binary_dilation(mask, iterations=3) & ~mask & valid
    gap = np.median(depth[ring]) - np.median(depth[support]) if ring.any() else None
    source = tuple(row[name] for name in ('robot', 'session', 'counter', 'frame',
                   'frame_version', 'map_epoch', 'clock_domain', 'calibration_id'))
    clipped = bool(mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any())
    # The navigation policy supplies the measured RGB density gate.
    start = None
    if (row.get('support_policy') == 'navigation_rgb_v1' and row['support_captures'] >= 3
            and ns - round(row['support_first_s'] * 1e9) >= 400_000_000):
        start = row['support_first_s']
    return Surface(source, ns, published_s, depth, k, transform, support,
                   cloud(depth, k, transform)[support], gap, int(mask.sum()), clipped, start)


def _pairs(current, history, first_s, now_s):
    if current.published_s > now_s or not 0 <= round(now_s * 1e9) - current.stamp_ns <= 2_000_000_000:
        return
    start = max(current.stamp_ns - 2_000_000_000, round(first_s * 1e9))
    seen = set()
    for past in history:
        if (past is not None and past.source == current.source and start <= past.stamp_ns < current.stamp_ns
                and past.published_s <= now_s and past.stamp_ns not in seen):
            seen.add(past.stamp_ns)
            yield past, min(past.agreement(current), current.agreement(past))


def compare(current, history, first_s, now_s):
    """One earlier registered capture per stamp in this RGB support window."""
    return {p.stamp_ns: score for p, score in _pairs(current, history, first_s, now_s)}


def _compact(surface):
    if (len(surface.points) < 2 or 2 * len(surface.points) <= surface.mask_pixels
            or not (surface.background_gap is not None and surface.background_gap > .25)):
        return False
    width, low, length = envelope(surface.points)
    return width <= 1.10 and low <= 1.60 and length >= .20 and connected_width(surface) <= 1.10


def supported(current, history, now_s):
    """Offline comparison for measured surfaces only. No execution permission."""
    if current is None or current.clipped or current.navigation_start_s is None:
        return False
    oldest = current.stamp_ns
    count = 0
    for past, score in _pairs(current, history, current.navigation_start_s, now_s):
        if score > .5 and _compact(past):
            oldest = min(oldest, past.stamp_ns)
            count += 1
            if count >= 2 and current.stamp_ns - oldest >= 400_000_000:
                return _compact(current)
    return False
