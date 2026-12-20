"""RGB association and visible-surface localization thresholds."""

from dataclasses import asdict
import numpy as np

QUALITY_PROXY_VERSION = "rgbd_mask_boundary_v1"


SURFACE_CHECKS = (
    ("depth_pixels", True),
    ("valid_depth_fraction", True),
    ("depth_span_m", False),
    ("boundary_valid_fraction", True),
    ("boundary_near_fraction", False),
    ("foreground_occlusion_fraction", False),
)
SURFACE_FRACTIONS = tuple(
    ("min_" if minimum else "max_") + name
    for name, minimum in SURFACE_CHECKS
    if name.endswith("_fraction")
)


def validate_thresholds(config, *, counts, fractions):
    values = asdict(config)
    if any(not np.isfinite(value) or value <= 0 for value in values.values()):
        raise ValueError("Thresholds must be finite and positive")
    if any(
        values[name] < minimum or int(values[name]) != values[name]
        for name, minimum in counts.items()
    ):
        raise ValueError("Invalid count threshold")
    if any(values[name] > 1 for name in fractions):
        raise ValueError("Ratios and probabilities must be at most 1")


def surface_rejections(config, evidence, row):
    reasons = []
    for name, minimum in SURFACE_CHECKS:
        value = evidence.get(name, row.get(name))
        if value is None or not np.isfinite(value):
            reasons.append(name + "_unavailable")
            continue
        limit = getattr(config, ("min_" if minimum else "max_") + name)
        if value < limit if minimum else value > limit:
            reasons.append(name + "_gate")
    return reasons


def mask_iou(a, b):
    a, b = np.asarray(a, bool), np.asarray(b, bool)
    if a.ndim != 2 or a.shape != b.shape:
        return None
    intersection = np.count_nonzero(a & b)
    return intersection / np.count_nonzero(a | b) if intersection else 0.0


def box_iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    area = max(0, min(ax + aw, bx + bw) - max(ax, bx)) * max(0, min(ay + ah, by + bh) - max(ay, by))
    return area / max(aw * ah + bw * bh - area, 1.0)
