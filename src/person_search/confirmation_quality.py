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


def is_guardrail_border_artifact(box, image_shape, valid_depth_fraction=None, edge_margin_px=4):
    """Distinguish narrow side/top guardrail artifacts from valid bottom-clipped people."""
    x, y, w, h = box
    height, width = image_shape[:2]
    if w <= 0 or h <= 0 or width <= 0 or height <= 0:
        return True
    touches_bottom = (y + h) >= (height - edge_margin_px)
    touches_side_or_top = (
        x <= edge_margin_px
        or (x + w) >= (width - edge_margin_px)
        or y <= edge_margin_px
    )
    aspect = h / max(w, 1.0)
    is_narrow_strip = aspect > 4.5 or aspect < 0.22
    if touches_bottom and not touches_side_or_top and not is_narrow_strip:
        return False
    if touches_side_or_top and is_narrow_strip:
        return True
    if valid_depth_fraction is not None and np.isfinite(valid_depth_fraction) and valid_depth_fraction < 0.25:
        return touches_side_or_top
    return False
