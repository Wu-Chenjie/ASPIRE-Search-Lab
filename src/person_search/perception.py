"""Shared candidate record and RGB-D helpers. Geometry alone never confirms a person."""
from dataclasses import dataclass, field
import numpy as np
from aspire_camera.point_cloud import cloud, validate_transform

__all__ = ["Candidate", "person_depth_pixels", "cloud", "validate_transform"]


@dataclass
class Candidate:
    xyz: np.ndarray
    pixels: np.ndarray
    box: tuple
    semantic: bool
    confidence: float
    depth_m: float
    spread_m: float
    quality: dict = field(default_factory=dict)


def person_depth_pixels(depth):
    return (depth > .25) & (depth < 8.)
