"""Shared run-scoped contracts across A (planning), B (vision), and D (scenarios)."""
from dataclasses import asdict, dataclass
from functools import lru_cache
import json
import math
import os

TRACKING_MARGIN = 0.25
MASK_DETECTORS = ("yolo11n-seg", "rfdetr-seg-nano")

VOXEL_ENVIRONMENT_KEY = "ANNUAL_VOXEL_MAP"
MOTION_ENVIRONMENT_KEY = "ANNUAL_MOTION_LIMITS"


@dataclass(frozen=True)
class VoxelConfig:
    resolution: float = 0.3
    collision_profile: str = "legacy"
    legacy_clearance_m: float = 0.6

    def __post_init__(self):
        if type(self.resolution) not in (int, float) or not 0.05 <= self.resolution <= 0.5:
            raise ValueError("voxel resolution must be finite and in [0.05,0.5] m")
        if self.collision_profile not in ("legacy", "x500_swept_sphere"):
            raise ValueError("Unknown collision profile")
        c = self.legacy_clearance_m
        if type(c) not in (float, int) or not 0.50 <= c <= 0.60:
            raise ValueError("Legacy horizontal clearance must be in [0.50, 0.60] m")
        object.__setattr__(self, "resolution", float(self.resolution))

    @property
    def clearance(self):
        return 0.43 if self.collision_profile == "x500_swept_sphere" else self.legacy_clearance_m


@lru_cache(maxsize=16)
def _decode_voxel(raw):
    return VoxelConfig(**json.loads(raw))


def voxel_config():
    return _decode_voxel(os.environ.get(VOXEL_ENVIRONMENT_KEY, "{}"))


def voxel_environment(config):
    return {
        VOXEL_ENVIRONMENT_KEY: json.dumps(
            asdict(VoxelConfig(**config.get("voxel_map", {}))),
            sort_keys=True,
        )
    }


@dataclass(frozen=True)
class MotionLimits:
    speed: float = 0.6
    acceleration: float = 0.8
    jerk: float = 2.0
    yaw_rate: float = 0.65

    def __post_init__(self):
        for name, value in asdict(self).items():
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError("Motion limit must be finite and positive: " + name)
            object.__setattr__(self, name, float(value))

    def accepts(self, curve, tolerance=0.001):
        measured = curve.limits()
        if not all(
            math.isfinite(measured[k]) and measured[k] <= getattr(self, k) + tolerance
            for k in ("speed", "acceleration", "jerk")
        ):
            return False
        yaw_rate = curve.yaw_rate_limit()
        return math.isfinite(yaw_rate) and yaw_rate <= self.yaw_rate + tolerance

    def to_dict(self):
        return asdict(self)


# Pinned RACER single_drone_exploration.xml / single_drone_planner.xml.
# Experimental starting point, not an aircraft capability certification.
RACER_EXAMPLE = MotionLimits(1.5, 1.0, 4.0, 120.0 * 3.1415926 / 180.0)
# User-requested doubled translation limits; keep the same yaw-rate limit.
AGGRESSIVE = MotionLimits(3.0, 2.0, 8.0, RACER_EXAMPLE.yaw_rate)


@lru_cache(maxsize=16)
def _decode_motion(raw):
    values = json.loads(raw)
    if not isinstance(values, dict):
        raise ValueError("motion_limits must be an object")
    return MotionLimits(**values)


def motion_limits():
    return _decode_motion(os.environ.get(MOTION_ENVIRONMENT_KEY, "{}"))


def motion_environment(config):
    limits = MotionLimits(**config.get("motion_limits", {}))
    return {MOTION_ENVIRONMENT_KEY: json.dumps(limits.to_dict(), sort_keys=True)}
