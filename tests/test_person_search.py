"""Regression tests for person_search's public mainline contracts."""

from types import SimpleNamespace as S
import numpy as np
import pytest

from aspire_camera.point_cloud import cloud, validate_transform
from aspire_camera.poses import PoseHistory
from person_search.node import confirmation_mode
from person_search.perception import (
    capture_age_valid,
    matrix,
    newest_bracketed_capture,
    person_depth_pixels,
    rgb_pixels,
)


def test_confirmation_mode_defaults_to_registry_and_rejects_retired_modes():
    assert confirmation_mode("") == "registry"
    for mode in ("registry", "decoupled"):
        assert confirmation_mode(mode) == mode
    for bad in ("legacy", "strict", "hybrid", "unknown"):
        with pytest.raises(ValueError, match="Unknown confirmation_mode"):
            confirmation_mode(bad)


def test_transform_and_projection_use_optical_axes_and_fail_closed():
    for bad in (np.eye(3), np.eye(4) * 2, np.full((4, 4), np.nan)):
        with pytest.raises(ValueError):
            validate_transform(bad)
    t = np.array([[0, 0, 1, 1], [-1, 0, 0, 2], [0, -1, 0, 3], [0, 0, 0, 1.0]])
    p = cloud(np.ones((3, 3)) * 4, [2, 0, 1, 0, 2, 1, 0, 0, 1], t)
    np.testing.assert_allclose(p[1, 1], [5, 2, 3])
    np.testing.assert_allclose(p[1, 2], [5, 0, 3])


def test_person_depth_range_excludes_endpoints_and_invalid_pixels():
    depth = np.array([[0.0, 0.25, 1.5, 7.9, 8.0, np.nan]])
    assert person_depth_pixels(depth).tolist() == [[False, False, True, True, False, False]]


def test_map_tf_quaternion_must_be_valid():
    t = S(translation=S(x=1.0, y=2.0, z=3.0), rotation=S(x=0.0, y=0.0, z=0.0, w=1.0))
    np.testing.assert_allclose(matrix(t)[:3, 3], [1, 2, 3])
    t.rotation.w = 0.0
    with pytest.raises(ValueError, match="Invalid map TF"):
        matrix(t)


def test_rgb_pixels_converts_bgr_to_rgb_and_rejects_unknown_encoding():
    raw = np.array([[[10, 20, 30]]], dtype=np.uint8)
    rgb_msg = S(height=1, width=1, step=3, encoding="rgb8", data=raw.tobytes())
    bgr_msg = S(height=1, width=1, step=3, encoding="bgr8", data=raw.tobytes())
    assert rgb_pixels(rgb_msg)[0, 0].tolist() == [10, 20, 30]
    assert rgb_pixels(bgr_msg)[0, 0].tolist() == [30, 20, 10]
    with pytest.raises(ValueError, match="Expected rgb8 or bgr8"):
        rgb_pixels(S(height=1, width=1, step=3, encoding="mono8", data=b"\0"))


def test_newest_bracketed_capture_without_history_selects_latest_fresh():
    stamps = [10_000_000_000, 10_200_000_000, 12_000_000_000]
    assert newest_bracketed_capture(stamps, None, 10_300_000_000, 0.75) == 10_200_000_000
    assert newest_bracketed_capture(stamps, None, 11_300_000_000, 0.75) is None


def test_newest_image_waits_for_bracket_without_starving_previous_pair():
    h = PoseHistory()
    h.add(10.0, [0, 0, 1], [0, 0, 0, 1])
    h.add(10.02, [0.01, 0, 1], [0, 0, 0, 1])
    assert (
        newest_bracketed_capture([10_010_000_000, 10_050_000_000], h, 10_060_000_000, 0.75)
        == 10_010_000_000
    )
    assert newest_bracketed_capture([10_010_000_000], h, 11_000_000_000, 0.75) is None


def test_capture_age_uses_inclusive_nanosecond_boundaries():
    stamp = 1_700_000_000_000_000_000
    assert capture_age_valid(stamp, stamp + 750_000_000, 0.75)
    assert not capture_age_valid(stamp, stamp + 750_000_001, 0.75)
    assert capture_age_valid(stamp, stamp - 50_000_000, 0.75)
    assert not capture_age_valid(stamp, stamp - 50_000_001, 0.75)
