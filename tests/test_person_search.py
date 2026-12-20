"""Regression tests for person_search's public mainline contracts."""
from types import SimpleNamespace as S
import numpy as np
import pytest

from person_search.node import (
    claim_rgb,
    confirmation_options,
    enqueue_rgb,
    matrix,
    newest_bracketed_capture,
    rgb_pixels,
)
from person_search.perception import Candidate, cloud, person_depth_pixels, validate_transform


def test_confirmation_options_accepts_only_registry_and_decoupled():
    assert confirmation_options("", False, False) == ("registry", False, False)
    assert confirmation_options("registry", True, True) == ("registry", False, False)
    assert confirmation_options("decoupled", True, True) == ("decoupled", False, False)
    for bad in ("legacy", "strict", "hybrid", "unknown"):
        with pytest.raises(ValueError, match="Unknown confirmation_mode"):
            confirmation_options(bad, False, False)


def test_transform_and_projection_use_optical_axes_and_fail_closed():
    for bad in (np.eye(3), np.eye(4) * 2, np.full((4, 4), np.nan)):
        with pytest.raises(ValueError):
            validate_transform(bad)
    t = np.array([[0, 0, 1, 1], [-1, 0, 0, 2], [0, -1, 0, 3], [0, 0, 0, 1.0]])
    p = cloud(np.ones((3, 3)) * 4, [2, 0, 1, 0, 2, 1, 0, 0, 1], t)
    np.testing.assert_allclose(p[1, 1], [5, 2, 3])
    np.testing.assert_allclose(p[1, 2], [5, 0, 3])


def test_person_depth_range_and_candidate_dataclass():
    depth = np.array([[0.0, 0.25, 1.5, 7.9, 8.0, np.nan]])
    assert person_depth_pixels(depth).tolist() == [[False, False, True, True, False, False]]
    cand = Candidate(np.array([4.0, 0.0, 1.0]), np.ones((2, 2), bool), (0, 0, 2, 2), True, 0.9, 4.0, 0.1)
    assert cand.semantic and cand.depth_m == 4.0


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


def test_rgb_queue_counts_only_unstarted_evictions():
    node = S(queues={"rgb": {}}, rgb_receipts={}, input_queue_limit=2, rgb_ingest_dropped_total=0)
    first, second, third = object(), object(), object()
    enqueue_rgb(node, 1, first)
    claim_rgb(node, 1, first)
    enqueue_rgb(node, 2, second)
    enqueue_rgb(node, 3, third)
    assert node.rgb_ingest_dropped_total == 0
    enqueue_rgb(node, 4, object())
    assert node.rgb_ingest_dropped_total == 1
    with pytest.raises(ValueError, match="evicted"):
        claim_rgb(node, 1, first)


def test_newest_bracketed_capture_without_history_selects_latest_fresh():
    assert newest_bracketed_capture([10_000_000_000, 10_200_000_000, 12_000_000_000], None, 10_300_000_000, 0.75) == 10_200_000_000
