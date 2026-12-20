"""Mask-boundary depth is a conservative veto, never a visibility oracle."""

import numpy as np
from scipy.ndimage import binary_dilation
from person_search.segmentation import PersonMask, localize_masks
from person_search.confirmation_quality import QUALITY_PROXY_VERSION
from person_search.presence import LocalizationConfig


def fixture():
    mask = np.zeros((240, 320), bool)
    mask[70:170, 140:180] = True
    depth = np.full(mask.shape, 5.0)
    depth[mask] = 3.0
    return mask, depth


def localize(mask, depth):
    scale = mask.shape[1] / 320
    box = (140 * scale, 70 * scale, 40 * scale, 100 * scale)
    intrinsics = [200 * scale, 0, 160 * scale, 0, 200 * scale, 120 * scale, 0, 0, 1]
    tf = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 2], [0, 0, 0, 1.0]])
    (row,) = localize_masks([PersonMask(box, 0.95, mask)], depth, intrinsics, tf)
    return row


def test_outside_box_foreground_veto_does_not_change_person_position():
    mask, depth = fixture()
    clear = localize(mask, depth)
    depth[:, :140] = 1.0
    blocked = localize(mask, depth)
    assert blocked["state"] == "localized"
    assert blocked["quality"]["foreground_occlusion_fraction"] == 0.0
    assert blocked["quality"]["boundary_near_fraction"] > 0.3
    assert blocked["visibility_state"] == "near_foreground_evidence"
    assert "boundary_near_fraction_gate" in LocalizationConfig().evaluate(blocked)[0]
    np.testing.assert_array_equal(clear["xyz"], blocked["xyz"])
    assert blocked["quality"]["quality_proxy_version"] == QUALITY_PROXY_VERSION


def test_distant_background_same_depth_neighbor_and_one_noise_pixel():
    mask, depth = fixture()
    quality = localize(mask, depth)["quality"]
    assert quality["boundary_near_fraction"] == 0.0
    assert quality["visibility_state"] == "no_near_foreground_evidence"
    depth[:, :140] = 3.0
    assert localize(mask, depth)["quality"]["boundary_near_fraction"] == 0.0
    depth[100, 139] = 1.0
    assert 0 < localize(mask, depth)["quality"]["boundary_near_fraction"] < 0.08


def test_unknown_ring_is_not_clear_and_keeps_localized_semantic_candidate():
    mask, depth = fixture()
    depth[binary_dilation(mask, iterations=2) & ~mask] = np.nan
    row = localize(mask, depth)
    assert row["semantic_state"] == "person_candidate"
    assert row["quality"]["boundary_valid_fraction"] == 0.0
    assert row["visibility_state"] == "unknown"
    assert row["quality"]["boundary_near_fraction"] is None
    reasons, _ = LocalizationConfig().evaluate(row)
    assert (
        "boundary_near_fraction_unavailable" in reasons
        and "boundary_valid_fraction_gate" in reasons
    )


def test_resolution_scaling_retains_boundary_decision():
    mask, depth = fixture()
    depth[:, :140] = 1.0
    one = localize(mask, depth)["quality"]
    two = localize(np.repeat(np.repeat(mask, 2, 0), 2, 1), np.repeat(np.repeat(depth, 2, 0), 2, 1))[
        "quality"
    ]
    assert (one["boundary_ring_radius_px"], two["boundary_ring_radius_px"]) == (2, 4)
    assert abs(one["boundary_near_fraction"] - two["boundary_near_fraction"]) < 0.01


def test_near_floor_can_conservatively_veto_even_without_body_occlusion():
    mask, depth = fixture()
    depth[170:172, :] = 2.7
    # Document the expected false-rejection mechanism rather than exempting
    # the bottom edge using an unverified standing-person assumption.
    assert localize(mask, depth)["quality"]["boundary_near_fraction"] > 0.08


def test_local_surface_reference_avoids_global_depth_slope_artifact():
    mask, _ = fixture()
    depth = np.broadcast_to(np.linspace(2.0, 4.4, 240)[:, None], mask.shape).copy()
    assert localize(mask, depth)["quality"]["boundary_near_fraction"] == 0.0


def test_occluder_beyond_ring_is_not_detected_and_no_full_visibility_is_claimed():
    mask, depth = fixture()
    depth[:, :135] = 1.0
    assert localize(mask, depth)["quality"]["boundary_near_fraction"] == 0.0
