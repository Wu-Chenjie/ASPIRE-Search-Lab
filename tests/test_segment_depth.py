import numpy as np
from person_search.segmentation import PersonMask, localize_masks

K = [80, 0, 50, 0, 80, 50, 0, 0, 1]
T = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 2], [0, 0, 0, 1.0]])


def person_mask():
    mask = np.zeros((100, 100), bool)
    mask[25:70, 35:65] = True
    return PersonMask((35, 25, 30, 45), 0.9, mask)


def test_invalid_depth_keeps_semantics_without_a_map_position():
    d = person_mask()
    for depth in [
        None,
        np.full((100, 100), np.nan),
        np.full((100, 100), np.inf),
        np.zeros((100, 100)),
    ]:
        semantic = localize_masks([d], depth, K, T)
        assert len(semantic) == 1 and semantic[0]["state"] == "unlocalized"
        assert semantic[0]["xyz"] is None


def test_partial_mask_excludes_occluder_at_box_center():
    d = person_mask()
    d.mask[40:58, 42:59] = False
    depth = np.full((100, 100), 4.0)
    depth[40:58, 42:59] = 2.0
    semantic = localize_masks([d], depth, K, T)
    (row,) = semantic
    assert row["state"] == "localized" and row["xyz"][0] == 4.0
    assert row["quality"]["median_depth_m"] == 4.0
    assert row["quality"]["depth_span_m"] == 0.0


def test_seven_metre_merged_surface_does_not_remove_2d_candidate():
    d = person_mask()
    depth = np.broadcast_to(np.linspace(0.3, 7.9, 100)[:, None], (100, 100)).copy()
    semantic = localize_masks([d], depth, K, T)
    assert len(semantic) == 1 and semantic[0]["depth_reason"] == "ambiguous_depth_span"
    assert semantic[0]["xyz"] is None


def test_background_component_cannot_supply_mask_depth():
    d = person_mask()
    depth = np.full((100, 100), 4.0)
    depth[d.mask] = np.nan
    semantic = localize_masks([d], depth, K, T)
    assert semantic[0]["xyz"] is None


def test_no_detections_produces_no_person_from_geometry():
    assert localize_masks([], np.full((100, 100), 4.0), K, T) == []
