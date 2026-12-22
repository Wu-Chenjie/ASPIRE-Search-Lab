import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import numpy as np
import pytest

from person_search.rfdetr import PERSON_CONFIDENCE, RFDETRPersonDetector


@pytest.fixture
def detector(monkeypatch):
    monkeypatch.setitem(sys.modules, "rfdetr", SimpleNamespace(ClassThresholds=Mock()))
    detector = RFDETRPersonDetector.__new__(RFDETRPersonDetector)
    detector.predictor = Mock()
    detector.thresholds = object()
    return detector


def test_one_prediction_keeps_person_and_coco_instances_separate(detector):
    rgb = np.zeros((8, 12, 3), np.uint8)
    result = MagicMock()
    result.__len__.return_value = 3
    result.xyxy = [(1, 2, 6, 7), (3, 1, 5, 4), (0, 0, 2, 2)]
    result.confidence = [.81, .32, .95]
    result.data = {"class_name": ["chair", "person", "backpack"]}
    result.class_id = [62, 1, 27]
    result.mask = np.zeros((3, 8, 12), np.uint8)
    result.mask[0, 2:7, 1:6] = 1
    result.mask[1, 1:4, 3:5] = 1
    detector.predictor.predict.return_value = result

    people, environment = detector.detect_scene(rgb, environment_confidence=.7)
    thresholds = sys.modules["rfdetr"].ClassThresholds
    thresholds.assert_called_once_with({"person": PERSON_CONFIDENCE}, default=.7)
    detector.predictor.predict.assert_called_once_with(
        rgb, threshold=thresholds.return_value, include_source_image=False
    )
    person, = people
    chair, = environment
    assert (person.class_id, person.semantic_class, person.confidence) == (0, "person", .32)
    assert (chair.class_id, chair.semantic_class, chair.confidence) == (62, "chair", .81)
    assert chair.box == (1, 2, 5, 5)
    assert chair.mask.dtype == np.bool_
    np.testing.assert_array_equal(chair.mask, result.mask[0])
    np.testing.assert_array_equal(person.mask, result.mask[1])

    # A scene request must not change subsequent person-only calls.
    detected, = detector.detect(rgb)
    assert detected.semantic_class == "person"
    assert detector.predictor.predict.call_args.kwargs["threshold"] is detector.thresholds


def test_empty_scene_and_misaligned_masks(detector):
    rgb = np.zeros((8, 12, 3), np.uint8)
    detector.predictor.predict.return_value = []
    assert detector.detect_scene(rgb) == ([], [])
    assert detector.detect(rgb) == []
    result = MagicMock()
    result.__len__.return_value = 1
    result.mask = np.ones((1, 4, 6), bool)
    detector.predictor.predict.return_value = result
    with pytest.raises(ValueError, match="original RGB"):
        detector.detect_scene(rgb)
