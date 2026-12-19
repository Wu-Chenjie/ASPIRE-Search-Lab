"""Capacity pressure must not promote or rebind a visual source."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from person_search.presence import PresenceConfig, PresenceTracker, NavigationConfig
from person_search.registry_evidence import RegistryEvidence
from person_search.segmentation import PersonMask


def frame(t, ns, *xs):
    detections = []
    for x in xs:
        mask = np.zeros((60, 160), bool)
        mask[10:40, x:x+20] = True
        detections.append(PersonMask((x, 10, 20, 30), .9, mask))
    rows = t.observe_rgb(detections, ns, 160, 60, ns * 1e-9)
    return [row['id'] for row in rows]


def test_pressure_only_recycles_oldest_expired_lost_then_lowest_id():
    t = PresenceTracker(PresenceConfig(max_tracks=3))
    assert frame(t, 1_000_000_000, 10, 40, 70) == [1, 2, 3]
    frame(t, 1_200_000_000, 10)
    frame(t, 1_300_000_000)
    assert frame(t, 3_000_000_000, 120, 90) == []
    assert t.last_slots['eligible'] == 0
    assert t.last_slots['dropped'] == [1, 0]
    assert [e['raw_index'] for e in t.events if e['event']=='visual_memory_full'] == [1, 0]
    frame(t, 3_000_000_001)
    assert t.last_slots['eligible'] == 2 and t.last_slots['reclaimed'] == []
    assert frame(t, 3_000_000_002, 120) == [4]
    assert t.last_slots['reclaimed'] == [2]
    assert [a['track_id'] for a in t.frames[1_000_000_000]] == [1, 3]
    assert set(t._by_id) == {1, 3, 4}
    assert frame(t, 3_300_000_000, 90, 120) == [5, 4]
    assert t.last_slots['reclaimed'] == [3]
    assert t.at(4).captures == 2 and len(t.at(5).rgb_hits) == 1
    t.reject_localization(1_000_000_000, 3.4, 'late')
    assert t.at(4).last_localization_ns == t.at(5).last_localization_ns == -1


@pytest.mark.parametrize('guard', ['active', 'within_window', 'pending_geometry', 'possible_review'])
def test_no_eligible_slot_keeps_rejection(guard):
    t = PresenceTracker(PresenceConfig(max_tracks=1),
                        navigation=NavigationConfig(max_gap_s=3. if guard=='within_window' else 2.))
    ns = 1_000_000_000
    frame(t, ns, 10)
    if guard == 'pending_geometry':
        t.pending_localization(ns, 1.01)
    if guard == 'possible_review':
        t.update_bearing([], [100.,0,80.,0,100.,30.,0,0,1.], np.eye(4), 160,60,ns,1.01,{})
    if guard != 'active':
        frame(t, ns+1)
    assert frame(t, 3_100_000_000, 80) == []
    assert t.last_slots['slots'][0][-1] == guard
    assert t.next_id == 2


def test_registry_pending_blocks_reuse_until_resolved_and_late_revision_is_ignored():
    t = PresenceTracker(PresenceConfig(max_tracks=1))
    r = RegistryEvidence(session='slots')
    ns = 1_000_000_000
    frame(t, ns, 10)
    r.capture(t, ns, None, 1.01)
    frame(t, ns+1)
    assert frame(t, 3_100_000_000, 80) == []
    r.reject(t, ns, 3.11, 'stale_after_inference')
    assert frame(t, 3_200_000_000, 80) == [2]
    r.capture(t, ns, None, 3.21)
    assert not t.frames[ns] and t.at(2).pending_geometry_ns == -1
    r.batch(t, 3_200_000_000, 3.22)
    assert set(r.sources) == {2}


def test_pressure_preserves_confirmed_fact_until_normal_retirement():
    t = PresenceTracker(PresenceConfig(max_tracks=1, min_frames=5, min_span_s=.8))
    for i in range(5):
        frame(t, 1_000_000_000+i*200_000_000, 10)
    frame(t, 2_000_000_000)
    assert frame(t, 4_000_000_000, 80) == []
    assert t.last_slots['slots'][0][-1] == 'confirmed'
    assert frame(t, 5_900_000_000, 80) == [2]
    assert t.confirmed_history[1]['visual_state'] == 'visually_confirmed'
    assert t.at(2).visual_state == 'person_candidate'
