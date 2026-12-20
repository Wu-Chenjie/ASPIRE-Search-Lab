"""Multi-match regressions, using only masks, measured depth and estimated poses."""
from test_presence_motion import view
import numpy as np
import pytest

from person_search.presence import PresenceTracker, rotation_projection, projected_mask, rotated_box
from person_search.segmentation import PersonMask


def person(x, confidence=.8, *, trim=0):
    mask = np.zeros((240, 320), bool)
    mask[80:160, x+trim:x+40] = True
    return PersonMask((x, 80, 40, 80), confidence, mask)


def put(t, ms, ds, pose, depth=None):
    t.observe_rgb(ds, ms*1_000_000, 320, 240, ms*.001+.01, view=pose, registered_depth=depth)
    return {r['raw_index']:r['track_id'] for r in t.frames[ms*1_000_000]}


def test_rotation_resolves_lost_competitors_only_since_previous_hit():
    for delta, expected in [(100, 3), (101, 4)]:
        t = PresenceTracker()
        a, b = view(), view(.055)
        put(t, 1000, [person(60), person(88)], a)
        main = person(74)
        assert put(t, 1040, [main], a) == {0:3}
        mask = projected_mask(main.mask, rotation_projection(a,b))
        new = PersonMask(rotated_box(main.box,a,b), .8, mask)
        assert np.count_nonzero(mask & main.mask)/np.count_nonzero(mask | main.mask) < .7
        assert put(t, 1040+delta, [new], b) == {0:expected}
        assert t.at(3).captures == (2 if delta==100 else 1)


@pytest.mark.parametrize('reverse', [False, True])
def test_lower_confidence_primary_locks_before_side_residual(reverse):
    t = PresenceTracker()
    put(t, 1000, [person(40), person(80)], view())
    main, side = person(40, .71), person(60, .96, trim=10)
    ds = [side, main] if reverse else [main, side]
    ids = put(t, 1050, ds, view())
    assert ids == ({0:2, 1:1} if reverse else {0:1, 1:2})
    assert [len(t.at(i).rgb_hits) for i in (1,2)] == [2,2]


@pytest.mark.parametrize('case', ['side_overlap', 'missing_projection', 'depth_conflict'])
def test_never_resolve_competing_detections_without_clear_projected_advantage(case):
    t = PresenceTracker()
    depth = np.full((240,320), 3.)
    put(t, 1000, [person(40)], view(), depth)
    side = person(60, .95, trim=0 if case=='side_overlap' else 10)
    target_view = None if case=='missing_projection' else view()
    # A missing pose on both sides still allows ordinary image candidates.
    if case=='missing_projection':
        t = PresenceTracker()
        put(t, 1000, [person(40)], None)
    ids = put(t, 1060, [person(40), side], target_view, depth+2 if case=='depth_conflict' else depth)
    assert set(ids.values()) == {2,3}
    assert t.at(1).captures == 1


def test_two_active_sources_and_prior_cooccurrence_block_suppression():
    for lost in (False, True):
        t = PresenceTracker()
        put(t, 1000, [person(40), person(60)], view())
        if lost:
            assert put(t, 1030, [person(33)], view()) == {0:1}
        assert put(t, 1060, [person(39)], view()) == {0:3}
        assert t.at(2).captures == 1


@pytest.mark.parametrize('shift', [20, -20])
def test_partial_mask_recovery_cannot_complete_old_votes(shift):
    t = PresenceTracker()
    for ms in (1000,1200,1400):
        put(t, ms, [person(80)], view())
    put(t, 1500, [], view())
    put(t, 1700, [person(80+shift)], view())
    track = t.at(t.frames[1_700_000_000][0]['track_id'])
    assert track.visual_state == 'person_candidate'
    assert len(track.rgb_hits) == len(track.nav_hits) == 1
    for ms in (1900,2100,2300):
        put(t, ms, [person(80+shift)], view())
    assert track.visual_state == 'visually_confirmed'


def test_recovery_with_majority_support_keeps_valid_votes():
    t = PresenceTracker()
    for ms in (1000,1200,1400):
        put(t, ms, [person(80)], view())
    put(t, 1500, [], view())
    assert put(t, 1700, [person(95)], view()) == {0:1}
    assert t.at(1).visual_state == 'visually_confirmed'


@pytest.mark.parametrize('gap,expected', [(100, 2), (101, 3)])
def test_lost_singleton_needs_recent_uncontested_projection(gap, expected):
    t = PresenceTracker()
    put(t, 1000, [person(68, .35)], view())
    put(t, 1050, [person(40)], view())
    put(t, 1100, [], view())
    assert put(t, 1050+gap, [person(54)], view()) == {0:expected}


@pytest.mark.parametrize('case', ['clean', 'vote', 'depth', 'expired', 'missing_pose'])
def test_lost_source_with_support_requires_isolation_and_consistent_geometry(case):
    t = PresenceTracker()
    old = .8 if case=='vote' else .35
    pose = None if case=='missing_pose' else view()
    depth = np.full((240, 320), 3.) if case=='depth' else None
    put(t, 950, [person(68, old)], pose, depth)
    for ms in (1000, 1200, 1400, 1590):
        assert put(t, ms, [person(40)], pose, depth) == {0:2}
    if case=='expired':
        # Keep both candidates within the 1.5 s recovery window while the
        # oldest vote of source 2 falls outside the 2 s confirmation window.
        assert put(t, 1650, [person(68, old)], pose) == {0:1}
    now = 3070 if case=='expired' else 1850
    put(t, now-20, [], pose)
    ids = put(t, now, [person(54)], pose, depth+2 if case=='depth' else None)
    if case=='clean':
        assert ids == {0:2}
        # A disputed recovery cannot itself supply the confirming vote.
        assert t.at(2).visual_state == 'person_candidate'
        assert len(t.at(2).rgb_hits) == 4
        assert put(t, now+20, [person(54, .5)], pose) == {0:2}
        assert t.at(2).visual_state == 'person_candidate'
        assert put(t, now+40, [person(54)], pose) == {0:2}
        assert t.at(2).visual_state == 'visually_confirmed'
    else:
        assert ids == {0:3}
        assert t.at(2).visual_state == 'person_candidate'


def test_recovery_cannot_promote_a_small_contained_fragment():
    t = PresenceTracker()
    for ms in (1000, 1200, 1400):
        put(t, ms, [person(40)], view())
    put(t, 1500, [], view())
    assert put(t, 1700, [person(40, trim=24)], view()) == {0:1}
    assert len(t.at(1).rgb_hits) == 1
    assert t.at(1).visual_state == 'person_candidate'


def test_translation_by_itself_cannot_resolve_competing_lost_sources():
    t = PresenceTracker()
    put(t, 1000, [person(68, .35)], view())
    put(t, 1050, [person(40)], view())
    put(t, 1100, [], view())
    translated = view()
    translated['origin'][0] = .03
    assert put(t, 1150, [person(54)], translated) == {0:3}


def test_centred_recovery_requires_followup_and_does_not_infer_depth():
    t = PresenceTracker()
    def narrow(x):
        mask = np.zeros((240,320),bool)
        mask[90:150,x+14:x+26] = True
        return PersonMask((x,80,40,80),.85,mask)
    for ms in (1000, 1200, 1400):
        put(t, ms, [narrow(80)], view())
    put(t, 1500, [], view())
    # Only a third of the thin mask overlaps without the 8 px residual.
    assert put(t, 1700, [narrow(88)], view()) == {0:1}
    assert t.at(1).visual_state == 'person_candidate'
    assert len(t.at(1).rgb_hits) == 3 and len(t.at(1).nav_hits) == 1
    assert t.at(1).position is None
    assert put(t, 1720, [narrow(88)], view()) == {0:1}
    assert t.at(1).visual_state == 'visually_confirmed'


def test_centred_recheck_never_wraps_or_renormalizes_clipped_masks():
    from person_search.presence import centered_mask_majority, mask_support
    old = np.zeros((16,16),bool)
    old[:,12:] = True
    shifted = np.roll(old, 3, axis=1)
    assert not centered_mask_majority(mask_support(old),mask_support(shifted),
                                      (4,0,12,16),(7,0,12,16))
    clipped = np.zeros_like(old)
    clipped[:,15] = True
    assert not centered_mask_majority(mask_support(old),mask_support(clipped),
                                      (4,0,12,16),(7,0,12,16))


@pytest.mark.parametrize('gap,score,delayed', [(100, .49, False), (101, .49, True), (101, .70, False)])
def test_low_score_return_after_a_gap_requires_two_new_votes(gap, score, delayed):
    from person_search.presence import PresenceConfig
    t = PresenceTracker(PresenceConfig(min_frames=5, min_span_s=.8))
    for ms in (1000, 1200, 1400, 1600, 1700):
        put(t, ms, [person(80)], view())
    put(t, 1750, [], view())
    assert put(t, 1700+gap, [person(80, score)], view()) == {0:1}
    put(t, 1820, [person(80)], view())
    track = t.at(1)
    assert (track.visual_state == 'person_candidate') == delayed
    assert len(track.rgb_hits) == (6 if score < .70 else 7)
    put(t, 1840, [person(80, .65)], view())
    assert (track.visual_state == 'person_candidate') == delayed
    put(t, 1860, [person(80)], view())
    assert track.visual_state == 'visually_confirmed'
    assert len([e for e in t.events if e['event'] == 'visual_confirmed']) == 1


@pytest.mark.parametrize('x,y,isolated,wait', [
    (0, 80, True, True), (280, 80, True, True),
    (80, 0, True, True), (80, 160, True, True),
    (80, 159, True, False), (80, 160, False, False),
])
def test_clipped_isolated_vote_waits_for_new_trusted_capture(x, y, isolated, wait):
    from person_search.presence import PresenceConfig
    t = PresenceTracker(PresenceConfig(min_frames=5, min_span_s=.8))
    mask = np.zeros((240, 320), bool)
    mask[y:y+80, x:x+40] = True

    def hit(ms, score):
        d = PersonMask((x, y, 40, 80), score, mask)
        assert put(t, ms, [d], view()) == {0:1}

    for ms in (1000, 1100, 1200, 1300 if isolated else 1400):
        hit(ms, .8)
    for ms in (1500, 1600, 1700):
        hit(ms, .45)
    hit(1800, .8)
    track = t.at(1)
    assert (track.visual_state == 'person_candidate') == wait
    assert len(track.rgb_hits) == 5
    # Moving off the edge on a weak frame cannot confirm an earlier vote.
    mask[[0, -1], :] = False
    mask[:, [0, -1]] = False
    hit(1820, .55)
    assert (track.visual_state == 'person_candidate') == wait
    hit(1840, .7)
    assert track.visual_state == 'visually_confirmed'
    assert len(track.rgb_hits) == 6
    assert track.confirmed_capture_s == pytest.approx(1.84 if wait else 1.8)
    assert sum(e['event']=='visual_confirmed' for e in t.events) == 1


@pytest.mark.parametrize('second,bottom,wait', [(1950,240,True), (1800,240,False), (1950,239,False)])
def test_clipped_sequence_with_isolated_first_vote(second, bottom, wait):
    from person_search.presence import PresenceConfig
    t = PresenceTracker(PresenceConfig(min_frames=5, min_span_s=.8))
    mask = np.zeros((240,320), bool)
    mask[bottom-80:bottom,80:120] = True

    def hit(ms, score):
        d = PersonMask((80,bottom-80,40,80), score, mask)
        assert put(t, ms, [d], view()) == {0:1}

    hit(1000,.8)
    for ms in range(1050,second,50):
        hit(ms,.5)
    for ms in (second,2050,2070,2200,2250,2380,2420,2770,2970):
        hit(ms,.8)
    track = t.at(1)
    assert len(track.rgb_hits) == 10
    assert (track.visual_state == 'person_candidate') == wait
    # Expiring the opening hit on a low score cannot sign a confirmation.
    hit(3010,.5)
    assert (track.visual_state == 'person_candidate') == wait
    hit(3050,.7)
    assert track.visual_state == 'visually_confirmed'
    assert len(track.rgb_hits) == 10
    assert track.confirmed_capture_s == pytest.approx(3.05 if wait else 2.20)
    assert sum(e['event']=='visual_confirmed' for e in t.events) == 1


@pytest.mark.parametrize('gap,trim,wait', [(401, 20, True), (400, 20, False), (401, 19, False)])
def test_partial_mask_after_quorum_and_vote_gap(gap, trim, wait):
    from person_search.presence import PresenceConfig
    t = PresenceTracker(PresenceConfig(min_frames=5, min_span_s=.8))
    for ms in (1000, 1100, 1200, 1300, 1400):
        put(t, ms, [person(80)], view())
    for ms in (1500, 1600, 1700):
        put(t, ms, [person(80, .55, trim=trim)], view())
    assert put(t, 1400+gap, [person(80, trim=trim)], view()) == {0: 1}
    track = t.at(1)
    assert (track.visual_state == 'person_candidate') == wait
    assert len(track.rgb_hits) == 6 and len(track.nav_hits) == 9
    put(t, 1850, [person(80, trim=trim)], view())
    assert (track.visual_state == 'person_candidate') == wait
    put(t, 1870, [person(80, .55)], view())
    assert (track.visual_state == 'person_candidate') == wait
    put(t, 1900, [person(80)], view())
    assert track.confirmed_capture_s == pytest.approx(1.9 if wait else (1400+gap)/1000)
    assert sum(e['event']=='visual_confirmed' for e in t.events) == 1


def test_quorum_comparison_uses_rotation_and_ignores_expired_votes():
    from person_search.presence import PresenceConfig
    config = PresenceConfig(min_frames=5, min_span_s=.8)
    first, turned = view(), view(.13)
    full = person(80)
    moved = PersonMask(rotated_box(full.box, first, turned), .8,
                       projected_mask(full.mask, rotation_projection(first, turned)))
    assert 2*np.count_nonzero(full.mask & moved.mask) < moved.mask.sum()
    t = PresenceTracker(config)
    for ms in (1000, 1100, 1200, 1300, 1400):
        put(t, ms, [full], first)
    assert put(t, 1850, [moved], turned) == {0: 1}
    assert t.at(1).confirmed_capture_s == pytest.approx(1.85)

    t = PresenceTracker(config)
    for ms in (1000, 1100, 1200, 1300, 1400):
        put(t, ms, [full], first)
    put(t, 1500, [person(80, .5, trim=22)], first)
    for ms in (1900, 2200, 2500, 2800, 3000, 3300):
        put(t, ms, [person(80, trim=22)], first)
    assert t.at(1).visual_state == 'person_candidate'
    put(t, 3450, [person(80, trim=22)], first)
    assert t.at(1).confirmed_capture_s == pytest.approx(3.45)
