import json
from dataclasses import replace

import numpy as np
import pytest

from tools.search.static_surface_replay import compare, envelope, measured_surface


def sample(ns=1_000_000_000):
    row = dict(robot='uav', session='s', counter='7', frame='map', frame_version='v',
               clock_domain='mission', map_epoch='e', observation_id=f'uav/s/rgb/{ns}/1',
               capture_s=ns*1e-9, support_pixels=6, has_bearing=True, confidence=.5,
               support_captures=1, identity_input_state='completed',
               visual_state='person_candidate', calibration_id='k')
    masks = np.zeros((2, 9, 11), dtype=bool)
    masks[1, 3:6, 4:6] = True
    depth = np.where(masks[1], 2., 3.)
    registration = dict(depth_stamp_ns=ns, rgb_stamp_ns=ns, calibration_id='k')
    g = dict(stamp_ns=ns, depth=depth, k=[10,0,5,0,10,4,0,0,1], camera_to_map=np.eye(4),
             registration_json=json.dumps(registration))
    return row, row['capture_s']+.02, dict(stamp_ns=ns, masks=masks), g, masks


def test_mask_and_depth_binding():
    row, t, rgb, g, masks = sample()
    a = measured_surface(row, t, rgb, g, masks)
    assert a.background_gap == 1
    assert envelope(a.points) == pytest.approx((np.hypot(.2,.4), 2, .4))
    assert envelope(a.points[:2]) == pytest.approx((.2, 2, .2))
    for change in [dict(identity_input_state='pending'), dict(support_captures=0),
                   dict(observation_id='uav/s/rgb/1000000000/0'), dict(session='other'),
                   dict(observation_id='uav/s/rgb/1000000000/-1'),
                   dict(calibration_id='old'), dict(visual_state='visually_confirmed')]:
        assert measured_surface({**row, **change}, t, rgb, g, masks) is None
    assert measured_surface(row, t, rgb, dict(g, stamp_ns=2), masks) is None
    g['depth'][~masks[1]] = np.nan
    assert measured_surface(row, t, rgb, g, masks).background_gap is None
    g['depth'][3,4] = 8.
    assert measured_surface(row, t, rgb, g, masks) is None


def test_cross_view_evidence_excludes_other_sources_late_and_repeated_samples():
    a = measured_surface(*sample())
    b = measured_surface(*sample(1_500_000_000))
    future = measured_surface(*sample(1_510_000_000))
    history = [b, future, replace(a, source=('other',)), replace(a, published_s=2.)]
    assert not compare(b, history, 1., 1.55)
    assert not compare(b, [a], 1., 1.51)
    assert compare(b, [a], 1., 3.5) == {a.stamp_ns: 1.}
    assert not compare(b, [a], 1., 3.500000001)
    assert not compare(b, [a], 1.01, 1.55)
    assert compare(b, history+[a,a], 1., 1.55) == {a.stamp_ns: 1.}
    b.transform[0,3] += .2
    b.points[:,0] += .2
    assert compare(b, [a], 1., 1.55) == {a.stamp_ns: .5}
    b.depth[b.support] += .3
    assert compare(b, [a], 1., 1.55) == {a.stamp_ns: 0.}
