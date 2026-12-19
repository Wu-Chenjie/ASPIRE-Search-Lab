import math

import pytest

from annual_runtime.scan_sampling import ScanSampling


def report(scan, time=1., height=1.75, reason='initial_yaw_scan', **override):
    packet = dict(drone=0, scan_session='here', time=time, reference=[0, 0, height],
                  reason=reason, ready=False)
    scan.report({**packet, **override})


def test_capture_clock_session_order_and_latched_ready():
    s = ScanSampling(0, 'here')
    report(s, scan_session='other')
    report(s, drone=1)
    assert s.at(1.) is None
    report(s)
    report(s, 1.2, reason='initial_scan_ascent', height=2.65)
    report(s, 1.1, ready=True)
    assert s.at(.99) is None
    assert s.at(1.19) == 1
    assert s.at(1.2) is None
    report(s, 1.4, 2.65)
    report(s, 1.6, 2.65)
    report(s, 1.6, 2.65, ready=True)
    report(s, 1.8, 2.65, ready=False)
    assert s.at(1.5) == 2
    assert s.at(1.6) is s.at(1.8) is None
    disabled = ScanSampling(0, '')
    report(disabled, scan_session='')
    assert disabled.at(1.) is None


def test_reference_detects_missed_ascent_without_odometry_noise_or_double_reset():
    s = ScanSampling(0, 'here')
    report(s)
    report(s, 1.2, 2.65, 'initial_scan_ascent')
    report(s, 1.4, 2.65, 'initial_scan_ascent')
    report(s, 1.6, 2.65, actual_position=[0, 0, 2.54])
    report(s, 1.8, 2.65, actual_position=[0, 0, 2.72])
    report(s, 2., 2.20)
    assert [s.at(t) for t in [1., 1.3, 1.5, 1.6, 1.8, 2.]] == [1, None, None, 2, 2, 3]
    report(s, 2.2, 2.2, 'initial_scan_ascent')
    report(s, 2.4, 2.2)
    assert s.at(2.4) == 4
    assert s.at(2.81) == 4
    assert s.at(2.83) is None


@pytest.mark.parametrize('change', [dict(safety_fault='stop'), dict(flight_session_fault='stop'),
                                    dict(reason='odometry_timeout'), dict(reference=[]),
                                    dict(height=float('nan')), dict(ready=None)])
def test_unknown_state_does_not_extend_scan(change):
    s = ScanSampling(0, 'here')
    report(s)
    report(s, 1.2, **change)
    assert s.at(1.19) == 1 and s.at(1.2) is None


@pytest.mark.parametrize('sign', [-1, 1])
def test_wrap_jitter_and_next_turn(sign):
    s = ScanSampling(0, 'here')
    s.commit(1, *s.candidate(1, sign*(math.pi-.01)))
    yaw = sign*(-math.pi+.02)
    angle, lines = s.candidate(1, yaw)
    assert angle == pytest.approx(sign*(math.pi+.02))
    assert lines == (sign*32,)
    # No commit after a rejected depth image. The next good image still qualifies.
    assert s.candidate(1, yaw) == (angle, lines)
    s.commit(1, angle, lines)
    assert not s.candidate(1, sign*(math.pi-.01))[1]
    s.commit(2, *s.candidate(2, sign*(math.pi-.01)))
    assert s.candidate(2, yaw)[1] == lines


def test_multiline_capture_uses_one_frame_and_does_not_backfill():
    s = ScanSampling(0, 'here')
    s.commit(1, *s.candidate(1, -.01))
    angle, lines = s.candidate(1, .31)
    assert lines == (0, 1, 2, 3)
    s.commit(1, angle, lines)
    assert not s.candidate(1, .02)[1]
    for i in range(4, 66):
        yaw = math.remainder(s.STEP*i+.01, math.tau)
        angle, lines = s.candidate(1, yaw)
        assert lines == (i,)
        s.commit(1, angle, lines)
