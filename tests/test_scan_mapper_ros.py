"""Real ROS 2 messages and mapper queue. No simulation or actuator publisher."""
import json
from types import SimpleNamespace
import pytest
import numpy as np
from scipy.spatial.transform import Rotation

rclpy = pytest.importorskip('rclpy')
from sensor_msgs.msg import Image
from std_msgs.msg import String
from annual_runtime.pointcloud_mapping_node import PointCloudMapper


@pytest.fixture
def mapper(tmp_path):
    params = tmp_path/'params.json'
    args = dict(scan_session='here', bounds=json.dumps([[-3,-3,0],[3,3,4]]))
    params.write_text(json.dumps(dict(pointcloud_mapper=dict(ros__parameters=args))))
    rclpy.init(args=['--ros-args','--params-file',str(params)], domain_id=186)
    node = PointCloudMapper()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def depth(ns):
    m = Image()
    m.header.stamp.sec, m.header.stamp.nanosec = divmod(ns, 10**9)
    m.width, m.height, m.step, m.encoding = 16, 16, 64, '32FC1'
    m.data = np.full((16,16), 1., np.float32).tobytes()
    return m


def add(node, t, yaw):
    assert node.poses.add(t, [0.,0.,1.5], Rotation.from_euler('z', yaw).as_quat())


def status(node, t, ready=False):
    node.execution(String(data=json.dumps(dict(drone=0, time=t, scan_session='here',
        ready=ready, reason='initial_yaw_scan', reference=[0.,0.,1.75]))))


def test_wait_for_measured_bracket_and_commit_only_success(mapper):
    node = mapper
    status(node, 1.)
    add(node, .98, .01)
    node.cloud(depth(10**9))
    assert len(node.pending) == 1 and node.sequence == 0
    add(node, 1.02, .03)
    node.drain()
    assert not node.pending and node.scan.integrated_turn is None
    node.calibration = SimpleNamespace(width=16,height=16,k=[12.,0.,8.,0.,12.,8.,0.,0.,1.])
    node.cloud(depth(1_010_000_000))
    assert node.sequence == 1 and node.scan.angle == pytest.approx(.025)
    add(node, 1.06, .13)
    node.cloud(depth(1_059_999_990))
    assert node.sequence == 1
    node.cloud(depth(1_060_000_000))
    assert node.sequence == 2 and node.scan.used == {1}
    add(node, 1.12, .18)
    node.cloud(depth(1_120_000_000))
    assert node.sequence == 2
    status(node, 1.13, True)
    add(node, 1.21, .39)
    node.cloud(depth(1_210_000_000))
    assert node.sequence == 2
    add(node, 1.45, .70)
    node.cloud(depth(1_420_000_000))
    assert node.sequence == 2  # interval exceeds PoseHistory.max_gap
    node.cloud(depth(1_450_000_000))
    assert node.sequence == 3


def test_full_queue_preserves_order_reports_eviction_and_fault_retires(mapper):
    node = mapper
    log = []
    node.map_timing = SimpleNamespace(event=lambda key, **kw: log.append((key, kw)), close=lambda: None)
    for i in range(33):
        node.cloud(depth(10**9+i*16_666_667))
    node.cloud(depth(10**9))
    assert len(node.pending) == 32
    drops = [kw for key,kw in log if key == 'depth_overflow']
    assert len(drops) == 1 and drops[0]['capture_ns'] == 10**9 and drops[0]['queued_ns'] >= 0
    assert node.pending[0][0] == pytest.approx(1.016666667)
    t = node.get_clock().now().nanoseconds*1e-9
    node.flight_status(String(data=json.dumps(dict(drone=0,time=t,flight_session_fault='reset'))))
    node.cloud(depth(2*10**9))
    assert not node.pending and node.sequence == 0


def test_repeated_free_rays_cannot_accelerate_clearing_but_hits_still_win(mapper):
    node = mapper
    node.calibration = SimpleNamespace(width=16, height=16, k=[12.,0.,8.,0.,12.,8.,0.,0.,1.])
    pose = (np.array([0., 0., 1.5]), Rotation.identity(), (1., 1.))
    def integrate(time, distance):
        image = depth(round(time*1e9))
        image.data = np.full((16,16), distance, np.float32).tobytes()
        node.integrate(image, time, pose)
    integrate(1., 1.)
    occupied = node.map.state == 1
    assert occupied.any() and (node.map.state == -1).any()
    integrate(1.10, 2.)
    traversed = occupied & (node.belief < 1.)
    assert traversed.any()
    after = node.belief[traversed].copy()
    for t in [1.16, 1.23, 1.31, 1.44]:
        integrate(t, 2.)
        np.testing.assert_array_equal(node.belief[traversed], after)
        assert np.all(node.map.state[traversed] == 1)
    integrate(1.46, 2.)
    assert np.all(node.map.state[traversed] == 0)
    integrate(1.52, 1.)
    assert np.all(node.map.state[traversed] == 1)
    assert np.all(node.map.state[0,0,:] == -1)
