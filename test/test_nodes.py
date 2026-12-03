import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import BatteryState
from ubiquity_core_utils.odom_tf_broadcaster import OdomTFBroadcaster
from ubiquity_core_utils.twist_bridge import TwistBridge


def setup_module():
    rclpy.init()


def teardown_module():
    rclpy.shutdown()


def test_twist_bridge():
    node = TwistBridge()
    received = []
    node.pub = type('MockPub', (), {'publish': lambda self, msg: received.append(msg)})()

    twist = Twist()
    twist.linear.x = 0.5
    twist.angular.z = 1.2
    node.cmd_vel_callback(twist)

    assert len(received) == 1
    stamped = received[0]
    assert stamped.twist.linear.x == 0.5
    assert stamped.twist.angular.z == 1.2
    assert stamped.header.frame_id == 'base_link'
    assert stamped.header.stamp.sec > 0 or stamped.header.stamp.nanosec > 0
    node.destroy_node()


def test_battery_relay_normalization():
    node = OdomTFBroadcaster()
    received = []
    node.battery_pub = type('MockPub', (), {'publish': lambda self, msg: received.append(msg)})()

    # Case 1: msg.charge in 0..100 range
    b1 = BatteryState()
    b1.charge = 85.0
    b1.percentage = float('nan')
    node.battery_callback(b1)
    assert math.isclose(received[-1].percentage, 0.85, rel_tol=1e-3)
    assert received[-1].header.stamp.sec > 0 or received[-1].header.stamp.nanosec > 0

    # Case 2: msg.percentage > 1.0 (e.g. 74.0%)
    b2 = BatteryState()
    b2.percentage = 74.0
    node.battery_callback(b2)
    assert math.isclose(received[-1].percentage, 0.74, rel_tol=1e-3)

    # Case 3: already normalized 0.0..1.0
    b3 = BatteryState()
    b3.percentage = 0.62
    node.battery_callback(b3)
    assert math.isclose(received[-1].percentage, 0.62, rel_tol=1e-3)
    node.destroy_node()


def test_odometry_fast_path():
    node = OdomTFBroadcaster()
    odom_received = []
    node.odom_pub = type('MockPub', (), {'publish': lambda self, msg: odom_received.append(msg)})()

    # Single MCB
    m = Odometry()
    m.pose.pose.position.x = 2.0
    m.pose.pose.position.y = 1.0
    m.pose.pose.orientation.w = 1.0
    m.twist.twist.linear.x = 0.4
    node.msgs['/mcb/odometry'] = (m, time.monotonic())

    node.publish_odometry()
    assert len(odom_received) == 1
    res = odom_received[0]
    assert res.pose.pose.position.x == 2.0
    assert res.pose.pose.position.y == 1.0
    assert res.pose.pose.orientation.w == 1.0
    assert res.twist.twist.linear.x == 0.4
    assert res.header.frame_id == 'odom'
    assert res.child_frame_id == 'base_link'
    node.destroy_node()


def test_odometry_stale_filter():
    node = OdomTFBroadcaster()
    odom_received = []
    node.odom_pub = type('MockPub', (), {'publish': lambda self, msg: odom_received.append(msg)})()

    # Message older than stale timeout (1.0s)
    m = Odometry()
    m.pose.pose.position.x = 5.0
    node.msgs['/mcb/odometry'] = (m, time.monotonic() - 2.5)

    node.publish_odometry()
    assert len(odom_received) == 0
    node.destroy_node()


def test_odometry_multi_mcb_averaging():
    node = OdomTFBroadcaster()
    odom_received = []
    node.odom_pub = type('MockPub', (), {'publish': lambda self, msg: odom_received.append(msg)})()

    # Two MCBs (e.g. front and rear controllers)
    m1 = Odometry()
    m1.pose.pose.position.x = 1.0
    m1.pose.pose.orientation.w = 1.0

    m2 = Odometry()
    m2.pose.pose.position.x = 3.0
    m2.pose.pose.orientation.w = 1.0

    now = time.monotonic()
    node.msgs['/mcb1/odometry'] = (m1, now)
    node.msgs['/mcb2/odometry'] = (m2, now)

    node.publish_odometry()
    assert len(odom_received) == 1
    res = odom_received[0]
    assert math.isclose(res.pose.pose.position.x, 2.0, rel_tol=1e-3)
    assert math.isclose(res.pose.pose.orientation.w, 1.0, rel_tol=1e-3)
    node.destroy_node()


def test_odom_tf_eager_subscription_before_discovery_timer():
    node = OdomTFBroadcaster()
    assert '/mcb/odometry' in node.subs
    assert node.has_parameter('publish_rate_hz')
    node.destroy_node()


def _stamp_to_ns(stamp) -> int:
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def _make_fake_clock(clock_box):
    class _FakeTime:
        def __init__(self, ns):
            self.nanoseconds = ns

    class _FakeClock:
        def now(self):
            return _FakeTime(clock_box[0])

    return _FakeClock()


def test_event_driven_publish_on_record_odom():
    node = OdomTFBroadcaster()
    odom_received = []
    tf_received = []
    node.odom_pub = type('MockPub', (), {'publish': lambda self, msg: odom_received.append(msg)})()
    node.tf_broadcaster = type(
        'MockTF', (), {'sendTransform': lambda self, msg: tf_received.append(msg)}
    )()

    m = Odometry()
    m.header.stamp.sec = 1234
    m.header.stamp.nanosec = 500_000_000
    m.pose.pose.position.x = 1.5
    m.pose.pose.position.y = -0.5
    m.pose.pose.orientation.w = 1.0
    m.twist.twist.angular.z = 0.5

    node._record_odom('/mcb/odometry', m)

    assert len(odom_received) == 1
    assert len(tf_received) == 1
    assert odom_received[0].pose.pose.position.x == 1.5
    assert odom_received[0].pose.pose.position.y == -0.5
    assert odom_received[0].twist.twist.angular.z == 0.5
    assert tf_received[0].header.frame_id == 'odom'
    assert tf_received[0].child_frame_id == 'base_link'
    assert tf_received[0].header.stamp == odom_received[0].header.stamp
    assert tf_received[0].transform.translation.x == 1.5
    node.destroy_node()


def test_no_duplicate_periodic_republish():
    node = OdomTFBroadcaster()
    odom_received = []
    tf_received = []
    node.odom_pub = type('MockPub', (), {'publish': lambda self, msg: odom_received.append(msg)})()
    node.tf_broadcaster = type(
        'MockTF', (), {'sendTransform': lambda self, msg: tf_received.append(msg)}
    )()

    m = Odometry()
    m.pose.pose.orientation.w = 1.0
    node._record_odom('/mcb/odometry', m)

    # Spin past multiple legacy 50 ms (20 Hz) intervals with no new input
    deadline = time.monotonic() + 0.16
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.01)

    assert len(odom_received) == 1
    assert len(tf_received) == 1
    node.destroy_node()


def test_monotonic_timestamps_rapid_and_jittery():
    node = OdomTFBroadcaster()
    odom_received = []
    tf_received = []
    node.odom_pub = type('MockPub', (), {'publish': lambda self, msg: odom_received.append(msg)})()
    node.tf_broadcaster = type(
        'MockTF', (), {'sendTransform': lambda self, msg: tf_received.append(msg)}
    )()

    base_pi_ns = 1_750_000_000_000_000_000
    clock_box = [base_pi_ns]
    node.get_clock = lambda: _make_fake_clock(clock_box)

    # Sequence includes zero-dt bursts and slightly backward source stamps
    samples = [
        (100.000, 0.000),
        (100.000, 0.000),  # identical source and wall time
        (100.100, 0.110),
        (100.090, 0.115),  # out-of-order / backward source stamp
        (100.200, 0.200),
        (0.000, 0.200),    # zero source stamp at identical wall time
    ]

    for src_sec_f, pi_offset_s in samples:
        clock_box[0] = base_pi_ns + int(round(pi_offset_s * 1_000_000_000))
        m = Odometry()
        sec = int(src_sec_f)
        nsec = int(round((src_sec_f - sec) * 1_000_000_000))
        m.header.stamp.sec = sec
        m.header.stamp.nanosec = nsec
        m.pose.pose.orientation.w = 1.0
        node._record_odom('/mcb/odometry', m)

    stamps = [_stamp_to_ns(msg.header.stamp) for msg in odom_received]
    assert len(stamps) == len(samples)
    for prev, curr in zip(stamps, stamps[1:]):
        assert curr > prev, f'Non-monotonic stamp: {curr} <= {prev}'
    node.destroy_node()


def test_clock_offset_smoothing_and_reboot_reset():
    node = OdomTFBroadcaster()
    odom_received = []
    node.odom_pub = type('MockPub', (), {'publish': lambda self, msg: odom_received.append(msg)})()
    node.tf_broadcaster = type('MockTF', (), {'sendTransform': lambda self, msg: None})()

    base_pi_ns = 1_750_000_000_000_000_000
    clock_box = [base_pi_ns]
    node.get_clock = lambda: _make_fake_clock(clock_box)

    def _send(src_s: float, pi_off_s: float):
        clock_box[0] = base_pi_ns + int(round(pi_off_s * 1_000_000_000))
        m = Odometry()
        sec = int(src_s)
        m.header.stamp.sec = sec
        m.header.stamp.nanosec = int(round((src_s - sec) * 1_000_000_000))
        m.pose.pose.orientation.w = 1.0
        node._record_odom('/mcb/odometry', m)
        return _stamp_to_ns(odom_received[-1].header.stamp)

    # Normal sample establishes baseline offset
    t0 = _send(10000.0, 0.000)
    assert t0 == base_pi_ns

    # Delayed arrival (+20 ms serial burst): smoothed stamp stays near +100 ms, not +120 ms
    t1 = _send(10000.1, 0.120)
    dt1_ms = (t1 - t0) / 1_000_000.0
    assert 99.0 <= dt1_ms <= 102.0
    assert t1 <= base_pi_ns + 120_000_000

    # Normal arrival again
    t2 = _send(10000.2, 0.200)
    assert t2 == base_pi_ns + 200_000_000

    # Sudden MCB reboot: uptime jumps from 10000.2s -> 1.0s
    t3 = _send(1.0, 1.500)
    expected_t3 = base_pi_ns + 1_500_000_000
    assert t3 == expected_t3
    assert t3 > t2

    # Post-reboot cadence resumes smoothly
    t4 = _send(1.1, 1.605)
    dt4_ms = (t4 - t3) / 1_000_000.0
    assert 99.0 <= dt4_ms <= 105.0
    assert t4 <= base_pi_ns + 1_605_000_000
    node.destroy_node()


def test_odometry_multi_mcb_quaternion_hemisphere_alignment():
    node = OdomTFBroadcaster()
    odom_received = []
    node.odom_pub = type('MockPub', (), {'publish': lambda self, msg: odom_received.append(msg)})()
    node.tf_broadcaster = type('MockTF', (), {'sendTransform': lambda self, msg: None})()

    # +179 deg and -179 deg yaw have antipodal quaternion representations
    half_pos = math.radians(179.0) / 2.0
    half_neg = math.radians(-179.0) / 2.0

    m1 = Odometry()
    m1.pose.pose.orientation.z = math.sin(half_pos)
    m1.pose.pose.orientation.w = math.cos(half_pos)

    m2 = Odometry()
    m2.pose.pose.orientation.z = math.sin(half_neg)
    m2.pose.pose.orientation.w = math.cos(half_neg)

    now = time.monotonic()
    node.msgs['/mcb1/odometry'] = (m1, now)
    node.msgs['/mcb2/odometry'] = (m2, now)

    node.publish_odometry()
    assert len(odom_received) == 1
    q = odom_received[0].pose.pose.orientation
    assert math.isclose(abs(q.z), 1.0, abs_tol=1e-3)
    assert abs(q.w) < 1e-3
    node.destroy_node()
