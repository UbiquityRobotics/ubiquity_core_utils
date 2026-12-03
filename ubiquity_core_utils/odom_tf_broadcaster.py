import math
import signal
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from tf2_ros import TransformBroadcaster


class OdomTFBroadcaster(Node):
    """
    Bridge raw MCB odometry and battery telemetry to standard stamped ROS 2 topics.

    Odometry publishing is event-driven: every incoming ``/mcb*/odometry`` sample is
    stamped and published immediately to ``/odom`` and TF (``odom -> base_link``) with
    no periodic polling timer or stale pose re-broadcasts. The legacy
    ``publish_rate_hz`` parameter is retained for launch compatibility and ignored.
    """

    _NS_PER_SEC = 1_000_000_000
    _OFFSET_RESET_THRESHOLD_NS = 500_000_000  # 0.5 s jump triggers offset reset
    _MAX_STAMP_LAG_NS = 150_000_000  # Clamp smoothed stamp to [now - 0.15 s, now]
    _OFFSET_EWMA_ALPHA = 0.02

    def __init__(self):
        super().__init__('odom_tf_broadcaster')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_link')
        # Deprecated: retained for backward compatibility with launch files; ignored.
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('stale_timeout_sec', 1.0)
        self.declare_parameter('publish_tf', True)

        self.odom_frame_id = self.get_parameter(
            'odom_frame_id').get_parameter_value().string_value
        self.base_frame_id = self.get_parameter(
            'base_frame_id').get_parameter_value().string_value
        self.stale_timeout = self.get_parameter(
            'stale_timeout_sec').get_parameter_value().double_value
        self.publish_tf = self.get_parameter(
            'publish_tf').get_parameter_value().bool_value

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        # Relay /mcb/battery_state to /battery_state with normalization
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.battery_sub = self.create_subscription(
            BatteryState, '/mcb/battery_state', self.battery_callback, 10
        )

        self.subs = {}
        self.msgs = {}
        self._clock_offsets = {}
        self._last_stamp_ns = 0
        self._discovery_fast = True

        self.get_logger().info(
            'OdomTFBroadcaster initialized in event-driven mode '
            '(publish_rate_hz parameter is deprecated and ignored)'
        )

        # Subscribe eagerly to canonical /mcb/odometry so /odom starts without waiting 5s
        self._subscribe_odom_topic('/mcb/odometry')
        self._discovery_timer = self.create_timer(0.5, self.discover_topics)
        self.discover_topics()

    def _subscribe_odom_topic(self, topic: str):
        if topic not in self.subs:
            self.get_logger().info(f"Subscribing to MCB odometry topic: '{topic}'")
            self.subs[topic] = self.create_subscription(
                Odometry, topic, lambda m, t=topic: self._record_odom(t, m), 10
            )

    def battery_callback(self, msg: BatteryState):
        """Relay and normalize battery telemetry for standard ROS 2 monitoring."""
        if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
            msg.header.stamp = self.get_clock().now().to_msg()
        if 0.0 < msg.charge <= 100.0 and (math.isnan(msg.percentage) or msg.percentage <= 0.0):
            msg.percentage = float(msg.charge) / 100.0
        elif msg.percentage > 1.0:
            msg.percentage = float(msg.percentage) / 100.0
        self.battery_pub.publish(msg)

    def discover_topics(self):
        """Discover active MCB odometry topics and back off polling once traffic arrives."""
        for name, types in self.get_topic_names_and_types():
            if 'nav_msgs/msg/Odometry' in types and 'mcb' in name:
                self._subscribe_odom_topic(name)

        if self._discovery_fast and self.msgs:
            self._discovery_fast = False
            self._discovery_timer.cancel()
            self._discovery_timer = self.create_timer(5.0, self.discover_topics)

    def _record_odom(self, topic: str, msg: Odometry):
        self.msgs[topic] = (msg, time.monotonic())
        self.publish_odometry()

    def _compute_stamp_ns(self, topic, msg, pi_now_ns: int) -> int:
        """Compute a strictly monotonic ROS timestamp in nanoseconds."""
        est_ns = pi_now_ns
        if topic is not None and msg is not None:
            src_sec = msg.header.stamp.sec
            src_nsec = msg.header.stamp.nanosec
            if src_sec > 0 or (src_sec == 0 and src_nsec > 0):
                src_stamp_ns = src_sec * self._NS_PER_SEC + src_nsec
                raw_offset_ns = pi_now_ns - src_stamp_ns
                prev_offset_ns = self._clock_offsets.get(topic)

                if prev_offset_ns is None:
                    offset_ns = raw_offset_ns
                else:
                    innovation_ns = raw_offset_ns - prev_offset_ns
                    if abs(innovation_ns) > self._OFFSET_RESET_THRESHOLD_NS:
                        offset_ns = raw_offset_ns
                    elif innovation_ns < 0:
                        offset_ns = raw_offset_ns
                    else:
                        offset_ns = prev_offset_ns + int(
                            round(self._OFFSET_EWMA_ALPHA * innovation_ns)
                        )

                self._clock_offsets[topic] = offset_ns
                est_ns = src_stamp_ns + offset_ns

                min_ns = max(0, pi_now_ns - self._MAX_STAMP_LAG_NS)
                if est_ns < min_ns:
                    est_ns = min_ns
                elif est_ns > pi_now_ns:
                    est_ns = pi_now_ns

        stamp_ns = max(est_ns, self._last_stamp_ns + 1)
        self._last_stamp_ns = stamp_ns
        return stamp_ns

    def publish_odometry(self):
        """Aggregate active odometry sources, apply monotonic ROS timestamp, and broadcast TF."""
        if not self.msgs:
            return

        now_mono = time.monotonic()
        active = [
            (topic, m)
            for topic, (m, t) in self.msgs.items()
            if (now_mono - t) <= self.stale_timeout
        ]
        if not active:
            return

        pi_now_ns = self.get_clock().now().nanoseconds
        n_msgs = len(active)

        if n_msgs == 1:
            topic, m = active[0]
            stamp_ns = self._compute_stamp_ns(topic, m, pi_now_ns)
            odom = Odometry()
            odom.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
            odom.header.frame_id = self.odom_frame_id
            odom.child_frame_id = self.base_frame_id
            odom.pose = m.pose
            odom.twist = m.twist
            q = m.pose.pose.orientation
            pos = m.pose.pose.position
        else:
            stamp_ns = self._compute_stamp_ns(None, None, pi_now_ns)
            odom = Odometry()
            odom.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
            odom.header.frame_id = self.odom_frame_id
            odom.child_frame_id = self.base_frame_id
            inv_n = 1.0 / n_msgs
            qx = 0.0
            qy = 0.0
            qz = 0.0
            qw = 0.0

            for _, m in active:
                p = m.pose.pose.position
                o = m.pose.pose.orientation
                tw = m.twist.twist
                odom.pose.pose.position.x += p.x * inv_n
                odom.pose.pose.position.y += p.y * inv_n
                odom.pose.pose.position.z += p.z * inv_n

                sign = -1.0 if (qx * o.x + qy * o.y + qz * o.z + qw * o.w) < 0.0 else 1.0
                qx += sign * o.x * inv_n
                qy += sign * o.y * inv_n
                qz += sign * o.z * inv_n
                qw += sign * o.w * inv_n

                odom.twist.twist.linear.x += tw.linear.x * inv_n
                odom.twist.twist.angular.z += tw.angular.z * inv_n

            q = odom.pose.pose.orientation
            norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
            if norm > 0.0:
                q.x = qx / norm
                q.y = qy / norm
                q.z = qz / norm
                q.w = qw / norm
            else:
                q.w = 1.0
            pos = odom.pose.pose.position

        self.odom_pub.publish(odom)

        if self.publish_tf:
            t = TransformStamped(header=odom.header, child_frame_id=odom.child_frame_id)
            t.transform.translation.x = pos.x
            t.transform.translation.y = pos.y
            t.transform.translation.z = pos.z
            t.transform.rotation = q
            self.tf_broadcaster.sendTransform(t)


def main(args=None):
    """Execute the OdomTFBroadcaster node."""
    rclpy.init(args=args)
    node = OdomTFBroadcaster()
    stop_requested = False

    def _on_signal(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
