#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
import traceback

class TimingMonitor(Node):
    def __init__(self):
        super().__init__("timing_monitor_debug")

        self.last_odom_delay = None
        self.last_cmd_period = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.prev_cmd_time = None
        self.odom_count = 0
        self.cmd_count = 0
        self.tf_ok = False

        self.sub_odom = self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.sub_cmd  = self.create_subscription(Twist, "/cmd_vel_safe", self.cmd_cb, 10)

        self.create_timer(1.0, self.report)
        self.get_logger().info("🔍 Timing monitor (FULL DEBUG) started — waiting for data...")

    def odom_cb(self, msg):
        self.odom_count += 1
        now = self.get_clock().now().nanoseconds / 1e9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        self.last_odom_delay = now - stamp
        self.get_logger().debug(f"[odom_cb] count={self.odom_count}  delay={self.last_odom_delay:.4f}s")
        if self.odom_count == 1:
            self.get_logger().info("✅ First /odom message received")

    def cmd_cb(self, msg):
        self.cmd_count += 1
        now = self.get_clock().now().nanoseconds / 1e9
        if self.prev_cmd_time:
            self.last_cmd_period = now - self.prev_cmd_time
            self.get_logger().debug(f"[cmd_cb] count={self.cmd_count}  period={self.last_cmd_period:.4f}s")
        else:
            self.get_logger().debug("[cmd_cb] first message")
        self.prev_cmd_time = now
        if self.cmd_count == 1:
            self.get_logger().info("✅ First /cmd_vel_safe message received")

    def report(self):
        self.get_logger().debug("[report] Timer triggered")
        tf_delay = None
        try:
            tf = self.tf_buffer.lookup_transform("odom", "base_link", Time())
            now_ns = self.get_clock().now().nanoseconds
            tf_stamp_ns = tf.header.stamp.sec * 1e9 + tf.header.stamp.nanosec
            tf_delay = (now_ns - tf_stamp_ns) / 1e9

            if not self.tf_ok:
                self.get_logger().info("✅ TF lookup (odom→base_link) succeeded")
                self.tf_ok = True
        except Exception as e:
            tb = traceback.format_exc(limit=1)
            self.get_logger().warn(f"[report] TF lookup failed: {type(e).__name__} → {e}")
            self.get_logger().debug(f"{tb}")
            tf_delay = None

        # periodic summary
        if self.odom_count == 0:
            self.get_logger().warn("⚠️ No /odom messages received yet")
        if self.cmd_count == 0:
            self.get_logger().warn("⚠️ No /cmd_vel_safe messages received yet")
        if not self.tf_ok:
            self.get_logger().warn("⚠️ No valid TF transform (odom→base_link) yet")

        if self.last_odom_delay and self.last_cmd_period and tf_delay is not None:
            self.get_logger().info(
                f"📊 odom_delay={self.last_odom_delay:.3f}s  "
                f"cmd_period={self.last_cmd_period:.3f}s  "
                f"tf_delay={tf_delay:.3f}s"
            )
        else:
            self.get_logger().debug("[report] Still missing one or more timing elements")

def main():
    rclpy.init()
    node = TimingMonitor()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
