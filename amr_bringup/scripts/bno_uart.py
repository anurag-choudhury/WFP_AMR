#!/usr/bin/env python3
import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

import adafruit_bno08x
from adafruit_bno08x.uart import BNO08X_UART

from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class BNO08xImuNode(Node):
    def __init__(self):
        super().__init__("bno08x_imu")

        # Parameters
        self.declare_parameter("port", "/dev/imu")
        self.declare_parameter("baudrate", 3000000)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("rate", 100.0)  # Hz

        # TF-related params
        self.declare_parameter("publish_tf", False)
        self.declare_parameter("parent_frame", "base_link")

        port = self.get_parameter("port").get_parameter_value().string_value
        baud = self.get_parameter("baudrate").get_parameter_value().integer_value
        self.frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        rate = self.get_parameter("rate").get_parameter_value().double_value

        self.publish_tf = self.get_parameter("publish_tf").get_parameter_value().bool_value
        self.parent_frame = self.get_parameter("parent_frame").get_parameter_value().string_value

        self.get_logger().info(f"Opening {port} @ {baud} for BNO08x UART-SHTP")
        # Slightly larger timeout so the Adafruit driver can read full SHTP packets
        self.uart = serial.Serial(port, baudrate=baud, timeout=0.05)
        self.bno = BNO08X_UART(self.uart)

        # Enable game rotation vector + linear acceleration
        self.get_logger().info("Enabling BNO08x features...")
        self.bno.enable_feature(adafruit_bno08x.BNO_REPORT_GAME_ROTATION_VECTOR)
        self.bno.enable_feature(adafruit_bno08x.BNO_REPORT_LINEAR_ACCELERATION)
        self.get_logger().info("BNO08x features enabled.")

        # Publisher
        self.pub_imu = self.create_publisher(Imu, "imu/data", 10)

        # TF broadcaster
        self.tf_broadcaster = None
        if self.publish_tf:
            self.tf_broadcaster = TransformBroadcaster(self)
            self.get_logger().info(
                f"TF publishing enabled: {self.parent_frame} -> {self.frame_id}"
            )
        else:
            self.get_logger().info("TF publishing disabled (publish_tf=false)")

        # Timer
        period = 1.0 / rate
        self.timer = self.create_timer(period, self.timer_cb)

        self.get_logger().info("BNO08x SHTP IMU node started.")

    # --- helpers to quietly handle the noisy exceptions ---

    def _safe_read_quaternion(self):
        """Try to read game_quaternion, ignoring known noisy errors."""
        for _ in range(3):  # a couple of quick retries
            try:
                q = self.bno.game_quaternion
                return q
            except Exception as e:
                msg = str(e)
                if (
                    "Unhandled UART control SHTP protocol" in msg
                    or "index out of range" in msg
                ):
                    # These are known benign Adafruit internal issues; log at debug and retry/skip
                    self.get_logger().debug(f"game_quaternion soft error: {msg}")
                    return None
                else:
                    # Genuine unexpected error
                    self.get_logger().warn(f"Error reading game_quaternion: {msg}")
                    return None
        return None

    def _safe_read_accel(self):
        """Try to read linear_acceleration, ignoring known noisy errors."""
        try:
            accel = self.bno.linear_acceleration
            return accel
        except Exception as e:
            msg = str(e)
            if (
                "Unhandled UART control SHTP protocol" in msg
                or "index out of range" in msg
            ):
                self.get_logger().debug(f"linear_acceleration soft error: {msg}")
                return None
            else:
                self.get_logger().warn(f"Error reading linear_acceleration: {msg}")
                return None

    def timer_cb(self):
        q = self._safe_read_quaternion()
        if q is None:
            return

        qi, qj, qk, qr = q  # i, j, k, real

        accel = self._safe_read_accel()
        if accel is None:
            ax = ay = az = 0.0
        else:
            ax, ay, az = accel

        # Debug print similar to your script
        self.get_logger().debug(
            f"quat: I={qi:+.6f} J={qj:+.6f} K={qk:+.6f} R={qr:+.6f} | "
            f"a=({ax:+.3f}, {ay:+.3f}, {az:+.3f})"
        )

        now = self.get_clock().now().to_msg()

        # Fill IMU message
        msg = Imu()
        msg.header.stamp = now
        msg.header.frame_id = self.frame_id

        # Quaternion orientation (x, y, z, w)
        msg.orientation.x = qi
        msg.orientation.y = qj
        msg.orientation.z = qk
        msg.orientation.w = qr

        # No gyro from this feature → leave angular_velocity zero
        msg.angular_velocity.x = 0.0
        msg.angular_velocity.y = 0.0
        msg.angular_velocity.z = 0.0

        # Linear acceleration
        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az

        self.pub_imu.publish(msg)

        # Publish TF transform if enabled
        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.parent_frame   # e.g. "base_link"
            t.child_frame_id = self.frame_id        # e.g. "bno08x_link"

            # Assume IMU is at origin of child frame relative to parent
            t.transform.translation.x = 0.0
            t.transform.translation.y = 0.0
            t.transform.translation.z = 0.0

            # Orientation from quaternion
            t.transform.rotation.x = qi
            t.transform.rotation.y = qj
            t.transform.rotation.z = qk
            t.transform.rotation.w = qr

            self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = BNO08xImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
