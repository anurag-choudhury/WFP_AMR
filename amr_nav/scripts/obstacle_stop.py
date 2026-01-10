#!/usr/bin/env python3
import math
from dataclasses import dataclass
from typing import List, Tuple, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

import tf2_ros


# ----------------------------
# Helpers
# ----------------------------

def is_finite(x: float) -> bool:
    return not (math.isinf(x) or math.isnan(x))

def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))

def deg2rad(d: float) -> float:
    return d * math.pi / 180.0

def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)

def median(vals: List[float]) -> float:
    if not vals:
        return float('inf')
    s = sorted(vals)
    n = len(s)
    mid = n // 2
    return s[mid] if (n % 2 == 1) else 0.5 * (s[mid - 1] + s[mid])


@dataclass
class Sector:
    name: str
    start_deg: float
    end_deg: float


@dataclass
class ClearanceStats:
    min_clear: float = float('inf')
    med_clear: float = float('inf')
    valid: int = 0


# ----------------------------
# Rectangle footprint clearance in LiDAR frame
# ----------------------------

class RectFootprintClearance:
    """
    Computes distance from LiDAR origin to robot rectangle boundary along a ray,
    in the LiDAR frame. Uses TF base->lidar (tx, ty, yaw).
    Assumes base_link is at rectangle center.
    """
    def __init__(self, length_m: float, width_m: float):
        self.length = float(length_m)
        self.width = float(width_m)
        self.tx = 0.0
        self.ty = 0.0
        self.yaw = 0.0
        self.tf_ok = False

    def update_tf(self, tx: float, ty: float, yaw: float):
        self.tx = float(tx)
        self.ty = float(ty)
        self.yaw = float(yaw)
        self.tf_ok = True

    def _base_rect_corners(self, inflate: float) -> List[Tuple[float, float]]:
        hx = 0.5 * self.length + inflate
        hy = 0.5 * self.width + inflate
        return [(+hx, +hy), (-hx, +hy), (-hx, -hy), (+hx, -hy)]  # CCW

    def _to_lidar_frame(self, p_base: Tuple[float, float]) -> Tuple[float, float]:
        # p_lidar = R(-yaw) * (p_base - t)
        x, y = p_base
        x -= self.tx
        y -= self.ty
        cy = math.cos(-self.yaw)
        sy = math.sin(-self.yaw)
        return (cy * x - sy * y, sy * x + cy * y)

    @staticmethod
    def _ray_segment_intersection_t(
        dirx: float, diry: float,
        p1: Tuple[float, float], p2: Tuple[float, float]
    ) -> Optional[float]:
        x1, y1 = p1
        x2, y2 = p2
        sx = x2 - x1
        sy = y2 - y1
        denom = dirx * sy - diry * sx
        if abs(denom) < 1e-9:
            return None
        t = (x1 * sy - y1 * sx) / denom
        u = (x1 * diry - y1 * dirx) / denom
        if t >= 0.0 and 0.0 <= u <= 1.0:
            return t
        return None

    def distance_to_body_along_ray(self, angle_rad: float, inflate: float) -> float:
        if not self.tf_ok:
            return 0.0  # fallback: no subtraction

        corners_lidar = [self._to_lidar_frame(p) for p in self._base_rect_corners(inflate)]
        dirx, diry = math.cos(angle_rad), math.sin(angle_rad)

        best = None
        n = len(corners_lidar)
        for i in range(n):
            p1 = corners_lidar[i]
            p2 = corners_lidar[(i + 1) % n]
            t = self._ray_segment_intersection_t(dirx, diry, p1, p2)
            if t is not None and (best is None or t < best):
                best = t

        return best if best is not None else 0.0


# ----------------------------
# Footprint guard node (front + sides)
# ----------------------------

class FootprintGuard(Node):
    def __init__(self):
        super().__init__('footprint_guard')

        # Topics
        self.declare_parameter('scan_topic', '/filtered_scan')
        self.declare_parameter('cmd_in_topic', '/cmd_vel')
        self.declare_parameter('cmd_out_topic', '/cmd_vel_safe')

        # Frames
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('lidar_frame', 'laser')

        # Robot rectangle (meters)
        self.declare_parameter('robot_length', 0.65)
        self.declare_parameter('robot_width', 0.55)

        # Inflate footprint when subtracting (safety)
        self.declare_parameter('inflate', 0.02)

        # Ignore super-near returns (junk/self)
        self.declare_parameter('range_epsilon', 0.02)  # ignore ranges < (range_min + eps)

        # Sectors (deg, LiDAR frame)
        self.declare_parameter('front_sector_start_deg', -69.0)
        self.declare_parameter('front_sector_end_deg', +69.0)

        self.declare_parameter('left_sector_start_deg', 69.0)
        self.declare_parameter('left_sector_end_deg', 180.0)

        self.declare_parameter('right_sector_start_deg', -180.0)
        self.declare_parameter('right_sector_end_deg', -100.0)

        # FRONT behavior (meters of free clearance OUTSIDE footprint)
        self.declare_parameter('front_stop_clearance', 0.19)   # hard stop forward
        self.declare_parameter('front_slow_clearance', 0.45)   # start scaling forward speed

        # SIDE behavior (turn limiting)
        self.declare_parameter('side_stop_clearance', 0.03)    # hard stop turning
        self.declare_parameter('side_slow_clearance', 0.1)    # start scaling angular

        # Logging
        self.declare_parameter('log_hz', 5.0)

        # State
        self.front_stats = ClearanceStats()
        self.left_stats = ClearanceStats()
        self.right_stats = ClearanceStats()
        self.tf_ok = False

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Clearance model
        L = float(self.get_parameter('robot_length').value)
        W = float(self.get_parameter('robot_width').value)
        self.clearance_model = RectFootprintClearance(L, W)

        # QoS
        qos_scan = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )
        qos_cmd = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=400
        )

        # ROS I/O
        self.sub_scan = self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value, self.on_scan, qos_scan)
        self.sub_cmd = self.create_subscription(
            Twist, self.get_parameter('cmd_in_topic').value, self.on_cmd, qos_cmd)
        self.pub_cmd = self.create_publisher(
            Twist, self.get_parameter('cmd_out_topic').value, qos_cmd)

        # throttled log
        self._last_log_t = 0.0
        hz = float(self.get_parameter('log_hz').value)
        self._log_period = (1.0 / hz) if hz > 0.0 else 0.0

        self.get_logger().info("FootprintGuard started (front + sides).")

    def _maybe_log(self, msg: str):
        if self._log_period <= 0.0:
            return
        t = self.get_clock().now().nanoseconds / 1e9
        if (t - self._last_log_t) >= self._log_period:
            self._last_log_t = t
            self.get_logger().info(msg)

    def _update_tf(self):
        base_frame = str(self.get_parameter('base_frame').value)
        lidar_frame = str(self.get_parameter('lidar_frame').value)
        try:
            tf = self.tf_buffer.lookup_transform(base_frame, lidar_frame, rclpy.time.Time())
            tx = float(tf.transform.translation.x)
            ty = float(tf.transform.translation.y)
            q = tf.transform.rotation
            yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
            self.clearance_model.update_tf(tx, ty, yaw)
            self.tf_ok = True
        except Exception as e:
            self.tf_ok = False
            self._maybe_log(f"TF fail {base_frame}->{lidar_frame}: {e}")

    def _compute_sector_clearance(self, scan: LaserScan, sector: Sector) -> ClearanceStats:
        st = ClearanceStats()

        n = len(scan.ranges)
        if n == 0 or scan.angle_increment == 0.0:
            return st

        inflate = float(self.get_parameter('inflate').value)
        eps = float(self.get_parameter('range_epsilon').value)
        min_valid = float(scan.range_min) + eps

        start_rad = deg2rad(sector.start_deg)
        end_rad = deg2rad(sector.end_deg)

        i_start = int((start_rad - scan.angle_min) / scan.angle_increment)
        i_end = int((end_rad - scan.angle_min) / scan.angle_increment)
        if i_start > i_end:
            i_start, i_end = i_end, i_start

        i_start = max(0, min(i_start, n - 1))
        i_end = max(0, min(i_end, n - 1))

        clears: List[float] = []
        for i in range(i_start, i_end + 1):
            r = float(scan.ranges[i])
            if not is_finite(r):
                continue
            if r < min_valid:
                continue

            angle = float(scan.angle_min + i * scan.angle_increment)
            d_body = self.clearance_model.distance_to_body_along_ray(angle, inflate)
            c = r - d_body
            if c < 0.0:
                c = 0.0

            clears.append(c)
            if c < st.min_clear:
                st.min_clear = c

        st.valid = len(clears)
        st.med_clear = median(clears)
        return st

    def on_scan(self, scan: LaserScan):
        self._update_tf()

        front_sector = Sector(
            'front',
            float(self.get_parameter('front_sector_start_deg').value),
            float(self.get_parameter('front_sector_end_deg').value),
        )
        left_sector = Sector(
            'left',
            float(self.get_parameter('left_sector_start_deg').value),
            float(self.get_parameter('left_sector_end_deg').value),
        )
        right_sector = Sector(
            'right',
            float(self.get_parameter('right_sector_start_deg').value),
            float(self.get_parameter('right_sector_end_deg').value),
        )

        self.front_stats = self._compute_sector_clearance(scan, front_sector)
        self.left_stats = self._compute_sector_clearance(scan, left_sector)
        self.right_stats = self._compute_sector_clearance(scan, right_sector)

        # self._maybe_log(
        #     f"CLR | tf_ok={self.tf_ok} "
        #     f"F(min/med/n)={self.front_stats.min_clear:.3f}/{self.front_stats.med_clear:.3f}/{self.front_stats.valid} "
        #     f"L(min/med/n)={self.left_stats.min_clear:.3f}/{self.left_stats.med_clear:.3f}/{self.left_stats.valid} "
        #     f"R(min/med/n)={self.right_stats.min_clear:.3f}/{self.right_stats.med_clear:.3f}/{self.right_stats.valid}"
        # )

    def _scale_from_clearance(self, c: float, stop_c: float, slow_c: float) -> float:
        # scale in [0..1]
        if not is_finite(c):
            return 1.0
        if c <= stop_c:
            return 0.0
        if c >= slow_c:
            return 1.0
        return (c - stop_c) / (slow_c - stop_c)

    def on_cmd(self, cmd: Twist):
        out = Twist()
        out.linear.x = float(cmd.linear.x)
        out.angular.z = float(cmd.angular.z)

        # ----------------------------
        # FRONT: forward stop + scaling
        # ----------------------------
        f_stop = float(self.get_parameter('front_stop_clearance').value)
        f_slow = float(self.get_parameter('front_slow_clearance').value)

        if out.linear.x > 0.0:
            s = self._scale_from_clearance(self.front_stats.min_clear, f_stop, f_slow)
            if s <= 0.0:
                out.linear.x = 0.0
                self._maybe_log(
                    f"FWD STOP | Fmin={self.front_stats.min_clear:.3f} < {f_stop:.3f}"
                )
            else:
                out.linear.x *= s

        # ----------------------------
        # SIDES: turn limiting (footprint)
        # ----------------------------
        side_stop = float(self.get_parameter('side_stop_clearance').value)
        side_slow = float(self.get_parameter('side_slow_clearance').value)

        if out.angular.z > 0.0:  # turning left => check left
            s = self._scale_from_clearance(self.left_stats.min_clear, side_stop, side_slow)
            if s <= 0.0:
                out.angular.z = 0.0
                self._maybe_log(
                    f"TURN_L STOP | Lmin={self.left_stats.min_clear:.3f} < {side_stop:.3f}"
                )
            else:
                out.angular.z *= s

        if out.angular.z < 0.0:  # turning right => check right
            s = self._scale_from_clearance(self.right_stats.min_clear, side_stop, side_slow)
            if s <= 0.0:
                out.angular.z = 0.0
                self._maybe_log(
                    f"TURN_R STOP | Rmin={self.right_stats.min_clear:.3f} < {side_stop:.3f}"
                )
            else:
                out.angular.z *= s

        self.pub_cmd.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = FootprintGuard()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()



# #!/usr/bin/env python3

# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import LaserScan
# from geometry_msgs.msg import Twist
# from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
# import time


# class ObstacleStopNode(Node):
#     def __init__(self):
#         super().__init__('obstacle_stop_node')

#         qos = QoSProfile(depth=1000)
#         qos.reliability = QoSReliabilityPolicy.RELIABLE

#         self.lidar_sub = self.create_subscription(
#             LaserScan, '/filtered_scan', self.lidar_callback, qos)
#         self.cmd_vel_sub = self.create_subscription(
#             Twist, '/cmd_vel', self.cmd_vel_callback, qos)
#         self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel_safe', qos)

#         # base safe distances (meters)
#         self.base_safe_distances = {'front': 0.35, 'left': 0.30, 'right': 0.35}
#         self.obstacle_detected = {'front': False, 'left': False, 'right': False}

#         self.last_scan_time = time.time()
#         self.scan_timeout_sec = 0.5   # stop if no scan received
#         self.obstacle_latch_ms = 300  # 300 ms latch for obstacle

#         self.front_latch_time = 0.0
#         self.left_latch_time = 0.0
#         self.right_latch_time = 0.0

#     def angle_to_index(self, angle, msg):
#         """Convert angle in radians to index in ranges array."""
#         return int((angle - msg.angle_min) / msg.angle_increment)

#     def get_min_range(self, msg, start_deg, end_deg, min_threshold=0.0):
#         """Get minimum distance in a specific angle range."""
#         start_rad = start_deg * 3.14159 / 180.0
#         end_rad = end_deg * 3.14159 / 180.0
#         n = len(msg.ranges)

#         i_start = int((start_rad - msg.angle_min) / msg.angle_increment)
#         i_end = int((end_rad - msg.angle_min) / msg.angle_increment)

#         if i_start > i_end:
#             i_start, i_end = i_end, i_start

#         i_start = max(0, min(i_start, n - 1))
#         i_end = max(0, min(i_end, n - 1))

#         values = [
#             r for r in msg.ranges[i_start:i_end]
#             if r >= min_threshold and not (r == float('inf') or r != r)
#         ]
#         return min(values) if values else float('inf')

#     def lidar_callback(self, msg):
#         self.last_scan_time = time.time()

#         # minimum distance in regions
#         front_min = self.get_min_range(msg, -69, 69)
#         left_min = self.get_min_range(msg, 69, 180)
#         right_min = self.get_min_range(msg, -180, -100)

#         # update obstacle flags with latch
#         now = time.time()
#         # front: velocity-dependent safe distance (faster → stop earlier)
#         front_safe = self.base_safe_distances['front']   # extra margin
#         if front_min < front_safe:
#             if now - self.front_latch_time > 0.0:
#                 self.front_latch_time = now
#             self.obstacle_detected['front'] = True
#         elif now - self.front_latch_time > self.obstacle_latch_ms / 1000.0:
#             self.obstacle_detected['front'] = False

#         # left side
#         if left_min < self.base_safe_distances['left']:
#             if now - self.left_latch_time > 0.0:
#                 self.left_latch_time = now
#             self.obstacle_detected['left'] = True
#         elif now - self.left_latch_time > self.obstacle_latch_ms / 1000.0:
#             self.obstacle_detected['left'] = False

#         # right side
#         if right_min < self.base_safe_distances['right']:
#             if now - self.right_latch_time > 0.0:
#                 self.right_latch_time = now
#             self.obstacle_detected['right'] = True
#         elif now - self.right_latch_time > self.obstacle_latch_ms / 1000.0:
#             self.obstacle_detected['right'] = False

#         # log values for tuning
#         self.get_logger().info(
#             f"Front: {front_min:.2f}m ({self.obstacle_detected['front']}), "
#             f"Left: {left_min:.2f}m ({self.obstacle_detected['left']}), "
#             f"Right: {right_min:.2f}m ({self.obstacle_detected['right']})"
#         )

#     def cmd_vel_callback(self, msg):
#         safe_twist = Twist()
#         safe_twist.linear.x = msg.linear.x
#         safe_twist.angular.z = msg.angular.z

#         now = time.time()
#         # stop if scan timeout
#         if now - self.last_scan_time > self.scan_timeout_sec:
#             self.get_logger().warn("Laser scan timeout! Stopping robot.")
#             safe_twist.linear.x = 0.0
#             safe_twist.angular.z = 0.0

#         # forward safety
#         if msg.linear.x > 0.0 and self.obstacle_detected['front']:
#             self.get_logger().warn("Forward obstacle detected! Stopping forward motion.")
#             safe_twist.linear.x = 0.0

#         # rotation safety
#         if msg.angular.z > 0.0 and self.obstacle_detected['left']:
#             self.get_logger().warn("Left obstacle detected! Stopping CCW rotation.")
#             safe_twist.angular.z = 0.0
#         elif msg.angular.z < 0.0 and self.obstacle_detected['right']:
#             self.get_logger().warn("Right obstacle detected! Stopping CW rotation.")
#             safe_twist.angular.z = 0.0

#         # publish safe command
#         self.cmd_vel_pub.publish(safe_twist)


# def main(args=None):
#     rclpy.init(args=args)
#     node = ObstacleStopNode()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()


# if __name__ == '__main__':
#     main()




# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import LaserScan
# from geometry_msgs.msg import Twist
# from std_srvs.srv import Trigger


# class DirectionalSafetyNode(Node):
#     def __init__(self):
#         super().__init__('directional_safety_node')

#         self.lidar_subscriber = self.create_subscription(LaserScan, '/filtered_scan', self.lidar_callback, 20)
#         self.cmd_vel_subscriber = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 100)
#         self.cmd_vel_publisher = self.create_publisher(Twist, '/cmd_vel_safe', 200)

#         self.safe_distances = {'front': 0.25, 'left': 0.30, 'right': 0.35, 'back': 0.79}
#         # self.critical_distances = {
#         #     'front': 0.20,  # lidar is front-mounted → stop earlier in front
#         #     'left':  0.10,
#         #     'right': 0.10,
#         #     'back':  0.15   # blind zone, but keep a small safety margin
#         # }
#         self.obstacle_detected = {'front': False, 'left': False, 'right': False, 'back': False}
        
        
#     def angle_to_index(self, angle, msg):
#         """Convert angle in radians to index in ranges array."""
#         return int((angle - msg.angle_min) / msg.angle_increment)


#     def lidar_callback(self, msg):
#         ranges = msg.ranges
#         n = len(ranges)

#         def get_min_range(start_deg, end_deg, min_threshold=0.0):
#             start_rad = start_deg * 3.14159 / 180.0
#             end_rad   = end_deg * 3.14159 / 180.0
#             i_start = int((start_rad - msg.angle_min) / msg.angle_increment)
#             i_end   = int((end_rad   - msg.angle_min) / msg.angle_increment)

#             if i_start > i_end:
#                 i_start, i_end = i_end, i_start

#             i_start = max(0, min(i_start, n-1))
#             i_end   = max(0, min(i_end, n-1))

#             values = [
#                 r for r in ranges[i_start:i_end]
#                 if not (r == float('inf') or r != r) and r >= min_threshold
#             ]
#             return min(values) if values else float('inf')


#         front_min = get_min_range(-69, 69)                 # keep everything
#         left_min  = get_min_range(69, 180, min_threshold=0.14)
#         right_min = get_min_range(-180, -100, min_threshold=0.15)
#         back_min  = float('inf')


#         # Update obstacle flags
#         self.obstacle_detected['front'] = front_min < self.safe_distances['front']
#         self.obstacle_detected['left']  = left_min < self.safe_distances['left']
#         self.obstacle_detected['right'] = right_min < self.safe_distances['right']
#         self.obstacle_detected['back']  = False

#     def cmd_vel_callback(self, msg):
#         safe_twist = Twist()
#         safe_twist.linear.x = msg.linear.x
#         safe_twist.angular.z = msg.angular.z

#         # Forward / backward safety
#         if msg.linear.x > 0.0 and self.obstacle_detected['front']:
#             self.get_logger().warn("Stopping forward motion: obstacle ahead")
#             safe_twist.linear.x = 0.0
#         elif msg.linear.x < 0.0:
#             # With 270° lidar, we cannot see directly behind -> allow reverse with caution
#             # If you want to block it completely, uncomment below
#             # safe_twist.linear.x = 0.0
#             pass  

#         # Rotation safety
#         if msg.angular.z > 0.0 and self.obstacle_detected['left']:
#             self.get_logger().warn("Stopping left turn: obstacle on left")
#             safe_twist.angular.z = 0.0
#         elif msg.angular.z < 0.0 and self.obstacle_detected['right']:
#             self.get_logger().warn("Stopping right turn: obstacle on right")
#             safe_twist.angular.z = 0.0

#         # Publish adjusted velocity
#         self.cmd_vel_publisher.publish(safe_twist)




# def main(args=None):
#     rclpy.init(args=args)
#     node = DirectionalSafetyNode()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()
