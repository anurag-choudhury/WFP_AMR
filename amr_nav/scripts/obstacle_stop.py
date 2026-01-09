#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rclpy.time import Time

class DirectionalSafetyNode(Node):
    def __init__(self):
        super().__init__('directional_safety_node')

        # Subscribers & Publisher
        self.lidar_subscriber = self.create_subscription(
            LaserScan, '/filtered_scan', self.lidar_callback, 10)
        self.cmd_vel_subscriber = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 500)
        self.cmd_vel_publisher = self.create_publisher(Twist, '/cmd_vel_safe', 500)

        # Base safe distances (meters)
        self.base_safe_distances = {'front': 0.25, 'left': 0.30, 'right': 0.35, 'back': 0.79}

        # Obstacle detection flags
        self.obstacle_detected = {'front': False, 'left': False, 'right': False, 'back': False}

        # Latch timers
        self.latch_duration = 0.3  # 300 ms
        self.latch_time = {'front': None, 'left': None, 'right': None}

        # Scan timeout
        self.last_scan_time = self.get_clock().now()
        self.scan_timeout_sec = 0.5  # stop if no scan received within 0.5s

        # Store last speed for velocity-dependent front distance
        self.last_linear_speed = 0.0

        self.get_logger().info("Directional Safety Node initialized")

    def angle_to_index(self, angle, msg):
        """Convert angle (rad) to ranges index."""
        return int((angle - msg.angle_min) / msg.angle_increment)

    def get_min_range(self, msg, start_deg, end_deg, min_threshold=0.0):
        """Return minimum range in degrees sector."""
        ranges = msg.ranges
        n = len(ranges)
        start_rad = start_deg * 3.14159 / 180.0
        end_rad   = end_deg * 3.14159 / 180.0
        i_start = int((start_rad - msg.angle_min) / msg.angle_increment)
        i_end   = int((end_rad - msg.angle_min) / msg.angle_increment)

        if i_start > i_end:
            i_start, i_end = i_end, i_start

        i_start = max(0, min(i_start, n-1))
        i_end   = max(0, min(i_end, n-1))

        values = [r for r in ranges[i_start:i_end] if not (r == float('inf') or r != r) and r >= min_threshold]
        return min(values) if values else float('inf')

    def lidar_callback(self, msg):
        now = self.get_clock().now()
        self.last_scan_time = now

        # Front, left, right angles (degrees)
        front_min = self.get_min_range(msg, -69, 69)
        left_min = self.get_min_range(msg, 69, 180)
        right_min = self.get_min_range(msg, -180, -100)

        # Velocity-dependent front safe distance
        k = 0.5  # tune scaling factor
        front_safe = self.base_safe_distances['front'] + k * abs(self.last_linear_speed)

        # Obstacle detection with latch
        for region, min_dist, safe_dist in [('front', front_min, front_safe),
                                            ('left', left_min, self.base_safe_distances['left']),
                                            ('right', right_min, self.base_safe_distances['right'])]:
            if min_dist < safe_dist:
                if self.latch_time[region] is None:
                    self.latch_time[region] = now
                elif (now - self.latch_time[region]).nanoseconds / 1e9 >= self.latch_duration:
                    self.obstacle_detected[region] = True
            else:
                self.latch_time[region] = None
                self.obstacle_detected[region] = False

        # Log for tuning
        self.get_logger().info(
            f"Front: {front_min:.2f} (safe {front_safe:.2f}) | "
            f"Left: {left_min:.2f} | Right: {right_min:.2f} | "
            f"Obstacle Flags: {self.obstacle_detected}"
        )

    def cmd_vel_callback(self, msg):
        self.last_linear_speed = msg.linear.x
        safe_twist = Twist()
        safe_twist.linear.x = msg.linear.x
        safe_twist.angular.z = msg.angular.z

        now = self.get_clock().now()
        # Emergency stop if scan timeout
        if (now - self.last_scan_time).nanoseconds / 1e9 > self.scan_timeout_sec:
            self.get_logger().warn("Scan timeout! Stopping AMR immediately.")
            safe_twist.linear.x = 0.0
            safe_twist.angular.z = 0.0

        # Forward safety
        if msg.linear.x > 0.0 and self.obstacle_detected['front']:
            self.get_logger().warn("Stopping forward motion: obstacle ahead")
            safe_twist.linear.x = 0.0

        # Rotation safety
        if msg.angular.z > 0.0 and self.obstacle_detected['left']:
            self.get_logger().warn("Stopping left turn: obstacle on left")
            safe_twist.angular.z = 0.0
        elif msg.angular.z < 0.0 and self.obstacle_detected['right']:
            self.get_logger().warn("Stopping right turn: obstacle on right")
            safe_twist.angular.z = 0.0

        self.cmd_vel_publisher.publish(safe_twist)

def main(args=None):
    rclpy.init(args=args)
    node = DirectionalSafetyNode()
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
        # front_min = self.get_min_range(msg, -69, 69)
        # left_min = self.get_min_range(msg, 69, 180)
        # right_min = self.get_min_range(msg, -180, -100)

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
