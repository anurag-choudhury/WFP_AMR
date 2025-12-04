#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger


class DirectionalSafetyNode(Node):
    def __init__(self):
        super().__init__('directional_safety_node')

        self.lidar_subscriber = self.create_subscription(LaserScan, '/filtered_scan', self.lidar_callback, 20)
        self.cmd_vel_subscriber = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 100)
        self.cmd_vel_publisher = self.create_publisher(Twist, '/cmd_vel_safe', 100)

        self.safe_distances = {'front': 0.3, 'left': 0.30, 'right': 0.35, 'back': 0.79}
        # self.critical_distances = {
        #     'front': 0.20,  # lidar is front-mounted → stop earlier in front
        #     'left':  0.10,
        #     'right': 0.10,
        #     'back':  0.15   # blind zone, but keep a small safety margin
        # }
        self.obstacle_detected = {'front': False, 'left': False, 'right': False, 'back': False}
        
        
    def angle_to_index(self, angle, msg):
        """Convert angle in radians to index in ranges array."""
        return int((angle - msg.angle_min) / msg.angle_increment)


    def lidar_callback(self, msg):
        ranges = msg.ranges
        n = len(ranges)

        def get_min_range(start_deg, end_deg, min_threshold=0.0):
            start_rad = start_deg * 3.14159 / 180.0
            end_rad   = end_deg * 3.14159 / 180.0
            i_start = int((start_rad - msg.angle_min) / msg.angle_increment)
            i_end   = int((end_rad   - msg.angle_min) / msg.angle_increment)

            if i_start > i_end:
                i_start, i_end = i_end, i_start

            i_start = max(0, min(i_start, n-1))
            i_end   = max(0, min(i_end, n-1))

            values = [
                r for r in ranges[i_start:i_end]
                if not (r == float('inf') or r != r) and r >= min_threshold
            ]
            return min(values) if values else float('inf')


        front_min = get_min_range(-69, 69)                 # keep everything
        left_min  = get_min_range(69, 180, min_threshold=0.14)
        right_min = get_min_range(-180, -100, min_threshold=0.15)
        back_min  = float('inf')


        # Update obstacle flags
        self.obstacle_detected['front'] = front_min < self.safe_distances['front']
        self.obstacle_detected['left']  = left_min < self.safe_distances['left']
        self.obstacle_detected['right'] = right_min < self.safe_distances['right']
        self.obstacle_detected['back']  = False

    def cmd_vel_callback(self, msg):
        safe_twist = Twist()
        safe_twist.linear.x = msg.linear.x
        safe_twist.angular.z = msg.angular.z

        # Forward / backward safety
        if msg.linear.x > 0.0 and self.obstacle_detected['front']:
            self.get_logger().warn("Stopping forward motion: obstacle ahead")
            safe_twist.linear.x = 0.0
        elif msg.linear.x < 0.0:
            # With 270° lidar, we cannot see directly behind -> allow reverse with caution
            # If you want to block it completely, uncomment below
            # safe_twist.linear.x = 0.0
            pass  

        # Rotation safety
        if msg.angular.z > 0.0 and self.obstacle_detected['left']:
            self.get_logger().warn("Stopping left turn: obstacle on left")
            safe_twist.angular.z = 0.0
        elif msg.angular.z < 0.0 and self.obstacle_detected['right']:
            self.get_logger().warn("Stopping right turn: obstacle on right")
            safe_twist.angular.z = 0.0

        # Publish adjusted velocity
        self.cmd_vel_publisher.publish(safe_twist)




def main(args=None):
    rclpy.init(args=args)
    node = DirectionalSafetyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
