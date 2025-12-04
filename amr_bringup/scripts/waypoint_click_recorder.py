#!/usr/bin/env python3
import rclpy, yaml, math, os
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from ament_index_python.packages import get_package_share_directory

def yaw_from_quaternion(qz, qw):
    """Compute yaw (in radians) from quaternion z,w (2D planar)."""
    return math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)

class GoalRecorder(Node):
    def __init__(self, outpath):
        super().__init__('goal_click_recorder')
        self.outpath = outpath

        # Subscribe to RViz's 2D Nav Goal topic
        self.sub_goal = self.create_subscription(
            PoseStamped, '/goal_pose', self.on_goal, 10)

        self.get_logger().info(f"Listening to /goal_pose — writing to: {self.outpath}")

    # ---------------------------------------------------------
    def on_goal(self, msg: PoseStamped):
        """Triggered when a 2D Nav Goal is clicked in RViz."""
        x = round(msg.pose.position.x, 3)
        y = round(msg.pose.position.y, 3)
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        yaw = round(yaw_from_quaternion(qz, qw), 3)

        entry = {'x': x, 'y': y, 'yaw': yaw}
        self.append_yaml(entry)
        self.get_logger().info(f"Added waypoint: {entry}")

    # ---------------------------------------------------------
    def append_yaml(self, entry):
        """Append new waypoint to YAML file."""
        data = {'poses': []}
        if os.path.exists(self.outpath):
            try:
                with open(self.outpath, 'r') as f:
                    data = yaml.safe_load(f) or {'poses': []}
            except Exception:
                data = {'poses': []}

        data.setdefault('poses', []).append(entry)

        os.makedirs(os.path.dirname(self.outpath), exist_ok=True)

        with open(self.outpath, 'w') as f:
            yaml.safe_dump(data, f, sort_keys=False)

# -------------------------------------------------------------
def main():
    import sys
    rclpy.init()

    pkg_share = get_package_share_directory('amr_bringup')
    default_path = os.path.join(pkg_share, 'scripts', 'waypoints.yaml')

    out_path = sys.argv[1] if len(sys.argv) > 1 else default_path

    node = GoalRecorder(out_path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Waypoint recording stopped by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

# -------------------------------------------------------------
if __name__ == '__main__':
    main()
