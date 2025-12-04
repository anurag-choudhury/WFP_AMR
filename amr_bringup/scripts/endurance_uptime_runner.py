#!/usr/bin/env python3
import rclpy, yaml, math, time, csv, os, psutil
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient
from builtin_interfaces.msg import Time
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from robotnik_battery_msgs.msg import BatteryStatus   # ✅ correct message type


def q_from_yaw(y):
    """Convert yaw (radians) to quaternion (z, w)."""
    return math.sin(y / 2.0), math.cos(y / 2.0)


# --------------------------------------------------------------------
class EnduranceLogger(Node):
    def __init__(self, yaml_path, log_path='amr_uptime_log.csv'):
        super().__init__('amr_endurance_logger')

        # Load waypoints ------------------------------------------------
        with open(yaml_path, 'r') as f:
            self.poses = yaml.safe_load(f)['poses']

        # Action client for Nav2 FollowWaypoints
        self.cli = ActionClient(self, FollowWaypoints, '/follow_waypoints')
        self.cli.wait_for_server()

        # Battery subscription ------------------------------------------
        self.battery_data = None
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)
        self.create_subscription(
            BatteryStatus,
            '/robot/battery_estimator/data',
            self.on_battery,
            qos_profile)

        # Logging setup -------------------------------------------------
        self.log_path = log_path
        self.start_time = time.time()
        self.total_loops = 0
        self.snapshot_period_s = 60.0  # log every 60 s
        self.health_interval = 60.0
        self.last_snapshot_time = time.time()
        self.last_health_time = time.time()

        header = [
            'timestamp', 'loop', 'waypoint_index', 'event', 'x', 'y', 'yaw',
            'duration_s', 'status', 'uptime_min',
            'cpu_%', 'mem_%', 'temp_C',
            'battery_level_%', 'voltage_V', 'current_A',
            'is_charging', 'time_remaining', 'time_charging'
        ]
        if not os.path.exists(log_path):
            with open(log_path, 'w', newline='') as f:
                csv.writer(f).writerow(header)

        self.get_logger().info(f"✅ AMR Endurance Logger initialized")
        self.get_logger().info(f"Loaded {len(self.poses)} waypoints from {yaml_path}")
        self.get_logger().info(f"Logging to: {os.path.abspath(log_path)}")
        self.get_logger().info(f"Snapshot + Health log every {self.snapshot_period_s}s")

    # -----------------------------------------------------------------
    def on_battery(self, msg: BatteryStatus):
        """Battery callback."""
        self.battery_data = msg

    def get_battery_info(self):
        """Extract attributes from robotnik_battery_msgs/BatteryStatus."""
        if not self.battery_data:
            return None, None, None, None, None, None
        try:
            return (
                round(self.battery_data.level, 2),
                round(self.battery_data.voltage, 2),
                round(self.battery_data.current, 2),
                bool(self.battery_data.is_charging),
                getattr(self.battery_data, 'time_remaining', 0.0),
                getattr(self.battery_data, 'time_charging', 0.0)
            )
        except Exception:
            return None, None, None, None, None, None

    # -----------------------------------------------------------------
    def get_health(self):
        """System CPU, memory, temperature info."""
        cpu = psutil.cpu_percent()
        mem = psutil.virtual_memory().percent
        temp = None
        try:
            temps = psutil.sensors_temperatures()
            if temps:
                for _, entries in temps.items():
                    temp = entries[0].current
                    break
        except Exception:
            pass
        return cpu, mem, temp

    # -----------------------------------------------------------------
    def log_event(self, waypoint_idx, event, pose=None, duration=None, status="OK"):
        """Write a new CSV log entry."""
        ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        uptime = (time.time() - self.start_time) / 60.0
        cpu, mem, temp = self.get_health()
        batt_lvl, volt, curr, charging, t_rem, t_chg = self.get_battery_info()
        x, y, yaw = (pose['x'], pose['y'], pose['yaw']) if pose else (None, None, None)
        row = [
            ts, self.total_loops, waypoint_idx, event, x, y, yaw,
            f"{duration:.2f}" if duration else "", status, f"{uptime:.2f}",
            cpu, mem, f"{temp:.1f}" if temp else "",
            batt_lvl, volt, curr, charging, t_rem, t_chg
        ]
        with open(self.log_path, 'a', newline='') as f:
            csv.writer(f).writerow(row)

        # Only print for key events to avoid flooding
        if event in ("MinuteSnapshot", "LoopComplete", "HealthSnapshot"):
            self.get_logger().info(
                f"[Loop {self.total_loops}] {event} | Batt:{batt_lvl}% {volt}V "
                f"CPU:{cpu}% MEM:{mem}% Uptime:{uptime:.1f}m Charging:{charging}"
            )

    # -----------------------------------------------------------------
    def check_snapshot_and_health(self):
        """Ensure exactly one log every snapshot_period_s seconds."""
        now = time.time()
        if now - self.last_snapshot_time >= self.snapshot_period_s:
            self.last_snapshot_time = now
            self.log_event(-1, "MinuteSnapshot")

        if now - self.last_health_time >= self.health_interval:
            self.last_health_time = now
            self.log_event(-1, "HealthSnapshot")

    # -----------------------------------------------------------------
    def feedback_cb(self, fb_msg):
        """Log once per reached waypoint."""
        idx = fb_msg.feedback.current_waypoint
        if not hasattr(self, "_last_wp") or idx != self._last_wp:
            self._last_wp = idx
            if 0 <= idx < len(self.poses):
                pose = self.poses[idx]
                self.log_event(idx, "ReachedWaypoint", pose)

    # -----------------------------------------------------------------
    def build_goal(self):
        """Build FollowWaypoints goal from YAML waypoints."""
        goal = FollowWaypoints.Goal()
        for p in self.poses:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = Time()
            ps.pose.position.x, ps.pose.position.y = p['x'], p['y']
            z, w = q_from_yaw(p['yaw'])
            ps.pose.orientation.z, ps.pose.orientation.w = z, w
            goal.poses.append(ps)
        return goal

    # -----------------------------------------------------------------
    def run_until_power_loss(self):
        """Run waypoint loops indefinitely and log every minute."""
        while rclpy.ok():
            self.total_loops += 1
            loop_start = time.time()
            self.get_logger().info(f"===== Starting LOOP {self.total_loops} =====")
            goal = self.build_goal()

# Send goal and wait for acceptance
            send_future = self.cli.send_goal_async(goal, feedback_callback=self.feedback_cb)
            while rclpy.ok() and not send_future.done():
                rclpy.spin_once(self, timeout_sec=0.1)
                self.check_snapshot_and_health()

            goal_handle = send_future.result()
            if not goal_handle or not goal_handle.accepted:
                self.log_event(-1, "GoalRejected", status="FAIL")
                time.sleep(5.0)
                continue  # try the next loop

            # Wait for the action result
            result_future = goal_handle.get_result_async()
            while rclpy.ok() and not result_future.done():
                rclpy.spin_once(self, timeout_sec=0.5)
                self.check_snapshot_and_health()

            # Unwrap result safely
            res_wrap = result_future.result()
            loop_time = time.time() - loop_start

            if res_wrap is None or not hasattr(res_wrap, 'result'):
                self.log_event(-1, "LoopComplete", duration=loop_time, status="Exception:NoResult")
                self.get_logger().error("⚠️ FollowWaypoints returned no result.")
                continue

            res = res_wrap.result

            # Cross-distro failed list: prefer 'failed_indices', fall back to 'missed_waypoints'
            failed = getattr(res, "failed_indices", None)
            if failed is None:
                failed = getattr(res, "missed_waypoints", [])
            if failed is None:
                failed = []

            # Derive successes from full list
            all_idx = list(range(len(self.poses)))
            succeeded = [i for i in all_idx if i not in failed]

            # Log explicit per-waypoint outcomes (from the RESULT, not feedback)
            for i in succeeded:
                self.log_event(i, "WaypointSucceeded", self.poses[i])
            for i in failed:
                self.log_event(i, "WaypointFailed", self.poses[i], status="FAIL")

            # Loop summary (you still begin the next loop regardless of failures)
            if failed:
                self.log_event(-1, "LoopComplete", duration=loop_time, status=f"Failed:{failed}")
            else:
                self.log_event(-1, "LoopComplete", duration=loop_time, status="OK")

            self.get_logger().info(f"Loop {self.total_loops} done in {loop_time:.1f}s")
            time.sleep(2.0)



# --------------------------------------------------------------------
def main():
    import sys
    rclpy.init()

    pkg_share = get_package_share_directory('amr_bringup')
    default_yaml_path = os.path.join(pkg_share, 'scripts', 'waypoints.yaml')

    yaml_path = sys.argv[1] if len(sys.argv) > 1 else default_yaml_path
    log_path  = sys.argv[2] if len(sys.argv) > 2 else 'amr_uptime_log.csv'
    snap      = float(sys.argv[3]) if len(sys.argv) > 3 else 60.0

    node = EnduranceLogger(yaml_path, log_path)
    node.snapshot_period_s = snap
    node.health_interval = snap
    node.last_snapshot_time = time.time()
    node.last_health_time = time.time()

    try:
        node.run_until_power_loss()
    except KeyboardInterrupt:
        node.get_logger().info("Manual stop.")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
