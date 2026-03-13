#!/usr/bin/env python3
import rclpy
import yaml
import math
import time
import csv
import os
import psutil
import requests

from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger
from std_msgs.msg import String
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from robotnik_battery_msgs.msg import BatteryStatus


def quat_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class MissionExecutor(Node):
    def __init__(self, yaml_path: str, log_path: str = "amr_mission_log.csv"):
        super().__init__("amr_mission_executor")

        # ---------- Load waypoints ----------
        with open(yaml_path, "r") as f:
            self.poses = yaml.safe_load(f)["poses"]

        # ---------- Nav2 ----------
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.nav_client.wait_for_server()

        # ---------- Rod services ----------
        self.extend_cli = self.create_client(Trigger, "/rod/extend")
        self.retract_cli = self.create_client(Trigger, "/rod/retract")

        # ---------- Rod state topic ----------
        self.rod_seq_active = None  # int 0/1
        self.rod_mode = "None"
        self.rod_state_raw = ""
        self.create_subscription(String, "/rod/state", self.on_rod_state, 10)

        # ---------- Battery subscription ----------
        self.battery_data = None
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(
            BatteryStatus,
            "/robot/battery_estimator/data",
            self.on_battery,
            qos_profile,
        )

        # ---------- Logging ----------
        self.log_path = log_path
        self.start_time = time.time()

        self.snapshot_period_s = 60.0
        self.health_interval_s = 60.0
        self.last_snapshot_time = time.time()
        self.last_health_time = time.time()

        header = [
            "timestamp",
            "waypoint_index",
            "event",
            "x",
            "y",
            "yaw",
            "duration_s",
            "status",
            "uptime_min",
            "cpu_%",
            "mem_%",
            "temp_C",
            "battery_level_%",
            "voltage_V",
            "current_A",
            "is_charging",
            "time_remaining",
            "time_charging",
        ]
        if not os.path.exists(self.log_path):
            with open(self.log_path, "w", newline="") as f:
                csv.writer(f).writerow(header)

        self.get_logger().info(f"✅ Loaded {len(self.poses)} waypoints")
        self.get_logger().info(f"📄 Logging to {os.path.abspath(self.log_path)}")

        # ---------- API: POST MAP ONCE ----------
        self.post_waypoints_to_server()

    # =========================================================
    # Rod state parsing
    # =========================================================
    def on_rod_state(self, msg: String):
        # "HOMING:0|HOMED:1|LEP:0|REP:-1|SEQ:0|MODE:None"
        self.rod_state_raw = msg.data
        try:
            parts = {}
            for kv in msg.data.split("|"):
                if ":" in kv:
                    k, v = kv.split(":", 1)
                    parts[k] = v
            self.rod_seq_active = int(parts.get("SEQ", "0"))
            self.rod_mode = parts.get("MODE", "None")
        except Exception:
            pass

    def _spin_step(self, dt=0.1):
        rclpy.spin_once(self, timeout_sec=dt)
        self.check_snapshot_and_health()

    def wait_for_rod_state_msg(self, timeout_s: float = 2.0) -> bool:
        t0 = time.time()
        while rclpy.ok() and (time.time() - t0) < timeout_s:
            if self.rod_seq_active is not None:
                return True
            self._spin_step(0.1)
        return False

    def wait_rod_busy(self, timeout_s: float = 5.0) -> bool:
        """
        Wait until SEQ becomes 1 (sequence actually started).
        This fixes the race condition where SEQ is still 0 right after service call.
        """
        if not self.wait_for_rod_state_msg(2.0):
            self.get_logger().warn("⚠️ No /rod/state received yet")
        t0 = time.time()
        while rclpy.ok() and (time.time() - t0) < timeout_s:
            if self.rod_seq_active == 1:
                return True
            self._spin_step(0.1)
        return False

    def wait_rod_idle(self, timeout_s: float = 180.0) -> bool:
        """
        Wait until SEQ becomes 0 (sequence finished).
        """
        if not self.wait_for_rod_state_msg(2.0):
            self.get_logger().warn("⚠️ No /rod/state received yet")

        t0 = time.time()
        while rclpy.ok() and (time.time() - t0) < timeout_s:
            if self.rod_seq_active == 0:
                return True
            self._spin_step(0.1)

        self.get_logger().error(f"❌ wait_rod_idle timeout. Last /rod/state: {self.rod_state_raw}")
        return False

    def start_and_wait_rod(self, action_name: str, client, timeout_s: float = 180.0) -> bool:
        """
        1) Ensure idle before starting
        2) Call service (extend/retract)
        3) Wait for SEQ=1 (busy)  [race fix]
        4) Wait for SEQ=0 (idle)  [true completion]
        """
        # Ensure idle first
        if self.rod_seq_active == 1:
            self.get_logger().warn("⚠️ Rod busy; waiting for idle BEFORE starting...")
            if not self.wait_rod_idle(timeout_s=timeout_s):
                return False

        ok = self.call_service(client, action_name)
        if not ok:
            # If it failed due to "Sequence already running", wait idle and retry once
            self.get_logger().warn(f"⚠️ {action_name} failed; waiting idle and retrying once...")
            if not self.wait_rod_idle(timeout_s=timeout_s):
                return False
            ok = self.call_service(client, action_name)
            if not ok:
                return False

        # Wait until it actually starts (SEQ=1). If it never becomes busy, treat as failure.
        if not self.wait_rod_busy(timeout_s=5.0):
            self.get_logger().error(
                f"❌ {action_name}: never saw SEQ:1 (busy). Last /rod/state: {self.rod_state_raw}"
            )
            return False

        # Now wait until it finishes (SEQ=0)
        return self.wait_rod_idle(timeout_s=timeout_s)

    # =========================================================
    # Battery / Health
    # =========================================================
    def on_battery(self, msg: BatteryStatus):
        self.battery_data = msg

    def get_battery_info(self):
        if not self.battery_data:
            return None, None, None, None, None, None
        return (
            round(self.battery_data.level, 2),
            round(self.battery_data.voltage, 2),
            round(self.battery_data.current, 2),
            bool(self.battery_data.is_charging),
            getattr(self.battery_data, "time_remaining", 0.0),
            getattr(self.battery_data, "time_charging", 0.0),
        )

    def get_health(self):
        cpu = psutil.cpu_percent()
        mem = psutil.virtual_memory().percent
        temp = None
        try:
            temps = psutil.sensors_temperatures()
            for _, entries in temps.items():
                if entries:
                    temp = entries[0].current
                    break
        except Exception:
            pass
        return cpu, mem, temp

    # =========================================================
    # Logging
    # =========================================================
    def log_event(self, waypoint_idx: int, event: str, pose=None, duration=None, status="OK"):
        ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        uptime_min = (time.time() - self.start_time) / 60.0
        cpu, mem, temp = self.get_health()
        batt_lvl, volt, curr, charging, t_rem, t_chg = self.get_battery_info()

        x, y, yaw = (pose["x"], pose["y"], pose["yaw"]) if pose else (None, None, None)

        row = [
            ts,
            waypoint_idx,
            event,
            x,
            y,
            yaw,
            f"{duration:.2f}" if duration is not None else "",
            status,
            f"{uptime_min:.2f}",
            cpu,
            mem,
            f"{temp:.1f}" if temp is not None else "",
            batt_lvl,
            volt,
            curr,
            charging,
            t_rem,
            t_chg,
        ]
        with open(self.log_path, "a", newline="") as f:
            csv.writer(f).writerow(row)

    def check_snapshot_and_health(self):
        now = time.time()
        if now - self.last_snapshot_time >= self.snapshot_period_s:
            self.last_snapshot_time = now
            self.log_event(-1, "MinuteSnapshot")

        if now - self.last_health_time >= self.health_interval_s:
            self.last_health_time = now
            self.log_event(-1, "HealthSnapshot")

    # =========================================================
    # API calls (same structure as your EnduranceLogger)
    # =========================================================
    def post_waypoints_to_server(self):
        url = "https://amr.wfp-smartwarehouse.in/api/api/map"
        payload = []

        for idx, p in enumerate(self.poses, start=1):
            payload.append(
                {"id": idx, "name": f"Location {idx}", "coordinates": {"x": p["x"], "y": p["y"]}}
            )

        if payload:
            payload.append(payload[0])

        try:
            r = requests.post(url, json=payload, timeout=5)
            self.get_logger().info(f"📡 Map POST → {r.status_code}")
        except Exception as e:
            self.get_logger().error(f"❌ Map POST failed: {e}")

    def send_current_location(self, waypoint_idx: int):
        location_id = waypoint_idx + 1
        url = f"https://amr.wfp-smartwarehouse.in/api/currentLocation?location={location_id}"

        try:
            r = requests.get(url, timeout=3)
            self.get_logger().info(f"📍 CurrentLocation={location_id} → {r.status_code}")
        except Exception as e:
            self.get_logger().error(f"❌ Location GET failed: {e}")

    # =========================================================
    # Rod service call helper (only waits for service response)
    # =========================================================
    def call_service(self, client, name: str) -> bool:
        if not client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error(f"❌ {name} service unavailable")
            return False

        req = Trigger.Request()
        future = client.call_async(req)

        while rclpy.ok() and not future.done():
            self._spin_step(0.1)

        resp = future.result()
        if not resp:
            self.get_logger().error(f"❌ {name} service call failed (no response)")
            return False

        if not resp.success:
            self.get_logger().error(f"❌ {name} failed: {resp.message}")
            return False

        self.get_logger().info(f"✅ {name} OK: {resp.message}")
        return True

    # =========================================================
    # Navigation
    # =========================================================
    def navigate_to(self, idx: int, wp) -> bool:
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = self.get_clock().now().to_msg()

        ps.pose.position.x = wp["x"]
        ps.pose.position.y = wp["y"]

        q = quat_from_yaw(wp["yaw"])
        ps.pose.orientation.x = q[0]
        ps.pose.orientation.y = q[1]
        ps.pose.orientation.z = q[2]
        ps.pose.orientation.w = q[3]

        goal.pose = ps

        self.get_logger().info(f"🚗 Navigating to WP {idx+1}/{len(self.poses)}")
        send_future = self.nav_client.send_goal_async(goal)

        while rclpy.ok() and not send_future.done():
            self._spin_step(0.1)

        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error("❌ Navigation goal rejected")
            return False

        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            self._spin_step(0.2)

        result = result_future.result()
        status = getattr(result, "status", None)
        if status is not None and int(status) != 4:  # SUCCEEDED
            self.get_logger().error(f"❌ Navigation failed (status={status})")
            return False

        self.get_logger().info("✅ Navigation succeeded")
        return True

    # =========================================================
    # Sensor placeholder
    # =========================================================
    def collect_sensor_data(self):
        self.get_logger().info("📡 Collecting sensor data...")
        t0 = time.time()
        while rclpy.ok() and (time.time() - t0) < 1.0:
            self._spin_step(0.1)

    # =========================================================
    # Main mission
    # =========================================================
    def run_until_power_loss(self):
        loop_count = 0

        # Make sure rod state is being received at least once
        if not self.wait_for_rod_state_msg(timeout_s=3.0):
            self.get_logger().warn("⚠️ No /rod/state received yet (continuing anyway)")

        while rclpy.ok():
            loop_count += 1
            self.get_logger().info(f"===== MISSION LOOP {loop_count} START =====")

            for idx, wp in enumerate(self.poses):
                wp_start = time.time()

                # 1) Navigate
                if not self.navigate_to(idx, wp):
                    self.get_logger().error("⚠️ Navigation failed, skipping waypoint")
                    continue

               

                # try:
                #     # 3) Sensor
                #     self.collect_sensor_data()

                #     # 4) API
                #     self.send_current_location(idx)
                #      # 2) Extend (BLOCKING)
                #     self.get_logger().info("⬆️ Extending rod (blocking)")
                #     if not self.start_and_wait_rod("extend", self.extend_cli, timeout_s=180.0):
                #         self.get_logger().error("❌ Extend failed; attempting retract and skipping WP")
                #         self.get_logger().info("⬇️ Retracting rod (blocking, always)")
                #         self.start_and_wait_rod("retract", self.retract_cli, timeout_s=180.0)
                #         continue

                # finally:
                #     # 5) Retract (BLOCKING ALWAYS)
                #     self.get_logger().info("⬇️ Retracting rod (blocking, always)")
                #     self.start_and_wait_rod("retract", self.retract_cli, timeout_s=180.0)

                wp_time = time.time() - wp_start
                self.get_logger().info(f"✅ WP {idx+1}/{len(self.poses)} done in {wp_time:.1f}s\n")

            self.get_logger().info(f"===== MISSION LOOP {loop_count} DONE =====\n")
            time.sleep(2.0)



def main():
    import sys

    rclpy.init()

    pkg_share = get_package_share_directory("amr_bringup")
    default_yaml = os.path.join(pkg_share, "scripts", "waypoints.yaml")

    yaml_path = sys.argv[1] if len(sys.argv) > 1 else default_yaml
    log_path = sys.argv[2] if len(sys.argv) > 2 else "amr_mission_log.csv"

    node = MissionExecutor(yaml_path, log_path)

    try:
        node.run_until_power_loss()
    except KeyboardInterrupt:
        node.get_logger().info("🛑 Stopped by user")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
