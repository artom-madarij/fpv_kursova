import rclpy.time
from typing import TYPE_CHECKING
from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_target_node import FlightTargetNode


class TargetWaitingForSystemHandler(FlightStateHandler):
    def __init__(self):
        self.started_at = None

    def handle(self, node: "FlightTargetNode") -> None:
        now = node.now()
        if self.started_at is None:
            self.started_at = now

        ardupilot_ok = node.status is not None and node.services_ready()
        odom_ok = node.odometry is not None
        scan_ok = True
        tf_ok = True
        if node.require_scan_tf:
            scan_ok = node.scan is not None
            tf_ok = node.tf_buffer.can_transform("map", node.base_frame, rclpy.time.Time())

        if ardupilot_ok and odom_ok and scan_ok and tf_ok:
            node.get_logger().info("ArduPilot, odometry, lidar and TF are available")
            node.state = FlightState.PREARM_CHECK
            return

        if now - self.started_at > node.startup_check_timeout:
            node.fail("Startup failed: no ArduPilot, odometry, lidar or TF")
            return
        node.get_logger().info("Waiting for ArduPilot, odometry, lidar and TF",
                               throttle_duration_sec=5.0)
