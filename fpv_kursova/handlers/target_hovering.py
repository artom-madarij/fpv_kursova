import time
from typing import TYPE_CHECKING
from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_target_node import FlightTargetNode


class TargetHoveringHandler(FlightStateHandler):
    EXTRA_TIME = 10.0

    def handle(self, node: "FlightTargetNode") -> None:
        if node.hover_started_at is None:
            return
        if node.status is not None and not node.status.armed:
            node.fail("Drone disarmed unexpectedly during hover")
            return

        altitude = 0.0
        high_enough = True
        if node.odometry is not None:
            altitude = node.odometry.pose.pose.position.z
            high_enough = altitude >= node.TAKEOFF_ALTITUDE - node.altitude_tolerance

        elapsed = time.monotonic() - node.hover_started_at
        if elapsed >= node.HOVER_DURATION and high_enough:
            node.get_logger().info(f"Hover completed at {altitude:.2f} m, going to target")
            node.state = FlightState.PLANNING
        elif elapsed >= node.HOVER_DURATION + self.EXTRA_TIME:
            node.fail(f"Takeoff timeout: altitude {altitude:.2f} m not reached")
