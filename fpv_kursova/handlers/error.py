from typing import TYPE_CHECKING
from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_target_node import FlightTargetNode


class ErrorHandler(FlightStateHandler):
    MAX_LANDING_ATTEMPTS = 3

    def __init__(self):
        self.attempts = 0

    def handle(self, node: "FlightTargetNode") -> None:
        node.error_occurred = True
        node.request_in_progress = False
        node.stop()

        in_air = False
        if node.mission_start_time is not None:
            in_air = True
        if node.status is not None and node.status.flying:
            in_air = True

        if not in_air:
            node.get_logger().error("Error before takeoff, finishing without landing")
            node.state = FlightState.FINISHED
            return
        self.attempts += 1
        if self.attempts > self.MAX_LANDING_ATTEMPTS:
            node.get_logger().error("LAND mode failed several times, finishing")
            node.state = FlightState.FINISHED
            return
        node.get_logger().error("Error in flight, emergency landing")
        node.state = FlightState.LANDING
