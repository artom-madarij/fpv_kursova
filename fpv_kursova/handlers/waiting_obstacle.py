from typing import TYPE_CHECKING
from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_target_node import FlightTargetNode


class WaitingObstacleHandler(FlightStateHandler):
    def __init__(self):
        self.started_at = None

    def handle(self, node: "FlightTargetNode") -> None:
        now = node.now()
        if self.started_at is None:
            self.started_at = now
            node.flight_log.event("wait_obstacle", "holding position")
        node.stop()
        if now - self.started_at >= node.replan_cooldown:
            self.started_at = None
            node.current_path = []
            node.replan_count += 1
            node.flight_log.event("replan", "after obstacle wait")
            node.state = FlightState.PLANNING
