import time
from functools import partial
from typing import TYPE_CHECKING
from std_srvs.srv import Trigger
from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class PrearmCheckHandler(FlightStateHandler):
    RETRY_INTERVAL = 2.0

    def __init__(self):
        self.started_at = None
        self.next_try = 0.0

    def handle(self, node: "FlightTestNode") -> None:
        if node.request_in_progress:
            return
        if self.started_at is None:
            self.started_at = time.monotonic()
        if time.monotonic() >= self.next_try:
            self.call_prearm_check(node)

    def call_prearm_check(self, node: "FlightTestNode") -> None:
        node.request_in_progress = True
        request = Trigger.Request()
        future = node.prearm_client.call_async(request)
        future.add_done_callback(partial(self.prearm_callback, node))
        node.get_logger().info("Running pre-arm check", throttle_duration_sec=10.0)

    def prearm_callback(self, node: "FlightTestNode", future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:
            self.wait_and_retry(node, f"pre-arm service failed: {error}")
            return
        if not response.success:
            self.wait_and_retry(node, f"not armable: {response.message}")
            return
        node.get_logger().info(f"Pre-arm check passed: {response.message}")
        self.started_at = None
        node.state = FlightState.SETTING_GUIDED

    def wait_and_retry(self, node: "FlightTestNode", reason) -> None:
        timeout = node.PREARM_TIMEOUT
        waited = time.monotonic() - self.started_at
        if waited > timeout:
            self.started_at = None
            node.fail(f"ArduPilot not ready within {timeout:.0f} s ({reason})")
            return
        self.next_try = time.monotonic() + self.RETRY_INTERVAL
        node.get_logger().warn(f"Waiting for ArduPilot: {reason} ({waited:.0f}/{timeout:.0f} s)",
                               throttle_duration_sec=5.0)
