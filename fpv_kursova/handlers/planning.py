from functools import partial
from typing import TYPE_CHECKING
from nav_msgs.srv import GetPlan
from ..flight_state import FlightState
from ..obstacle_map import path_blocked, spec_from_msg
from ..route import target_point
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_target_node import FlightTargetNode


class PlanningHandler(FlightStateHandler):
    def __init__(self):
        self.planning_since = None
        self.next_try = 0.0

    def handle(self, node: "FlightTargetNode") -> None:
        xy = node.current_xy()
        if xy is None:
            return
        if node.initial_x is None:
            node.initial_x, node.initial_y = xy

        now = node.now()
        if self.planning_since is None:
            self.planning_since = now
        if now - self.planning_since > node.replan_timeout:
            self.planning_since = None
            node.stop()
            node.fail(f"No path to waypoint {node.current_wp_index + 1} "
                      f"within {node.replan_timeout:.1f} s")
            return
        if node.request_in_progress:
            return
        if now < self.next_try:
            node.stop()
            return
        if not node.plan_client.service_is_ready():
            node.get_logger().warn("Waiting for planner", throttle_duration_sec=2.0)
            return
        self.call_planner(node, xy)

    def call_planner(self, node: "FlightTargetNode", xy) -> None:
        node.request_in_progress = True
        dx, dy = node.WAYPOINTS[node.current_wp_index]
        node.current_target = target_point(node.initial_x, node.initial_y, dx, dy)

        request = GetPlan.Request()
        request.start.pose.position.x = float(xy[0])
        request.start.pose.position.y = float(xy[1])
        request.goal.pose.position.x = float(node.current_target[0])
        request.goal.pose.position.y = float(node.current_target[1])
        future = node.plan_client.call_async(request)
        future.add_done_callback(partial(self.plan_callback, node))
        node.get_logger().info(f"Requesting path to waypoint {node.current_wp_index + 1}")

    def plan_callback(self, node: "FlightTargetNode", future) -> None:
        node.request_in_progress = False
        if node.state != FlightState.PLANNING:
            return
        try:
            response = future.result()
        except Exception as error:
            self.retry(node, f"planner error: {error}")
            return
        path = []
        for pose in response.plan.poses:
            path.append((pose.pose.position.x, pose.pose.position.y))
        if not path:
            self.retry(node, f"no path to waypoint {node.current_wp_index + 1}")
            return
        xy = node.current_xy()
        if node.map is not None and xy is not None:
            spec = spec_from_msg(node.map)
            if path_blocked(spec, node.map.data, xy, path, node.safe_margin,
                            skip=node.safe_margin):
                self.retry(node, "new path is too close to obstacles")
                return

        node.current_path = path
        self.planning_since = None
        self.next_try = 0.0
        node.get_logger().info(f"Path received, {len(path)} points")
        node.state = FlightState.GOING_TO_TARGET

    def retry(self, node: "FlightTargetNode", reason) -> None:
        self.next_try = node.now() + node.replan_retry_interval
        node.stop()
        node.flight_log.event("plan_retry", reason)
        node.get_logger().warn(f"{reason}, retrying")
