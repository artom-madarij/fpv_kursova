import math
from typing import TYPE_CHECKING
from geometry_msgs.msg import TwistStamped
from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_target_node import FlightTargetNode


class GoingToTargetHandler(FlightStateHandler):
    def handle(self, node: "FlightTargetNode") -> None:
        xy = node.current_xy()
        if xy is None or not node.current_path:
            return
        x, y = xy
        tx, ty = node.current_path[0]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        tol = node.target_tolerance

        if dist >= tol and node.forward_clearance(dx, dy) < node.obstacle_stop_distance:
            node.flight_log.event("obstacle_stop", node.pose_str())
            node.get_logger().warn("Obstacle ahead, stopping")
            node.state = FlightState.WAITING_OBSTACLE
            return

        if node.lidar_path_blocked():
            node.stop()
            node.flight_log.event("obstacle_on_path", f"lidar {node.pose_str()}")
            node.get_logger().warn("Lidar sees obstacle on path, stopping")
            node.state = FlightState.WAITING_OBSTACLE
            return

        if dist < tol:
            node.current_path.pop(0)
            if not node.current_path:
                node.stop()
                self.reached_path_end(node, x, y)
            return

        speed = min(node.kp * dist, node.max_speed)
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x = dx / dist * speed
        msg.twist.linear.y = dy / dist * speed
        node.cmd_vel_publisher.publish(msg)

    def reached_path_end(self, node: "FlightTargetNode", x, y) -> None:
        wp = node.current_wp_index + 1
        error = math.hypot(x - node.current_target[0], y - node.current_target[1])
        if error >= node.target_tolerance:
            node.get_logger().warn(f"Path ended {error:.2f} m from waypoint {wp}, replanning")
            node.flight_log.event("path_end_not_target", f"wp={wp} error={error:.2f}")
            node.state = FlightState.PLANNING
            return

        node.waypoint_errors.append(error)
        node.flight_log.event("waypoint_reached", f"wp={wp} error={error:.3f} {node.pose_str()}")
        node.get_logger().info(f"Waypoint {wp} reached, error: {error:.3f} m")
        node.current_wp_index += 1
        if node.current_wp_index >= len(node.WAYPOINTS):
            node.get_logger().info("All waypoints reached, landing")
            node.state = FlightState.LANDING
        else:
            node.state = FlightState.PLANNING
