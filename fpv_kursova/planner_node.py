import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from nav_msgs.srv import GetPlan
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .astar import astar
from .obstacle_map import InflatedGrid, OCCUPIED, grow_map, spec_from_msg, to_cell, to_world
from .lidar import scan_points, yaw_from_quaternion
from .route import count_steps, count_turns, path_length, smooth


class PlannerNode(Node):
    def __init__(self):
        super().__init__("planner_node")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("safe_margin", 0.7)
        self.declare_parameter("margin_buffer", 0.15)
        self.declare_parameter("occupied_threshold", 50)
        self.declare_parameter("allow_unknown", True)
        self.declare_parameter("unknown_penalty", 1.5)
        self.declare_parameter("astar_weight", 1.0)
        self.declare_parameter("map_padding", 2.0)
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("scan_obstacle_range", 4.0)

        map_topic = self.get_parameter("map_topic").value
        self.safe_margin = self.get_parameter("safe_margin").value
        self.margin_buffer = self.get_parameter("margin_buffer").value
        self.threshold = self.get_parameter("occupied_threshold").value
        self.allow_unknown = self.get_parameter("allow_unknown").value
        self.unknown_penalty = self.get_parameter("unknown_penalty").value
        self.astar_weight = self.get_parameter("astar_weight").value
        self.padding = self.get_parameter("map_padding").value
        self.scan_range = self.get_parameter("scan_obstacle_range").value
        self.map = None
        self.scan = None

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, map_topic, self.map_callback, qos)
        self.create_subscription(LaserScan, self.get_parameter("scan_topic").value,
                                 self.scan_callback, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.path_publisher = self.create_publisher(Path, "/planned_path", 10)
        self.metrics_publisher = self.create_publisher(String, "/planner_metrics", 10)
        self.create_service(GetPlan, "/plan_path", self.plan_path_callback)
        self.get_logger().info(f"Planner started, safe_margin={self.safe_margin:.2f} m, "
                               f"buffer={self.margin_buffer:.2f} m")

    def map_callback(self, msg):
        self.map = msg

    def scan_callback(self, msg):
        self.scan = msg

    def scan_obstacles(self):
        if self.scan is None:
            return []
        try:
            frame = self.scan.header.frame_id
            t = self.tf_buffer.lookup_transform("map", frame, rclpy.time.Time())
        except TransformException:
            return []
        s = self.scan
        return scan_points(s.ranges, s.angle_min, s.angle_increment, s.range_min,
                           min(s.range_max, self.scan_range),
                           t.transform.translation.x, t.transform.translation.y,
                           yaw_from_quaternion(t.transform.rotation))

    def plan_path_callback(self, request, response):
        response.plan.header.stamp = self.get_clock().now().to_msg()
        response.plan.header.frame_id = "map"
        if self.map is None:
            self.get_logger().warn("Map not received yet")
            return response

        t0 = time.perf_counter()
        sx, sy = request.start.pose.position.x, request.start.pose.position.y
        gx, gy = request.goal.pose.position.x, request.goal.pose.position.y

        obstacles = self.scan_obstacles()
        spec, data = grow_map(spec_from_msg(self.map), self.map.data,
                              [(sx, sy), (gx, gy)] + obstacles, self.padding)
        for ox, oy in obstacles:
            cx, cy = to_cell(spec, ox, oy)
            data[cy * spec.width + cx] = OCCUPIED
        grid = InflatedGrid(spec, data, self.safe_margin + self.margin_buffer, self.threshold,
                            self.allow_unknown)

        snap = int(math.ceil((self.safe_margin + self.margin_buffer) / spec.resolution)) + 6
        start = grid.nearest_free(to_cell(spec, sx, sy), snap)
        if start is None:
            self.get_logger().error("Start is blocked")
            return response
        goal = to_cell(spec, gx, gy)
        if not grid.is_free(*goal):
            self.get_logger().error(f"Goal ({gx:.2f}, {gy:.2f}) is blocked")
            return response

        cells, expanded = astar(grid, start, goal, self.unknown_penalty, self.astar_weight)
        if not cells:
            self.get_logger().warn(f"No path found (expanded={expanded})")
            return response

        points = [to_world(spec, *c) for c in smooth(grid, cells)]
        points[-1] = (gx, gy)
        hv, diag = count_steps(cells)
        length = path_length(points)
        turns = count_turns(points)
        ms = (time.perf_counter() - t0) * 1000.0

        if len(points) > 1:
            points = points[1:]
        stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = "map"
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            response.plan.poses.append(pose)

        self.path_publisher.publish(response.plan)
        self.metrics_publisher.publish(String(data=json.dumps({
            "length": length, "plan_ms": ms, "expanded": expanded, "hv": hv, "diag": diag,
            "turns": turns, "waypoints": len(response.plan.poses),
        })))
        self.get_logger().info(f"Path: {length:.2f} m, {len(response.plan.poses)} points, "
                               f"{ms:.0f} ms")
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
