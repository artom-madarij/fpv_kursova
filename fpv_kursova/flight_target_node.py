import json
import math
from datetime import datetime

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetPlan
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .flight_log import FlightLog
from .flight_state import FlightState
from .flight_test_node import FlightTestNode
from .obstacle_map import path_blocked, spec_from_msg, wall_distance
from .handlers.error import ErrorHandler
from .handlers.going_to_target import GoingToTargetHandler
from .handlers.planning import PlanningHandler
from .handlers.target_hovering import TargetHoveringHandler
from .handlers.target_waiting_for_system import TargetWaitingForSystemHandler
from .handlers.waiting_obstacle import WaitingObstacleHandler
from .lidar import points_near_path, scan_min, scan_points, sector_min, yaw_from_quaternion

MISSION_STATES = (FlightState.PLANNING, FlightState.WAITING_OBSTACLE, FlightState.GOING_TO_TARGET)


def check_limits(safe_margin, max_speed):
    errors = []
    if safe_margin < 0.3:
        errors.append(f"safe_margin={safe_margin} < 0.3")
    if not 0.3 <= max_speed <= 1.0:
        errors.append(f"max_speed={max_speed} outside [0.3, 1.0]")
    return errors


class FlightTargetNode(FlightTestNode):
    def __init__(self):
        super().__init__()
        waypoints = self.param("waypoints", [5.2, 0.5, 5.8, -1.4, 8.2, -0.4, 8.2, 0.8, 5.2, 1.4])
        self.WAYPOINTS = list(zip(waypoints[0::2], waypoints[1::2]))
        self.TAKEOFF_ALTITUDE = self.param("takeoff_altitude", 1.5)
        self.HOVER_DURATION = self.param("hover_duration", 5.0)
        self.max_speed = self.param("max_speed", 0.6)
        self.target_tolerance = self.param("target_tolerance", 0.20)
        self.safe_margin = self.param("safe_margin", 0.7)
        self.kp = self.param("kp", 0.5)
        self.altitude_tolerance = self.param("altitude_tolerance", 0.25)

        self.replan_timeout = self.param("replan_timeout", 10.0)
        self.replan_retry_interval = self.param("replan_retry_interval", 1.0)
        self.replan_cooldown = self.param("replan_cooldown", 1.5)

        self.obstacle_stop_distance = self.param("obstacle_stop_distance", 0.7)
        self.lidar_check_distance = self.param("lidar_check_distance", 3.0)
        self.scan_sector_deg = self.param("scan_sector_deg", 30.0)
        self.critical_obstacle_distance = self.param("critical_obstacle_distance", 0.35)
        self.map_clearance_min_cells = self.param("map_clearance_min_cells", 2)

        self.telemetry_timeout = self.param("telemetry_timeout", 3.0)
        self.scan_timeout = self.param("scan_timeout", 2.0)
        self.map_timeout = self.param("map_timeout", 10.0)
        self.segment_timeout = self.param("segment_timeout", 240.0)
        self.mission_timeout = self.param("mission_timeout", 600.0)
        self.startup_check_timeout = self.param("startup_check_timeout", 30.0)
        self.PREARM_TIMEOUT = self.param("prearm_timeout", 90.0)

        self.require_scan_tf = self.param("require_scan_tf", True)
        self.base_frame = self.param("base_frame", "base_link")
        map_topic = self.param("map_topic", "/map")
        self.results_dir = self.param("results_dir", "results")
        scenario = self.param("scenario", "default")

        errors = check_limits(self.safe_margin, self.max_speed)
        if errors:
            raise ValueError("Invalid parameters: " + "; ".join(errors))

        self.initial_x = self.initial_y = None
        self.current_wp_index = 0
        self.current_path = []
        self.current_target = None

        self.mission_start_time = None
        self.segment_start_time = None
        self.segment_wp = -1
        self.last_odom_time = self.last_scan_time = self.last_map_time = None
        self.map_wait_start = None
        self.last_replan_time = -1e9
        self.error_occurred = False

        self.map = None
        self.scan = None
        self.scan_min = math.inf
        self.map_clearance = math.inf

        self.actual_distance = 0.0
        self.prev_xy = None
        self.waypoint_errors = []
        self.replan_count = 0
        self.min_obstacle_dist = math.inf
        self.min_map_clearance = math.inf
        self.finished = False
        run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.flight_log = FlightLog(run_id, scenario, self.safe_margin)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_warned = False

        self.cmd_vel_publisher = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)
        self.plan_client = self.create_client(GetPlan, "/plan_path")
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, map_topic, self.map_callback, map_qos)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(String, "/planner_metrics", self.planner_metrics_callback, 10)
        self.create_subscription(String, "/mission_annotations", self.annotation_callback, 10)

        self._handlers = dict(self._handlers)
        self._handlers.update({
            FlightState.WAITING_FOR_SYSTEM: TargetWaitingForSystemHandler(),
            FlightState.HOVERING: TargetHoveringHandler(),
            FlightState.PLANNING: PlanningHandler(),
            FlightState.WAITING_OBSTACLE: WaitingObstacleHandler(),
            FlightState.GOING_TO_TARGET: GoingToTargetHandler(),
            FlightState.ERROR: ErrorHandler(),
        })
        self.get_logger().info(
            f"Flight target node started: {len(self.WAYPOINTS)} waypoints, "
            f"alt={self.TAKEOFF_ALTITUDE} m, v_max={self.max_speed}"
        )

    def param(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def tf_xy(self):
        try:
            t = self.tf_buffer.lookup_transform(
                "map", self.base_frame, rclpy.time.Time()).transform.translation
        except TransformException:
            return None
        return t.x, t.y

    def odom_xy(self):
        if self.odometry is None:
            return None
        p = self.odometry.pose.pose.position
        return p.x, p.y

    def current_xy(self):
        xy = self.tf_xy()
        if xy is not None:
            return xy
        if not self.tf_warned:
            self.tf_warned = True
            self.get_logger().warn("No TF from SLAM, using odometry")
        return self.odom_xy()

    def pose_str(self):
        xy = self.current_xy()
        if xy is None:
            return "pos=n/a"
        return f"pos=({xy[0]:.2f}, {xy[1]:.2f})"

    def stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        self.cmd_vel_publisher.publish(msg)

    def fail(self, message):
        self.flight_log.event("error", str(message))
        super().fail(message)

    def scan_callback(self, msg):
        self.scan = msg
        self.last_scan_time = self.now()
        self.scan_min = scan_min(msg.ranges, msg.range_min, msg.range_max)
        if self.state in MISSION_STATES:
            if self.scan_min < self.safe_margin and self.scan_min < self.min_obstacle_dist:
                self.flight_log.event("closer_than_margin",
                                      f"dist={self.scan_min:.3f} {self.pose_str()}")
            self.min_obstacle_dist = min(self.min_obstacle_dist, self.scan_min)

    def map_callback(self, msg):
        self.map = msg
        self.last_map_time = self.now()
        self.map_wait_start = None
        if self.state == FlightState.GOING_TO_TARGET \
                and self.now() - self.last_replan_time >= self.replan_cooldown \
                and self.path_is_blocked():
            self.last_replan_time = self.now()
            self.stop()
            self.flight_log.event("obstacle_on_path", self.pose_str())
            self.state = FlightState.WAITING_OBSTACLE
            self.get_logger().warn("Obstacle on current path, stopping")

    def odometry_callback(self, message):
        super().odometry_callback(message)
        self.last_odom_time = self.now()
        if self.finished or self.state not in (FlightState.PLANNING, FlightState.GOING_TO_TARGET):
            self.prev_xy = None
            return
        xy = self.current_xy()
        if xy and self.prev_xy:
            self.actual_distance += math.hypot(xy[0] - self.prev_xy[0], xy[1] - self.prev_xy[1])
        self.prev_xy = xy

    def planner_metrics_callback(self, msg):
        metrics = json.loads(msg.data)
        wp = self.current_wp_index + 1
        self.flight_log.add_plan(metrics, wp)
        self.flight_log.event("plan", f"wp={wp} length={metrics['length']:.2f}")

    def annotation_callback(self, msg):
        self.flight_log.event("annotation", f"{msg.data} {self.pose_str()}")
        self.get_logger().info(f"Annotation: {msg.data}")

    def path_is_blocked(self):
        xy = self.current_xy()
        if xy is None or not self.current_path or self.map is None:
            return False
        return path_blocked(spec_from_msg(self.map), self.map.data, xy, self.current_path,
                            self.safe_margin, skip=self.safe_margin)

    def yaw(self):
        return yaw_from_quaternion(self.odometry.pose.pose.orientation)

    def forward_clearance(self, dx, dy):
        if self.scan is None or self.odometry is None:
            return math.inf
        s = self.scan
        direction = math.atan2(dy, dx) - self.yaw()
        return sector_min(s.ranges, s.angle_min, s.angle_increment, direction,
                          math.radians(self.scan_sector_deg), s.range_min, s.range_max)

    def lidar_path_blocked(self):
        xy = self.current_xy()
        if self.scan is None or self.odometry is None or xy is None or not self.current_path:
            return False
        s = self.scan
        far = min(s.range_max, self.lidar_check_distance + self.safe_margin)
        points = scan_points(s.ranges, s.angle_min, s.angle_increment, s.range_min, far,
                             xy[0], xy[1], self.yaw())
        return points_near_path(points, xy, self.current_path, self.safe_margin,
                                self.safe_margin, self.lidar_check_distance)

    def update_map_clearance(self):
        xy = self.current_xy()
        if self.map is None or xy is None:
            self.map_clearance = math.inf
            return
        self.map_clearance = wall_distance(spec_from_msg(self.map), self.map.data, *xy, 1.5,
                                           min_cells=self.map_clearance_min_cells)
        self.min_map_clearance = min(self.min_map_clearance, self.map_clearance)

    def check_safety(self, now):
        if self.state in (FlightState.FINISHED, FlightState.ERROR, FlightState.WAITING_FOR_SYSTEM):
            return True

        if self.last_odom_time is not None and now - self.last_odom_time > self.telemetry_timeout:
            self.fail("Odometry lost")
            return False

        if self.state in MISSION_STATES:
            if self.status is None or not self.status.armed:
                self.fail("Drone disarmed unexpectedly")
                return False
            if self.map is None:
                if self.map_wait_start is None:
                    self.map_wait_start = now
                    self.get_logger().info("Waiting for map")
                if now - self.map_wait_start > self.map_timeout:
                    self.fail("No map from SLAM")
                return False
            if self.last_scan_time is not None and now - self.last_scan_time > self.scan_timeout:
                self.fail(f"LiDAR data lost for more than {self.scan_timeout:.1f} s")
                return False
            if self.last_map_time is not None and now - self.last_map_time > self.map_timeout:
                self.fail(f"Map updates lost for more than {self.map_timeout:.1f} s")
                return False

            dist = min(self.scan_min, self.map_clearance)
            if dist < self.critical_obstacle_distance:
                source = "map" if self.map_clearance <= self.scan_min else "lidar"
                self.fail(f"Too close to obstacle: {dist:.2f} m (by {source})")
                return False

            if self.current_wp_index != self.segment_wp:
                self.segment_wp = self.current_wp_index
                self.segment_start_time = now
            if now - self.segment_start_time > self.segment_timeout:
                self.fail(f"Waypoint {self.current_wp_index + 1} segment timeout")
                return False

        if self.mission_start_time is not None \
                and now - self.mission_start_time > self.mission_timeout:
            self.fail("Mission timeout")
            return False
        return True

    def control_loop(self):
        now = self.now()
        if self.mission_start_time is None and self.state == FlightState.TAKING_OFF:
            self.mission_start_time = now
            self.flight_log.event("mission_start")
        if self.state in MISSION_STATES:
            self.update_map_clearance()

        if self.check_safety(now):
            super().control_loop()

        if self.state == FlightState.FINISHED and not self.finished:
            self.stop()
            self.save_results(success=not self.error_occurred)

    def save_results(self, success):
        self.finished = True
        mission_time = self.now() - self.mission_start_time if self.mission_start_time else 0.0
        errs = self.waypoint_errors
        self.get_logger().info(
            f"Mission finished: success={success}, time={mission_time:.1f} s, "
            f"distance={self.actual_distance:.2f} m, replans={self.replan_count}, "
            f"min_dist={self.min_obstacle_dist:.2f} m, "
            f"errors=[{', '.join(f'{e:.3f}' for e in errs)}]"
        )
        self.flight_log.event("finished", f"success={success} {self.pose_str()}")
        row = self.flight_log.summary(success, mission_time, self.actual_distance,
                                      self.replan_count, self.min_obstacle_dist, errs,
                                      len(self.WAYPOINTS))
        row["min_map_clearance_m"] = self.min_map_clearance
        run_dir = self.flight_log.save(self.results_dir, row)
        self.get_logger().info(f"Results saved to {run_dir}")
