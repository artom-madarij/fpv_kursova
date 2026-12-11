import math
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

from ardupilot_msgs.msg import Status
from conftest import make_grid
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav_msgs.srv import GetPlan
import pytest
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

from fpv_kursova.flight_state import FlightState
from fpv_kursova.flight_target_node import check_limits
from fpv_kursova.handlers.error import ErrorHandler
from fpv_kursova.handlers.going_to_target import GoingToTargetHandler
from fpv_kursova.handlers.planning import PlanningHandler
from fpv_kursova.handlers.prearm_check import PrearmCheckHandler
from fpv_kursova.handlers.target_hovering import TargetHoveringHandler


@pytest.fixture
def flying(node):
    now = node.now()
    node.state = FlightState.GOING_TO_TARGET
    node.status = SimpleNamespace(armed=True, flying=True)
    node.map = make_grid()
    node.mission_start_time = node.last_odom_time = node.last_scan_time = node.last_map_time = now
    return node


def at(node, x, y):
    odom = Odometry()
    odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
    node.odometry = odom
    node.tf_xy = lambda: None


def test_variant_37_parameters(node):
    assert node.WAYPOINTS == [(5.2, 0.5), (5.8, -1.4), (8.2, -0.4), (8.2, 0.8), (5.2, 1.4)]
    assert (node.safe_margin, node.max_speed, node.target_tolerance) == (0.7, 0.6, 0.20)


def test_check_limits():
    assert check_limits(0.7, 0.6) == [] and check_limits(0.3, 1.0) == []
    assert "safe_margin" in check_limits(0.2, 0.6)[0]
    assert "max_speed" in check_limits(0.7, 1.5)[0]
    assert "max_speed" in check_limits(0.7, 0.1)[0]


@pytest.mark.parametrize("target, speed", [
    ((5.0, 0.0), 0.6),
    ((3.0, -4.0), 0.6),
    ((0.0, -0.5), 0.25),
])
def test_speed_limited_to_max_speed(node, target, speed):
    at(node, 0.0, 0.0)
    node.state = FlightState.GOING_TO_TARGET
    node.current_path = [target]
    sent = []
    node.cmd_vel_publisher.publish = sent.append
    GoingToTargetHandler().handle(node)
    v = sent[-1].twist.linear
    assert math.hypot(v.x, v.y) == pytest.approx(speed)
    assert math.hypot(v.x, v.y) <= node.max_speed


def test_stop_when_lidar_path_blocked(node):
    at(node, 0.0, 0.0)
    node.state = FlightState.GOING_TO_TARGET
    node.current_path = [(5.0, 0.0)]
    ranges = [math.inf] * 360
    ranges[180] = 2.0
    node.scan = LaserScan(angle_min=-math.pi, angle_increment=2 * math.pi / 360,
                          range_min=0.5, range_max=10.0, ranges=ranges)
    GoingToTargetHandler().handle(node)
    assert node.state == FlightState.WAITING_OBSTACLE

    node.state = FlightState.GOING_TO_TARGET
    ranges[180] = math.inf
    ranges[270] = 2.0
    node.scan.ranges = ranges
    GoingToTargetHandler().handle(node)
    assert node.state == FlightState.GOING_TO_TARGET


def test_new_obstacle_on_path_detected(node):
    at(node, 0.0, 0.0)
    node.current_path = [(5.0, 0.0)]
    node.map_callback(make_grid(80, 40, ox=-1.0, oy=-2.0))
    assert not node.path_is_blocked()
    node.map_callback(make_grid(80, 40, ox=-1.0, oy=-2.0, walls=[(35, 20)]))
    assert node.path_is_blocked()


def test_planning_request_uses_minus_sign_and_retries(node):
    at(node, 1.0, 2.0)
    node.initial_x, node.initial_y = 1.0, 2.0
    node.state = FlightState.PLANNING
    handler = PlanningHandler()
    sent = []
    node.plan_client.call_async = lambda req: sent.append(req) or MagicMock()
    handler.call_planner(node, (1.0, 2.0))
    goal = sent[0].goal.pose.position
    assert (goal.x, goal.y) == pytest.approx((1.0 - 5.2, 2.0 - 0.5))
    assert (sent[0].start.pose.position.x, sent[0].start.pose.position.y) == (1.0, 2.0)

    empty = MagicMock()
    empty.result.return_value = GetPlan.Response()
    handler.plan_callback(node, empty)
    assert node.state == FlightState.PLANNING and handler.next_try > 0

    handler.planning_since = -1e9
    handler.handle(node)
    assert node.state == FlightState.ERROR


@pytest.mark.parametrize("started, flying_now", [(True, False), (False, True), (True, True)])
def test_error_in_air_lands(node, started, flying_now):
    node.state = FlightState.ERROR
    node.request_in_progress = True
    node.mission_start_time = 0.0 if started else None
    node.status = Status(armed=True, flying=flying_now)
    ErrorHandler().handle(node)
    assert node.error_occurred and not node.request_in_progress
    assert node.state == FlightState.LANDING


@pytest.mark.parametrize("status_known", [False, True])
def test_error_before_takeoff_finishes(node, status_known):
    node.state = FlightState.ERROR
    node.status = Status(armed=False, flying=False) if status_known else None
    ErrorHandler().handle(node)
    assert node.state == FlightState.FINISHED


def test_prearm_retries_then_times_out(node):
    node.state = FlightState.PREARM_CHECK
    handler = PrearmCheckHandler()
    calls = []
    node.prearm_client.call_async = lambda req: calls.append(req) or MagicMock()

    def answer(ok):
        fut = MagicMock()
        fut.result.return_value = Trigger.Response(success=ok, message="EKF")
        handler.prearm_callback(node, fut)

    handler.handle(node)
    answer(False)
    assert node.state == FlightState.PREARM_CHECK and not node.request_in_progress
    handler.handle(node)
    assert len(calls) == 1
    handler.next_try = 0.0
    handler.handle(node)
    answer(True)
    assert len(calls) == 2 and node.state == FlightState.SETTING_GUIDED

    node.state = FlightState.PREARM_CHECK
    handler.next_try = 0.0
    handler.handle(node)
    handler.started_at = -1e9
    answer(False)
    assert node.state == FlightState.ERROR


def test_path_end_far_from_waypoint_replans(node):
    at(node, 0.0, 0.0)
    node.state = FlightState.GOING_TO_TARGET
    node.current_path = [(0.05, 0.0)]
    node.current_target = (-4.6, -0.5)
    GoingToTargetHandler().handle(node)
    assert node.state == FlightState.PLANNING and node.waypoint_errors == []

    node.state = FlightState.GOING_TO_TARGET
    node.current_path = [(0.05, 0.0)]
    node.current_target = (0.05, 0.0)
    GoingToTargetHandler().handle(node)
    assert node.current_wp_index == 1 and node.waypoint_errors == [pytest.approx(0.05)]


@pytest.mark.parametrize("attr, reason", [("last_scan_time", "LiDAR data lost"),
                                          ("last_map_time", "Map updates lost")])
def test_lost_scan_or_map_in_flight(flying, attr, reason):
    now = flying.now()
    assert flying.check_safety(now)
    setattr(flying, attr, now - 30.0)
    assert not flying.check_safety(now)
    assert flying.state == FlightState.ERROR
    assert any(e[1] == "error" and reason in e[2] for e in flying.flight_log.events)


def test_wall_closer_than_lidar_range_found_by_map(flying):
    flying.scan = object()
    flying.scan_min = math.inf
    flying.map = make_grid(walls=[(x, y) for x in (17, 18) for y in range(30)])
    flying.current_xy = lambda: (1.5, 1.5)
    flying.update_map_clearance()
    assert flying.map_clearance == pytest.approx(0.2, abs=0.06)
    assert not flying.check_safety(flying.now())
    assert any("by map" in e[2] for e in flying.flight_log.events if e[1] == "error")


def test_single_noise_cell_is_not_a_wall(flying):
    flying.map = make_grid(walls=[(16, 15)])
    flying.current_xy = lambda: (1.5, 1.5)
    flying.update_map_clearance()
    assert flying.map_clearance == math.inf and flying.check_safety(flying.now())


def test_takeoff_timeout_lands(node):
    node.state = FlightState.HOVERING
    odom = Odometry()
    odom.pose.pose.position.z = 0.4
    node.odometry = odom
    node.hover_started_at = time.monotonic() - 100.0
    TargetHoveringHandler().handle(node)
    assert node.state == FlightState.ERROR

    node.state = FlightState.HOVERING
    odom.pose.pose.position.z = 1.4
    TargetHoveringHandler().handle(node)
    assert node.state == FlightState.PLANNING

    node.state = FlightState.HOVERING
    node.status = Status(armed=False, flying=False)
    TargetHoveringHandler().handle(node)
    assert node.state == FlightState.ERROR


def test_new_path_accepted_when_drone_stopped_near_obstacle(node):
    at(node, 1.2, 1.5)
    node.state = FlightState.PLANNING
    node.map = make_grid(walls=[(x, y) for x in (15, 16) for y in range(30)])
    handler = PlanningHandler()

    def reply(points):
        response = GetPlan.Response()
        for x, y in points:
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y = x, y
            response.plan.poses.append(pose)
        future = MagicMock()
        future.result.return_value = response
        return future

    handler.plan_callback(node, reply([(2.6, 1.5)]))
    assert node.state == FlightState.PLANNING
    handler.plan_callback(node, reply([(0.6, 0.9), (0.6, 0.3)]))
    assert node.state == FlightState.GOING_TO_TARGET
