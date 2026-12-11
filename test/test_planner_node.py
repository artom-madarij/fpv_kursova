from conftest import make_grid
from nav_msgs.srv import GetPlan
import pytest

from fpv_kursova.planner_node import PlannerNode


@pytest.fixture
def planner(ros):
    n = PlannerNode()
    n.sent = []
    n.metrics_publisher.publish = n.sent.append
    yield n
    n.destroy_node()


def plan(node, start, goal):
    req = GetPlan.Request()
    req.start.pose.position.x, req.start.pose.position.y = start
    req.goal.pose.position.x, req.goal.pose.position.y = goal
    return [(p.pose.position.x, p.pose.position.y)
            for p in node.plan_path_callback(req, GetPlan.Response()).plan.poses]


def test_goal_near_wall_has_no_path(planner):
    wall = [(gx, gy) for gx in (20, 21) for gy in range(30)]
    planner.map_callback(make_grid(60, 30, walls=wall))
    assert plan(planner, (5.0, 1.5), (2.1, 1.5)) == []
    assert plan(planner, (5.0, 1.5), (2.6, 1.5)) == []
    assert plan(planner, (5.0, 1.5), (3.1, 1.5))[-1] == pytest.approx((3.1, 1.5))


def test_obstacle_seen_by_lidar_is_avoided(planner):
    planner.map_callback(make_grid(60, 30))
    assert max(abs(y - 1.5) for _, y in plan(planner, (0.5, 1.5), (5.5, 1.5))) < 0.01
    planner.scan_obstacles = lambda: [(3.0, 1.5 + 0.05 * i) for i in range(-3, 4)]
    path = plan(planner, (0.5, 1.5), (5.5, 1.5))
    assert path[-1] == pytest.approx((5.5, 1.5))
    assert max(abs(y - 1.5) for _, y in path) > 0.8


def test_goal_is_exact(planner):
    planner.map_callback(make_grid(60, 30))
    assert plan(planner, (0.5, 1.5), (4.23, 1.77))[-1] == pytest.approx((4.23, 1.77))


def test_goal_outside_map_planned_through_unknown(planner):
    planner.map_callback(make_grid(walls=[(10, gy) for gy in range(25)]))
    path = plan(planner, (2.0, 0.5), (-2.0, 0.5))
    assert path[-1] == pytest.approx((-2.0, 0.5))
    ys = [p[1] for p in path]
    assert max(ys) > 2.5 or min(ys) < 0.0


def test_no_map_no_path(planner):
    assert plan(planner, (0.0, 0.0), (1.0, 1.0)) == []
