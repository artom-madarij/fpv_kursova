import pytest
import rclpy
from nav_msgs.msg import OccupancyGrid

from fpv_kursova.flight_target_node import FlightTargetNode
from fpv_kursova.obstacle_map import GridSpec, InflatedGrid


@pytest.fixture(scope="session")
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(ros):
    n = FlightTargetNode()
    yield n
    n.destroy_node()


def make_grid(width=30, height=30, resolution=0.1, ox=0.0, oy=0.0, walls=()):
    msg = OccupancyGrid()
    msg.info.width, msg.info.height, msg.info.resolution = width, height, resolution
    msg.info.origin.position.x, msg.info.origin.position.y = ox, oy
    data = [0] * (width * height)
    for gx, gy in walls:
        data[gy * width + gx] = 100
    msg.data = data
    return msg


def grid(w=30, h=30, walls=(), unknown=(), margin=0.0, allow_unknown=True):
    data = [0] * (w * h)
    for x, y in walls:
        data[y * w + x] = 100
    for x, y in unknown:
        data[y * w + x] = -1
    return InflatedGrid(GridSpec(w, h, 0.1), data, margin, allow_unknown=allow_unknown)
