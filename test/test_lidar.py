import math

import pytest

from fpv_kursova.lidar import points_near_path, scan_min, scan_points, sector_min

DEG = math.pi / 180


def sector(ranges, center, half, a0=-math.pi):
    return sector_min(ranges, a0, DEG, center, half, 0.18, 10.0)


def test_sector_sees_only_direction_of_motion():
    r = [5.0] * 360
    r[180] = 0.4
    assert sector(r, 0.0, 30 * DEG) == 0.4
    r = [5.0] * 360
    r[0] = 0.4
    assert sector(r, 0.0, 30 * DEG) == 5.0
    assert sector(r, math.pi, 10 * DEG) == 0.4
    r = [5.0] * 360
    r[270] = 0.5
    assert sector(r, 90 * DEG, 10 * DEG) == 0.5 and sector(r, 0.0, 10 * DEG) == 5.0


def test_scan_min_ignores_out_of_range():
    assert scan_min([2.0, 0.9, 0.3, math.inf], 0.5, 10.0) == 0.9
    assert scan_min([], 0.5, 10.0) == math.inf


def test_scan_points_in_map_frame():
    pts = scan_points([1.0, 0.3, 2.0], 0.0, math.pi / 2, 0.5, 10.0, 1.0, 1.0, math.pi / 2)
    assert pts[0] == pytest.approx((1.0, 2.0))
    assert pts[1] == pytest.approx((1.0, -1.0))


def test_points_near_path():
    path = [(3.0, 0.0)]
    assert points_near_path([(2.0, 0.5)], (0.0, 0.0), path, 0.7, 0.7, 3.0)
    assert not points_near_path([(2.0, 0.9)], (0.0, 0.0), path, 0.7, 0.7, 3.0)
    assert not points_near_path([(-0.3, 0.3)], (0.0, 0.0), path, 0.7, 0.7, 3.0)
    assert not points_near_path([(2.5, 0.0)], (0.0, 0.0), [(5.0, 0.0)], 0.7, 0.7, 1.5)
