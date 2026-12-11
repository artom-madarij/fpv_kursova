import pytest

from conftest import grid
from fpv_kursova.astar import astar
from fpv_kursova.obstacle_map import GridSpec, InflatedGrid, grow_map, to_cell, to_world
from fpv_kursova.route import (
    count_steps, count_turns, line_of_sight, path_length, smooth, target_point,
)

R09 = [(4.6, 0.5), (6.4, -1.4), (8.2, -0.4), (7.0, 0.8), (4.6, 1.4)]
STAIRS = [(0, 0), (1, 0), (1, 1), (2, 1), (2, 2), (3, 2), (3, 3)]


def test_astar_4_connected_goes_around_wall():
    g = grid(walls=[(10, y) for y in range(5, 16)], margin=0.2)
    path, expanded = astar(g, (5, 10), (15, 10))
    assert path[0] == (5, 10) and path[-1] == (15, 10) and expanded > 0
    for a, b in zip(path, path[1:]):
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 and g.is_free(*b)
    assert len(path) > 11


def test_astar_edge_cases():
    g = grid(walls=[(10, 10)])
    assert len(astar(g, (0, 0), (5, 0))[0]) == 6
    assert astar(g, (2, 2), (10, 10)) == ([], 0)
    assert astar(g, (10, 10), (2, 2)) == ([], 0)
    assert astar(g, (3, 3), (3, 3)) == ([(3, 3)], 1)
    ring = [(x, 5) for x in range(11)] + [(5, y) for y in range(11)]
    assert astar(grid(11, 11, walls=ring), (1, 1), (9, 9))[0] == []


def test_unknown_cells_cost_more_or_forbidden():
    unknown = [(x, 0) for x in range(1, 5)]
    path, _ = astar(grid(6, 3, unknown=unknown), (0, 0), (5, 0), unknown_cost=5.0)
    assert not set(path) & set(unknown)
    wall = [(3, y) for y in range(3)]
    assert astar(grid(6, 3, unknown=wall, allow_unknown=False), (0, 1), (5, 1))[0] == []


def test_astar_through_unknown_around_known_wall():
    spec = GridSpec(20, 30, 0.1)
    data = [0] * 600
    for gy in range(25):
        data[gy * 20 + 10] = 100
    spec, data = grow_map(spec, data, [(1.5, 0.5), (-1.0, 0.5)], 1.0)
    g = InflatedGrid(spec, data, 0.2)
    path, _ = astar(g, to_cell(spec, 1.5, 0.5), to_cell(spec, -1.0, 0.5))
    assert path and path[-1] == to_cell(spec, -1.0, 0.5)
    ys = [to_world(spec, *c)[1] for c in path]
    assert max(ys) > 2.5 or min(ys) < 0.0


def test_line_of_sight_no_corner_cutting():
    g = grid(15, 15, walls=[(5, 6), (6, 5)])
    assert not line_of_sight(g, (5, 5), (6, 6))
    assert line_of_sight(g, (2, 2), (4, 2))


def test_smoothing_until_no_change():
    g = grid(20, 20)
    assert smooth(g, STAIRS) == [(0, 0), (3, 3)]
    assert smooth(g, [(0, 0), (1, 0)]) == [(0, 0), (1, 0)]


def test_smoothing_keeps_detour_safe():
    g = grid(12, 12, walls=[(5, y) for y in range(9)])
    path, _ = astar(g, (2, 2), (8, 2))
    short = smooth(g, path)
    assert len(short) < len(path)
    assert all(line_of_sight(g, a, b) for a, b in zip(short, short[1:]))


def test_path_stats():
    assert count_steps(STAIRS) == (6, 0)
    assert count_steps([(0, 0), (1, 1)]) == (0, 1)
    pts = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    assert path_length(pts) == pytest.approx(2.0) and count_turns(pts) == 1
    assert count_turns([(0, 0), (1, 0), (2, 0)]) == 0
    assert count_turns([(0, 0)]) == 0 and path_length([]) == 0.0


def test_target_point_uses_minus_sign():
    assert target_point(0.0, 0.0, 4.6, 0.5) == pytest.approx((-4.6, -0.5))
    assert target_point(1.0, -2.0, 6.4, -1.4) == pytest.approx((-5.4, -0.6))
    assert [target_point(0, 0, *p) for p in R09] == pytest.approx([(-x, -y) for x, y in R09])
