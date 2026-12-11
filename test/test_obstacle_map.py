import math

import pytest

from conftest import grid
from fpv_kursova.obstacle_map import (
    GridSpec, InflatedGrid, grow_map, inflate, path_blocked, to_cell, to_world, wall_distance,
)


def test_cell_and_world_coordinates():
    spec = GridSpec(100, 100, 0.1, -5.0, -5.0)
    assert to_cell(spec, 0.0, 0.0) == (50, 50)
    assert to_world(spec, 50, 50) == pytest.approx((0.05, 0.05))
    assert to_cell(GridSpec(10, 10, 0.5), -0.1, -0.6) == (-1, -2)


def test_inflation_radius_and_unknown_not_inflated():
    g = grid(walls=[(15, 15)], margin=0.3)
    assert not g.is_free(15, 15) and not g.is_free(18, 15) and g.is_free(19, 15)
    g0 = grid(walls=[(5, 5)])
    assert not g0.is_free(5, 5) and g0.is_free(6, 5)
    assert inflate(GridSpec(5, 5, 0.1), [-1] * 25, 0.3) == [-1] * 25


def test_is_free_out_of_map_and_unknown():
    yes = grid(unknown=[(3, 3)])
    no = grid(unknown=[(3, 3)], allow_unknown=False)
    assert not yes.is_free(-1, 0) and not yes.is_free(0, 30)
    assert yes.is_free(3, 3) and not no.is_free(3, 3)


def test_nearest_free():
    g = grid(10, 10, walls=[(5, 5)], margin=0.1)
    cell = g.nearest_free((5, 5), 5)
    assert cell is not None and g.is_free(*cell)
    assert InflatedGrid(GridSpec(3, 3, 0.1), [100] * 9, 0.0).nearest_free((1, 1), 5) is None


def test_grow_map_keeps_old_cells_in_place():
    spec = GridSpec(4, 3, 0.5)
    data = list(range(12))
    new_spec, new = grow_map(spec, data, [(-1.2, 0.5), (2.9, 2.4)], pad=0.0)
    assert (new_spec.width, new_spec.height) == (9, 5)
    assert (new_spec.origin_x, new_spec.origin_y) == pytest.approx((-1.5, 0.0))
    for gy in range(3):
        for gx in range(4):
            nx, ny = to_cell(new_spec, *to_world(spec, gx, gy))
            assert new[ny * new_spec.width + nx] == data[gy * 4 + gx]
    assert new.count(-1) == len(new) - 12
    assert grow_map(GridSpec(10, 10, 0.1), [0] * 100, [(0.5, 0.5)], 0.2) == \
        (GridSpec(10, 10, 0.1), [0] * 100)


def test_path_blocked_by_new_obstacle():
    spec = GridSpec(80, 40, 0.1, -1.0, -2.0)
    clear = [0] * 3200
    blocked = list(clear)
    blocked[20 * 80 + 35] = 100
    assert not path_blocked(spec, clear, (0, 0), [(5, 0)], 0.3)
    assert path_blocked(spec, blocked, (0, 0), [(5, 0)], 0.3)


def test_path_check_skips_area_near_drone():
    spec = GridSpec(40, 40, 0.1, -2.0, -2.0)
    data = [0] * 1600
    data[20 * 40 + 21] = 100
    assert not path_blocked(spec, data, (0, 0), [(0.2, 0)], 0.05)
    assert not path_blocked(spec, data, (0, 0), [], 0.3)


def test_wall_distance():
    spec = GridSpec(20, 20, 0.1)
    data = [0] * 400
    assert wall_distance(spec, data, 1.0, 1.0, 0.5) == math.inf
    data[10 * 20 + 14] = 100
    d = wall_distance(spec, data, 1.05, 1.05, 0.5)
    assert d == pytest.approx(0.35)
    assert wall_distance(spec, data, 1.05, 1.05, 0.5, min_cells=2) == math.inf
    data[11 * 20 + 14] = 100
    assert wall_distance(spec, data, 1.05, 1.05, 0.5, min_cells=2) > d
    assert wall_distance(spec, data, 1.05, 1.05, 0.2) == math.inf
