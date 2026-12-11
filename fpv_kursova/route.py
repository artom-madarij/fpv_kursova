import math


def target_point(x0, y0, dx, dy):
    return x0 - dx, y0 - dy


def line_of_sight(grid, a, b):
    x0, y0 = a
    x1, y1 = b
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    while True:
        if not grid.is_free(x0, y0):
            return False
        if (x0, y0) == (x1, y1):
            return True
        e2 = 2 * err
        step_x, step_y = e2 > -dy, e2 < dx
        if step_x and step_y and not (grid.is_free(x0 + sx, y0) and grid.is_free(x0, y0 + sy)):
            return False
        if step_x:
            err -= dy
            x0 += sx
        if step_y:
            err += dx
            y0 += sy


def shortcut(grid, path):
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not line_of_sight(grid, path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    return out


def smooth(grid, path):
    if len(path) <= 2:
        return list(path)
    while True:
        new = shortcut(grid, path)
        if new == path:
            return new
        path = new


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def count_steps(cells):
    hv = diag = 0
    for a, b in zip(cells, cells[1:]):
        dx = abs(b[0] - a[0])
        dy = abs(b[1] - a[1])
        if dx + dy == 1:
            hv += 1
        elif dx == 1 and dy == 1:
            diag += 1
    return hv, diag


def count_turns(points):
    turns = 0
    for a, b, c in zip(points, points[1:], points[2:]):
        cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        if abs(cross) > 1e-9:
            turns += 1
    return turns
