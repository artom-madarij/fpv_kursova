from collections import deque
from dataclasses import dataclass
import math

UNKNOWN = -1
OCCUPIED = 100


@dataclass
class GridSpec:
    width: int
    height: int
    resolution: float
    origin_x: float = 0.0
    origin_y: float = 0.0


def spec_from_msg(msg):
    info = msg.info
    return GridSpec(info.width, info.height, info.resolution,
                    info.origin.position.x, info.origin.position.y)


def to_cell(spec, x, y):
    return (int(math.floor((x - spec.origin_x) / spec.resolution)),
            int(math.floor((y - spec.origin_y) / spec.resolution)))


def to_world(spec, gx, gy):
    return (spec.origin_x + (gx + 0.5) * spec.resolution,
            spec.origin_y + (gy + 0.5) * spec.resolution)


def cells_count(dist, res):
    return max(0, math.ceil(round(dist / res, 6)))


def grow_map(spec, data, points, pad):
    res = spec.resolution
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    left = cells_count(spec.origin_x - (min(xs) - pad), res)
    bottom = cells_count(spec.origin_y - (min(ys) - pad), res)
    right = cells_count(max(xs) + pad - (spec.origin_x + spec.width * res), res)
    top = cells_count(max(ys) + pad - (spec.origin_y + spec.height * res), res)
    if left == 0 and bottom == 0 and right == 0 and top == 0:
        return spec, list(data)

    w = spec.width + left + right
    h = spec.height + bottom + top
    out = [UNKNOWN] * (w * h)
    for gy in range(spec.height):
        dst = (gy + bottom) * w + left
        out[dst:dst + spec.width] = data[gy * spec.width:(gy + 1) * spec.width]
    return GridSpec(w, h, res, spec.origin_x - left * res, spec.origin_y - bottom * res), out


def inflate(spec, data, margin, threshold=50):
    w, h = spec.width, spec.height
    out = [OCCUPIED if v >= threshold else v for v in data]
    r = cells_count(margin, spec.resolution)
    if r == 0:
        return out

    r_sq = r * r
    best = [r_sq + 1] * (w * h)
    queue = deque()
    for idx, v in enumerate(out):
        if v >= threshold:
            best[idx] = 0
            queue.append((idx % w, idx // w, idx % w, idx // w))
    while queue:
        x, y, ox, oy = queue.popleft()
        for nx, ny in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
            if 0 <= nx < w and 0 <= ny < h:
                d_sq = (nx - ox) ** 2 + (ny - oy) ** 2
                n = ny * w + nx
                if d_sq <= r_sq and d_sq < best[n]:
                    best[n] = d_sq
                    out[n] = OCCUPIED
                    queue.append((nx, ny, ox, oy))
    return out


class InflatedGrid:
    def __init__(self, spec, data, margin, threshold=50, allow_unknown=True):
        self.spec = spec
        self.threshold = threshold
        self.allow_unknown = allow_unknown
        self.cells = inflate(spec, data, margin, threshold)

    def is_free(self, gx, gy):
        if not (0 <= gx < self.spec.width and 0 <= gy < self.spec.height):
            return False
        v = self.cells[gy * self.spec.width + gx]
        return v < self.threshold and (self.allow_unknown or v >= 0)

    def nearest_free(self, cell, max_radius):
        w, h = self.spec.width, self.spec.height
        sx, sy = cell
        if self.is_free(sx, sy):
            return sx, sy
        seen = {(sx, sy)}
        queue = deque([(sx, sy, 0)])
        while queue:
            x, y, d = queue.popleft()
            if d >= max_radius:
                continue
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    n = (x + dx, y + dy)
                    if n in seen or not (0 <= n[0] < w and 0 <= n[1] < h):
                        continue
                    seen.add(n)
                    if self.is_free(*n):
                        return n
                    queue.append((n[0], n[1], d + 1))
        return None


def near_obstacle(spec, data, x, y, radius, threshold=50):
    gx, gy = to_cell(spec, x, y)
    r = max(1, int(math.ceil(radius / spec.resolution)))
    for ny in range(max(0, gy - r), min(spec.height - 1, gy + r) + 1):
        row = ny * spec.width
        for nx in range(max(0, gx - r), min(spec.width - 1, gx + r) + 1):
            if (nx - gx) ** 2 + (ny - gy) ** 2 <= r * r and data[row + nx] >= threshold:
                return True
    return False


def path_blocked(spec, data, drone, path, radius, skip=0.25):
    if not path:
        return False
    step = max(spec.resolution * 2.0, 0.12)
    poly = [drone] + list(path)
    for a, b in zip(poly, poly[1:]):
        n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
        for s in range(1, n + 1):
            px = a[0] + (b[0] - a[0]) * s / n
            py = a[1] + (b[1] - a[1]) * s / n
            if math.hypot(px - drone[0], py - drone[1]) < skip:
                continue
            if near_obstacle(spec, data, px, py, radius):
                return True
    return False


def wall_distance(spec, data, x, y, radius, threshold=50, min_cells=1):
    res = spec.resolution
    gx, gy = to_cell(spec, x, y)
    r = max(1, int(math.ceil(radius / res)))
    found = []
    for ny in range(max(0, gy - r), min(spec.height - 1, gy + r) + 1):
        row = ny * spec.width
        dy = y - (spec.origin_y + (ny + 0.5) * res)
        for nx in range(max(0, gx - r), min(spec.width - 1, gx + r) + 1):
            if data[row + nx] >= threshold:
                d = max(0.0, math.hypot(x - (spec.origin_x + (nx + 0.5) * res), dy) - res / 2)
                if d <= radius:
                    found.append(d)
    if len(found) < min_cells:
        return math.inf
    found.sort()
    return found[min_cells - 1]
