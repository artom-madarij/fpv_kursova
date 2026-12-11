import math


def scan_min(ranges, range_min, range_max):
    best = math.inf
    for r in ranges:
        if range_min < r < range_max:
            best = min(best, r)
    return best


def sector_min(ranges, angle_min, angle_step, center, half_width, r_min, r_max):
    best = math.inf
    for i, r in enumerate(ranges):
        if not r_min < r < r_max:
            continue
        a = angle_min + i * angle_step - center
        if abs(math.atan2(math.sin(a), math.cos(a))) <= half_width:
            best = min(best, r)
    return best


def yaw_from_quaternion(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def scan_points(ranges, angle_min, angle_step, r_min, r_max, x, y, yaw):
    points = []
    for i, r in enumerate(ranges):
        if r_min < r < r_max:
            a = yaw + angle_min + i * angle_step
            points.append((x + r * math.cos(a), y + r * math.sin(a)))
    return points


def points_near_path(points, drone, path, radius, skip, ahead, step=0.1):
    poly = [drone] + list(path)
    passed = 0.0
    for a, b in zip(poly, poly[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(seg / step)))
        for s in range(1, n + 1):
            if passed + seg * s / n > ahead:
                return False
            px = a[0] + (b[0] - a[0]) * s / n
            py = a[1] + (b[1] - a[1]) * s / n
            if math.hypot(px - drone[0], py - drone[1]) < skip:
                continue
            for qx, qy in points:
                if (qx - px) ** 2 + (qy - py) ** 2 < radius * radius:
                    return True
        passed += seg
    return False
