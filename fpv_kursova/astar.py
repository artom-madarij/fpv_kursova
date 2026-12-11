import heapq


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(grid, start, goal, unknown_cost=1.5, w=1.0):
    if not grid.is_free(*start) or not grid.is_free(*goal):
        return [], 0
    if start == goal:
        return [start], 1

    width, height = grid.spec.width, grid.spec.height
    cells = grid.cells
    start_i = start[1] * width + start[0]
    goal_i = goal[1] * width + goal[0]
    g = [float("inf")] * (width * height)
    parent = [-1] * (width * height)
    closed = bytearray(width * height)
    g[start_i] = 0.0
    heap = [(w * manhattan(start, goal), start_i)]
    expanded = 0

    while heap:
        _, cur = heapq.heappop(heap)
        if closed[cur]:
            continue
        closed[cur] = 1
        expanded += 1
        if cur == goal_i:
            path = []
            while cur != -1:
                path.append((cur % width, cur // width))
                cur = parent[cur]
            return path[::-1], expanded

        cx, cy = cur % width, cur // width
        for nx, ny in ((cx - 1, cy), (cx + 1, cy), (cx, cy - 1), (cx, cy + 1)):
            if not (0 <= nx < width and 0 <= ny < height):
                continue
            n = ny * width + nx
            v = cells[n]
            if closed[n] or v >= grid.threshold or (v < 0 and not grid.allow_unknown):
                continue
            cost = g[cur] + (unknown_cost if v < 0 else 1.0)
            if cost < g[n]:
                g[n] = cost
                parent[n] = cur
                heapq.heappush(heap, (cost + w * manhattan((nx, ny), goal), n))
    return [], expanded
