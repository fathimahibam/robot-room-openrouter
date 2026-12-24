"""Shared room geometry, target positions, camera parameters and map utilities."""
import heapq
import math

BOUNDS = (-2.5, 6.5, -3.5, 3.5)
CAM_X = 0.14
CAM_Z = 0.42
CAM_PITCH = -0.05  # negative pitch tilts upward slightly in SDF (ROS/Gazebo X-fwd, Y-left, Z-up)
CAM_HFOV = 1.047

# Rectangles are (center x, center y, width x, width y).
FURNITURE = {
    "partition_north": (2.7, 2.05, 0.12, 2.7),
    "partition_south": (2.7, -2.65, 0.12, 1.6),
    "table": (0.3, 2.25, 1.35, 0.72),
    "desk": (4.7, -2.65, 1.50, 0.72),
    "cabinet": (-1.85, 0.90, 0.60, 1.25),
    "shelf": (5.85, 2.55, 0.50, 1.45),
    "sofa": (-0.3, -2.75, 1.55, 0.76),
    "side_chair": (5.75, -1.70, 0.52, 0.52),
    "plant_west": (-1.55, 2.55, 0.42, 0.42),
}

# x, y, base height, footprint radius, supporting furniture (if any)
TARGETS = {
    "bottle": (0.62, 1.98, 0.74, 0.06, "table"),
    "book": (4.22, -2.42, 0.74, 0.12, "desk"),
    "cup": (0.08, 1.98, 0.74, 0.06, "table"),
    "chair": (4.75, 0.55, 0.0, 0.30, None),
    "ball": (1.55, -1.75, 0.0, 0.13, None),
    "plant": (5.55, -0.55, 0.0, 0.22, None),
    "desk": (4.7, -2.65, 0.0, 0.75, None),
    "sofa": (-0.3, -2.75, 0.0, 0.78, None),
    "umbrella": (-1.65, -2.45, 0.0, 0.36, None),
    "laptop": (5.16, -2.52, 0.74, 0.18, "desk"),
    "lamp": (1.02, -2.75, 0.0, 0.19, None),
    "backpack": (1.60, 2.38, 0.0, 0.22, None),
    "monitor": (4.68, -2.84, 0.74, 0.28, "desk"),
    "keyboard": (4.68, -2.48, 0.74, 0.22, "desk"),
}
HEIGHTS = {
    "bottle": 0.28, "book": 0.24, "cup": 0.10, "chair": 0.94,
    "ball": 0.24, "plant": 0.72, "desk": 0.74, "sofa": 0.84,
    "umbrella": 1.24, "laptop": 0.24, "lamp": 1.52,
    "backpack": 0.44, "monitor": 0.42, "keyboard": 0.04,
}
SIZES = {
    "bottle": (0.10, 0.10), "book": (0.18, 0.08), "cup": (0.11, 0.10),
    "chair": (0.56, 0.56), "ball": (0.24, 0.24), "plant": (0.44, 0.44),
    "desk": (1.50, 0.72), "sofa": (1.55, 0.76), "umbrella": (0.72, 0.72),
    "laptop": (0.32, 0.24), "lamp": (0.36, 0.36),
    "backpack": (0.34, 0.24), "monitor": (0.54, 0.12), "keyboard": (0.42, 0.16),
}
PATROL = [
    (0.0, -1.0),
    (1.3, 0.0),
    (3.5, 0.0),
    (4.6, -1.1),
    (3.8, 1.3),
    (0.5, 0.8),
    (-1.0, -0.8),
]


def rectangles(exclude=()):
    rects = [r for name, r in FURNITURE.items() if name not in exclude]
    for name, (x, y, _, radius, _) in TARGETS.items():
        if name not in exclude and name not in FURNITURE:
            # Skip tabletop/desk items whose support already defines their obstacle box.
            if TARGETS[name][4] is not None:
                continue
            rects.append((x, y, 2 * radius, 2 * radius))
    return rects


def free(x, y, margin=0.52, exclude=()):
    xmin, xmax, ymin, ymax = BOUNDS
    if not (xmin + margin < x < xmax - margin and
            ymin + margin < y < ymax - margin):
        return False
    return all(abs(x - cx) > sx / 2 + margin or abs(y - cy) > sy / 2 + margin
               for cx, cy, sx, sy in rectangles(exclude))


def clear_line(a, b, margin=0.52, exclude=()):
    n = max(1, math.ceil(math.dist(a, b) / 0.07))
    return all(free(a[0] + (b[0] - a[0]) * i / n,
                    a[1] + (b[1] - a[1]) * i / n, margin, exclude)
               for i in range(n + 1))


def visible(pose, target):
    x, y, yaw = pose
    tx, ty, z, _, support = TARGETS[target]
    d = math.hypot(tx - x, ty - y)
    angle = math.atan2(ty - y, tx - x) - yaw
    angle = math.atan2(math.sin(angle), math.cos(angle))
    excluded = (target, support) if support else (target,)
    center_height = z + HEIGHTS[target] / 2
    elevation = math.atan2(center_height - CAM_Z, max(0.05, d - CAM_X)) + CAM_PITCH
    return 0.25 < d < 3.4 and abs(angle) < 0.46 and abs(elevation) < 0.39 and clear_line(
        (x, y), (tx, ty), 0.02, excluded)


def escape_line(a, b, margin):
    n = max(1, math.ceil(math.dist(a, b) / 0.05))
    distance = math.dist(a, b)
    for i in range(n + 1):
        t = i / n
        clearance = min(margin, 0.22 + distance * t * 0.65)
        if not free(a[0] + (b[0] - a[0]) * t,
                    a[1] + (b[1] - a[1]) * t, clearance):
            return False
    return free(*b, margin)


def route(start, goals, margin=0.52):
    """Find a collision-free grid route to any goal, then simplify it."""
    step = 0.20
    xmin, xmax, ymin, ymax = BOUNDS

    def point(cell):
        return (xmin + cell[0] * step, ymin + cell[1] * step)

    def cell(p):
        return (round((p[0] - xmin) / step), round((p[1] - ymin) / step))

    start_cell = cell(start)
    nearby = [(start_cell[0] + i, start_cell[1] + j)
              for i in range(-5, 6) for j in range(-5, 6)]
    nearby = [c for c in nearby if escape_line(start, point(c), margin)]
    if not nearby:
        return []
    first = min(nearby, key=lambda c: math.dist(start, point(c)))
    ends = set()
    for goal in goals:
        c = cell(goal)
        if free(*point(c), margin):
            ends.add(c)
    if not ends:
        return []
    queue = [(0.0, first)]
    costs, previous = {first: 0.0}, {}
    end = None
    while queue:
        cost, current = heapq.heappop(queue)
        if cost > costs[current]:
            continue
        if current in ends:
            end = current
            break
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nxt = (current[0] + dx, current[1] + dy)
            if not clear_line(point(current), point(nxt), margin):
                continue
            new = cost + math.hypot(dx, dy)
            if new < costs.get(nxt, math.inf):
                costs[nxt], previous[nxt] = new, current
                heapq.heappush(queue, (new, nxt))
    if end is None:
        return []
    path = [point(end)]
    while end != first:
        end = previous[end]
        path.append(point(end))
    path.reverse()
    path.insert(0, start)
    simple, i = [], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not (
            escape_line(path[i], path[j], margin) if i == 0
            else clear_line(path[i], path[j], margin)
        ):
            j -= 1
        simple.append(path[j])
        i = j
    return simple


def approach_goals(target, margin=0.52):
    x, y, _, _, support = TARGETS[target]
    exclude = (target, support) if support else (target,)
    goals = []
    radii = (
        (1.15, 1.35, 1.55, 1.8) if support else
        (1.3, 1.55, 1.8, 2.0) if target in ("desk", "sofa") else
        (0.95, 1.15, 1.4, 1.6)
    )
    for radius in radii:
        for i in range(16):
            a = i * math.tau / 16
            p = (x + radius * math.cos(a), y + radius * math.sin(a))
            if free(*p, margin) and clear_line(p, (x, y), 0.02, exclude):
                goals.append(p)
    return goals
