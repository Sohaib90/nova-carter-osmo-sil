"""2D geometry for the SIL judge: clearance between the robot footprint and obstacle boxes (pure Python)."""
from __future__ import annotations

import math

Point = tuple[float, float]


def footprint_polygon(x: float, y: float, yaw: float, fp: dict) -> list[Point]:
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(fp["x_max"], fp["y_max"]), (fp["x_min"], fp["y_max"]), (fp["x_min"], fp["y_min"]), (fp["x_max"], fp["y_min"])]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in corners]


def box_polygon(center, size) -> list[Point]:
    cx, cy = center[0], center[1]
    hx, hy = size[0] / 2, size[1] / 2
    return [(cx + hx, cy + hy), (cx - hx, cy + hy), (cx - hx, cy - hy), (cx + hx, cy - hy)]


def _seg_point_dist(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _overlap(p: list[Point], q: list[Point]) -> bool:
    """Separating-axis test for two convex polygons."""
    for poly in (p, q):
        for i in range(len(poly)):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % len(poly)]
            nx, ny = y2 - y1, x1 - x2
            pa = [nx * x + ny * y for x, y in p]
            qa = [nx * x + ny * y for x, y in q]
            if max(pa) < min(qa) or max(qa) < min(pa):
                return False
    return True


def polygon_distance(p: list[Point], q: list[Point]) -> float:
    """0 if the convex polygons touch/overlap, else the minimum distance between them."""
    if _overlap(p, q):
        return 0.0
    d = math.inf
    for a, b in ((p, q), (q, p)):
        for i in range(len(b)):
            for pt in a:
                d = min(d, _seg_point_dist(pt, b[i], b[(i + 1) % len(b)]))
    return d


def cross_track_error(x: float, y: float, path: list[Point]) -> float:
    return min(_seg_point_dist((x, y), path[i], path[i + 1]) for i in range(len(path) - 1))
