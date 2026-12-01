"""Small, deterministic Euclidean geometry helpers (metres and radians).

No third-party geometry package is required. A user is a physical disc; collision
queries test its swept centre segment against every polygon edge.
"""

import math

EPS = 1e-9


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def wrap_angle(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def edges(polygon):
    return zip(polygon, polygon[1:] + polygon[:1])


def closest_point(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0 if length2 <= EPS * EPS else max(0, min(1, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length2))
    return a[0] + t * dx, a[1] + t * dy


def point_segment_distance(point, a, b):
    return distance(point, closest_point(point, a, b))


def _cross(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_intersect(a, b, c, d):
    c1, c2, c3, c4 = _cross(a, b, c), _cross(a, b, d), _cross(c, d, a), _cross(c, d, b)
    if ((c1 > EPS and c2 < -EPS) or (c1 < -EPS and c2 > EPS)) and ((c3 > EPS and c4 < -EPS) or (c3 < -EPS and c4 > EPS)):
        return True
    return any(abs(cross) <= EPS and point_segment_distance(p, x, y) <= EPS
               for cross, p, x, y in ((c1, c, a, b), (c2, d, a, b), (c3, a, c, d), (c4, b, c, d)))


def segment_distance(a, b, c, d):
    if segments_intersect(a, b, c, d):
        return 0.0
    return min(point_segment_distance(a, c, d), point_segment_distance(b, c, d),
               point_segment_distance(c, a, b), point_segment_distance(d, a, b))


def point_in_polygon(point, polygon):
    """Include the boundary; callers enforce clearance separately."""
    inside = False
    x, y = point
    for a, b in edges(polygon):
        if point_segment_distance(point, a, b) <= EPS:
            return True
        if (a[1] > y) != (b[1] > y):
            crossing = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if x < crossing:
                inside = not inside
    return inside


def clearance(point, border, obstacles):
    border_distance = min(point_segment_distance(point, a, b) for a, b in edges(border))
    if not point_in_polygon(point, border):
        return -border_distance
    result = border_distance
    for polygon in obstacles:
        nearest = min(point_segment_distance(point, a, b) for a, b in edges(polygon))
        if point_in_polygon(point, polygon):
            return -nearest
        result = min(result, nearest)
    return result


def segment_collision(a, b, radius, border, obstacles):
    """Return 'boundary', 'obstacle', or None for the complete swept disc.

    Touching counts as collision. This catches concave boundaries and thin walls
    even when both endpoints look valid.
    """
    if not point_in_polygon(a, border) or not point_in_polygon(b, border):
        return "boundary"
    if any(segment_distance(a, b, c, d) <= radius + EPS for c, d in edges(border)):
        return "boundary"
    for polygon in obstacles:
        if point_in_polygon(a, polygon) or point_in_polygon(b, polygon):
            return "obstacle"
        if any(segment_distance(a, b, c, d) <= radius + EPS for c, d in edges(polygon)):
            return "obstacle"
    return None


def moving_disc_collision(path_a, path_b, radius):
    """Paths contain equally timed samples, with arbitrary sample counts.

    Interpolate each polyline at their combined time knots and minimize relative
    distance on each interval. This detects users crossing between frame ends.
    """
    na, nb = len(path_a) - 1, len(path_b) - 1
    knots = sorted({i / na for i in range(na + 1)} | {i / nb for i in range(nb + 1)})

    def sample(path, count, t):
        index = min(int(t * count), count - 1)
        alpha = t * count - index
        a, b = path[index], path[index + 1]
        return a[0] + alpha * (b[0] - a[0]), a[1] + alpha * (b[1] - a[1])

    relative = []
    for t in knots:
        a, b = sample(path_a, na, t), sample(path_b, nb, t)
        relative.append((a[0] - b[0], a[1] - b[1]))
    return any(point_segment_distance((0, 0), a, b) <= radius + EPS
               for a, b in zip(relative, relative[1:]))
