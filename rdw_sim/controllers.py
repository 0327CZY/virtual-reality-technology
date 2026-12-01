"""Deterministic planar RDW controllers (Python standard library only).

All returned ratios are virtual / physical. Signed curvature is physical
counter-clockwise radians per physical metre. Input coordinates are metres.
"""
from __future__ import annotations

import math
from collections.abc import Mapping, Sequence

Point = tuple[float, float]
Polygon = Sequence[Point]

DEFAULT_OPTIONS = {
    "translation_min": 0.86,
    "translation_max": 1.26,
    "rotation_min": 0.67,
    "rotation_max": 1.24,
    "curvature_radius": 7.5,
    "gradient_step": 1e-4,
    "distance_epsilon": 1e-6,
    "field_epsilon": 1e-9,
}


def _options(options: Mapping | None) -> dict:
    result = dict(DEFAULT_OPTIONS)
    result.update(options or {})
    for key in DEFAULT_OPTIONS:
        value = float(result[key])
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{key} must be finite and positive")
        result[key] = value
    for kind in ("translation", "rotation"):
        if not result[f"{kind}_min"] <= 1.0 <= result[f"{kind}_max"]:
            raise ValueError(f"{kind} gain bounds must bracket 1")
    return result


def _point(point: Sequence[float]) -> Point:
    x, y = map(float, point)
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("coordinates must be finite")
    return x, y


def _vertices(polygon: Polygon) -> tuple[Point, ...]:
    points = tuple(_point(p) for p in polygon)
    if len(points) > 1 and points[0] == points[-1]:
        points = points[:-1]
    return points


def _edges(points: Sequence[Point]):
    if len(points) >= 2:
        for a, b in zip(points, (*points[1:], points[0])):
            if a != b:
                yield a, b


def _segment_distance(point: Point, a: Point, b: Point) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    squared = dx * dx + dy * dy
    if squared == 0.0:
        return math.hypot(point[0] - a[0], point[1] - a[1])
    t = max(0.0, min(1.0, ((point[0] - a[0]) * dx +
                          (point[1] - a[1]) * dy) / squared))
    return math.hypot(point[0] - a[0] - t * dx, point[1] - a[1] - t * dy)


def _inside(point: Point, vertices: Sequence[Point]) -> bool:
    x, y = point
    inside = False
    for a, b in _edges(vertices):
        if (a[1] > y) != (b[1] > y):
            intersection = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if x < intersection:
                inside = not inside
    return inside


def _polygon_distance(point: Point, vertices: Sequence[Point]) -> float:
    if not vertices:
        return math.inf
    if _inside(point, vertices):
        return 0.0
    if len(vertices) == 1:
        return math.dist(point, vertices[0])
    return min((_segment_distance(point, a, b) for a, b in _edges(vertices)),
               default=math.dist(point, vertices[0]))


def _potential(point, border, obstacles, others, options):
    floor = options["distance_epsilon"]
    distances = [_segment_distance(point, a, b) for a, b in _edges(border)]
    distances.extend(_polygon_distance(point, polygon) for polygon in obstacles)
    for x, y, radius in others:
        distances.append(max(0.0, math.hypot(point[0] - x, point[1] - y) - radius))
    return math.fsum(1.0 / max(floor, distance) for distance in distances)


def _scene(border, obstacles, others):
    boundary = _vertices(border)
    polygons = tuple(_vertices(obstacle) for obstacle in obstacles)
    disks = []
    for x, y, radius in others:
        x, y = _point((x, y))
        radius = float(radius)
        if not math.isfinite(radius) or radius < 0.0:
            raise ValueError("other-user radius must be finite and nonnegative")
        disks.append((x, y, radius))
    return boundary, polygons, tuple(disks)


def potential(position: Point, border: Polygon, obstacles: Sequence[Polygon],
              others=(), options: Mapping | None = None) -> float:
    """Repulsive potential, with a finite floor at contact.

    Thomas & Rosenberg (2019), *A General Reactive Algorithm for Redirected
    Walking using Artificial Potential Functions*, §3 Eq. (3): one reciprocal
    nearest distance per obstacle; boundary walls are separate obstacles.
    Adaptations: polygon sides represent walls; each extra user is a disk.
    """
    config = _options(options)
    boundary, polygons, disks = _scene(border, obstacles, others)
    return _potential(_point(position), boundary, polygons, disks, config)


def negative_gradient(position: Point, border: Polygon, obstacles: Sequence[Polygon],
                      others=(), options: Mapping | None = None) -> Point:
    """Centered finite difference negative gradient (Thomas & Rosenberg, §3).

    The paper requires convex obstacles. Nearest-polygon distance also supports
    nonconvex input; per-side nonrectangular walls and disks are extensions.
    """
    config = _options(options)
    x, y = _point(position)
    boundary, polygons, disks = _scene(border, obstacles, others)
    h = config["gradient_step"]
    def at(point):
        return _potential(point, boundary, polygons, disks, config)
    gx = (at((x - h, y)) - at((x + h, y))) / (2.0 * h)
    gy = (at((x, y - h)) - at((x, y + h))) / (2.0 * h)
    if math.hypot(gx, gy) <= config["field_epsilon"]:
        return 0.0, 0.0
    return gx, gy


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _center(border: Polygon) -> Point:
    # Rectangles match the publications; bounding-box center is an explicit
    # extension for other shapes, and is not guaranteed to be obstacle-free.
    vertices = _vertices(border)
    if not vertices:
        raise ValueError("center-based controllers require a nonempty border")
    return ((min(x for x, _ in vertices) + max(x for x, _ in vertices)) / 2.0,
            (min(y for _, y in vertices) + max(y for _, y in vertices)) / 2.0)


def _orbit_direction(position: Point, heading: float, center: Point,
                     border: Polygon, options: dict) -> Point:
    """Orbit target geometry independently derived from OpenRDW S2ORedirector.

    Source: yaoling1997/OpenRDW, commit 2291fcb918f0136ce60a55d1b3448ec2d603d546,
    OpenRDW/Assets/OpenRDW/Scripts/Redirection/Redirectors/S2ORedirector.cs.
    The exact-center and on-orbit cases below resolve source degeneracies.
    """
    vertices = _vertices(border)
    width = max(x for x, _ in vertices) - min(x for x, _ in vertices)
    height = max(y for _, y in vertices) - min(y for _, y in vertices)
    default_radius = min(width, height) / 5.0 if min(width, height) <= 10.0 else 5.0
    radius = float(options.get("orbit_radius", default_radius))
    if not math.isfinite(radius) or radius <= 0.0:
        raise ValueError("orbit_radius must be finite and positive")
    dx, dy = position[0] - center[0], position[1] - center[1]
    distance = math.hypot(dx, dy)
    if distance <= options["distance_epsilon"]:
        # No radial direction exists at center. Initially continue forward;
        # subsequent positions select the usual inside-orbit targets.
        return radius * math.cos(heading), radius * math.sin(heading)
    if abs(distance - radius) <= options["distance_epsilon"]:
        candidates = ((-dy, dx), (dy, -dx))
    else:
        radial = math.atan2(dy, dx)
        offset = math.pi / 3.0 if distance < radius else math.acos(radius / distance)
        candidates = tuple((center[0] + radius * math.cos(radial + sign * offset) - position[0],
                            center[1] + radius * math.sin(radial + sign * offset) - position[1])
                           for sign in (1.0, -1.0))
    # Candidate order supplies a reproducible counter-clockwise tie break.
    return min(candidates, key=lambda vector: abs(_wrap(math.atan2(vector[1], vector[0]) - heading)))


def _steer_gains(direction: Point, heading: float, virtual_turn: float,
                 options: dict) -> tuple[float, float, float]:
    """Stateless angular/distance damping from OpenRDW SteerToRedirector.cs.

    Same pinned commit as _orbit_direction. Differences: no frame smoothing,
    speed thresholds, or per-second caps (this interface has no dt/velocity).
    Rotation ratios interpolate from neutral, preserving virtual/physical units.
    """
    translation, rotation, curvature = _toward_gains(direction, heading, virtual_turn,
                                                    options, translation=False)
    distance = math.hypot(*direction)
    if distance <= options["field_epsilon"]:
        return translation, rotation, curvature
    angle = abs(_wrap(math.atan2(direction[1], direction[0]) - heading))
    damping = min(distance / 1.25, 1.0)
    if angle < math.pi / 4.0:
        damping *= math.sin(2.0 * angle)
    return translation, 1.0 + (rotation - 1.0) * damping, curvature * damping


def _toward_gains(direction: Point, heading: float, virtual_turn: float,
                  options: dict, translation: bool) -> tuple[float, float, float]:
    if math.hypot(*direction) <= options["field_epsilon"]:
        return 1.0, 1.0, 0.0
    error = _wrap(math.atan2(direction[1], direction[0]) - heading)
    tolerance = 1e-12
    if virtual_turn:
        improving = abs(_wrap(error - virtual_turn)) < abs(error) - tolerance
        gain = options["rotation_min"] if improving else options["rotation_max"]
        return 1.0, gain, 0.0
    gain = options["translation_max"] if translation and math.cos(error) < -tolerance else 1.0
    # Physical CCW curvature has opposite sign to injected visual rotation.
    # A directly opposite target has no preferred side; choose CCW deterministically.
    side = math.pi if abs(error + math.pi) <= tolerance else error
    curvature = (0.0 if abs(error) <= tolerance else
                 math.copysign(1.0 / options["curvature_radius"], side))
    return gain, 1.0, curvature


def p2r_gains_and_direction(position: Point, heading: float, border: Polygon,
                            obstacles: Sequence[Polygon], virtual_turn: float,
                            others=(), options: Mapping | None = None):
    """Evaluate one APF gradient and return both original P2R gains and force.

    Shared with curvature extensions so they can preserve the exact baseline
    translation/rotation rules without repeating the expensive field estimate.
    """
    config = _options(options)
    position = _point(position)
    heading, virtual_turn = float(heading), float(virtual_turn)
    if not math.isfinite(heading) or not math.isfinite(virtual_turn):
        raise ValueError("heading and virtual_turn must be finite")
    direction = negative_gradient(position, border, obstacles, others, config)
    return _toward_gains(direction, heading, virtual_turn, config, translation=True), direction


def calculate_gains(method: str, position: Point, heading: float, border: Polygon,
                    obstacles: Sequence[Polygon], virtual_turn: float, others=(),
                    options: Mapping | None = None) -> tuple[float, float, float]:
    """Return ``(virtual/physical translation, virtual/physical rotation, curvature)``.

    P2R threshold source: Thomas & Rosenberg (2019), §3 and §5.2 (R=7.5 m).
    Convention adaptation: their minimum translation slows physical walking and
    maximum rotation favors physical turning toward the force. With this module's
    virtual/physical ratios, these behaviors require translation_max and
    rotation_min respectively. Numeric gain labels are therefore not copied.
    """
    method = method.lower()
    if method == "none":
        return 1.0, 1.0, 0.0
    method_options = dict(options or {})
    if method in ("s2c", "s2o"):
        # Azmandian et al. (2015), Physical Space Requirements for Redirected
        # Walking: How Size and Shape Affect Performance, §4.1.1.
        method_options = {"rotation_min": 0.85, "rotation_max": 1.3, **method_options}
    config = _options(method_options)
    position = _point(position)
    heading, virtual_turn = float(heading), float(virtual_turn)
    if not math.isfinite(heading) or not math.isfinite(virtual_turn):
        raise ValueError("heading and virtual_turn must be finite")
    if method == "p2r":
        return p2r_gains_and_direction(position, heading, border, obstacles,
                                       virtual_turn, others, config)[0]
    if method in ("s2c", "s2o"):
        center = _center(border)
        to_center = center[0] - position[0], center[1] - position[1]
        if method == "s2o":
            direction = _orbit_direction(position, heading, center, border, config)
        else:
            direction = to_center
            if math.hypot(*direction) > config["field_epsilon"]:
                error = _wrap(math.atan2(direction[1], direction[0]) - heading)
                if abs(error) >= math.radians(160.0):
                    # OpenRDW S2CRedirector.cs, same pinned commit. Stateless
                    # adaptation: recompute the lateral 4m target each call;
                    # original retains its world position until leaving 160°.
                    side = 1.0 if abs(error + math.pi) < 1e-12 else math.copysign(1.0, error)
                    direction = (4.0 * math.cos(heading + side * math.pi / 2.0),
                                 4.0 * math.sin(heading + side * math.pi / 2.0))
        gains = _steer_gains(direction, heading, virtual_turn, config)
        if config.get("center_translation", False) and not virtual_turn:
            # Azmandian et al. §4.1.1 CTG: visual translation scales up when
            # walking away from center; magnitude is configurable here.
            dot = to_center[0] * math.cos(heading) + to_center[1] * math.sin(heading)
            return (config["translation_max"] if dot < -1e-12 else 1.0), gains[1], gains[2]
        return gains
    raise ValueError(f"unknown controller: {method!r}")
