"""ARC, Williams, Bera & Manocha (2021), standard-library implementation.

Primary paper: https://arxiv.org/pdf/2101.04912, sections 3.1.1 and 3.2.
Author code: https://github.com/pasumi/pasumi, pinned at commit
4f41dbed758985b7541f35aa5e94499cd89beb30, src/{arc,user_state,redirector}.cpp.

The paper's translation and rotation gains multiply *virtual* motion to obtain
physical motion (confirmed in user_state.cpp). This interface instead returns
virtual/physical ratios, so they are reciprocated, after smoothing/clamping in
the author's domain. Defaults consequently have public translation bounds
[1/1.26, 1/0.86] and rotation bounds [1/1.24, 1/0.67]. Generic options named
translation_min/max and rotation_min/max always specify PUBLIC ratio bounds.
curvature_radius defaults to the paper's 7.5 m. Positive curvature is physical
CCW rad/m (steer left), not injected visual rotation.

Explicit reproduction choices and limitations:
* Eq. (11) as printed multiplies a radius, contradicting its stated curvature
  bound. The author's set_curvature_gain resolves this: magnitude is
  min(abs(chosen signed side mismatch), 1)/7.5 rad/m. In particular, negative
  mismatches do not reverse the side selected by Eq. (10).
* Rotation follows Eqs. (12-13), including neutral for equal errors, and the
  paper's previous-gain weight 0.125. Author code instead weights the new gain
  0.125 and never updates prev_rota_gain; those differences are not copied.
* Eq. (6) zero alignment disables gains (numerical tolerance 1e-9 m), rather
  than the source code's additional 0.1 m deadband/first-global-frame rule.
* Poses are sampled before each step; the initial frame has no rotation trend
  and is neutral while turning. There is one error history per user. Translation
  and turning are separate simulator steps; turning takes precedence if both
  are requested. Smoothing is per step, not rescaled to dt.
* Rays measure from the user centre to polygon surfaces, without subtracting
  user radius. Other physical users are disk obstacles, an explicit extension.
* reset() implements section 3.2.2's 20-direction selection and Eq. (14), with
  the paper's preference for physical forward distance >= virtual distance.
  It only proposes a heading after the simulator's collision trigger. The
  paper's proactive 0.7 m threshold and animated larger-angle physical turn /
  360-degree virtual reset are NOT reproduced by this instantaneous-heading
  API. User-user resets and locally unsafe headings use the shared fallback.
"""

import math
from collections.abc import Mapping

from .geometry import (EPS, closest_point, edges, point_in_polygon,
                       segment_collision, wrap_angle)


DEFAULT_OPTIONS = {
    "translation_min": 1.0 / 1.26,
    "translation_max": 1.0 / 0.86,
    "rotation_min": 1.0 / 1.24,
    "rotation_max": 1.0 / 0.67,
    "curvature_radius": 7.5,
}


def _get(state, name, default=None):
    return state.get(name, default) if isinstance(state, Mapping) else getattr(state, name, default)


def _options(state):
    result = {**DEFAULT_OPTIONS, **(_get(state, "options", {}) or {})}
    for key in DEFAULT_OPTIONS:
        value = float(result[key])
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be finite and positive")
        result[key] = value
    for kind in ("translation", "rotation"):
        if not result[kind + "_min"] <= 1 <= result[kind + "_max"]:
            raise ValueError(f"{kind} gain bounds must bracket 1")
    return result


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def ray_distance(position, heading, border, obstacles=(), others=()):
    """Nearest nonnegative ray hit (metres); finite closed scene required.

    Polygon surfaces have zero thickness. Collinear edges, endpoint hits and
    disk tangencies count. A ray starting in an obstacle/disk has zero range.
    """
    if not border or not point_in_polygon(position, border):
        raise ValueError("ARC requires a point inside a finite closed border")
    if any(point_in_polygon(position, polygon) for polygon in obstacles):
        return 0.0
    direction = math.cos(heading), math.sin(heading)
    hits = []
    for polygon in (border, *obstacles):
        for a, b in edges(polygon):
            offset = a[0] - position[0], a[1] - position[1]
            edge = b[0] - a[0], b[1] - a[1]
            denominator = _cross(direction, edge)
            if abs(denominator) <= EPS:
                if abs(_cross(offset, direction)) <= EPS:
                    ta = offset[0] * direction[0] + offset[1] * direction[1]
                    tb = ta + edge[0] * direction[0] + edge[1] * direction[1]
                    if max(ta, tb) >= -EPS:
                        hits.append(max(0.0, min(ta, tb)))
                continue
            t = _cross(offset, edge) / denominator
            u = _cross(offset, direction) / denominator
            if t >= -EPS and -EPS <= u <= 1 + EPS:
                hits.append(max(0.0, t))
    for x, y, radius in others:
        offset = position[0] - x, position[1] - y
        c = offset[0] ** 2 + offset[1] ** 2 - radius ** 2
        if c <= EPS:
            hits.append(0.0)
            continue
        projection = offset[0] * direction[0] + offset[1] * direction[1]
        discriminant = projection ** 2 - c
        if discriminant >= -EPS:
            t = -projection - math.sqrt(max(0.0, discriminant))
            if t >= -EPS:
                hits.append(max(0.0, t))
    if not hits:
        raise ValueError("ARC ray did not intersect the finite closed environment")
    return min(hits)


def proximity(state, physical=True):
    """Eq. (3): forward, left, right distances using each space's own pose."""
    space = "physical" if physical else "virtual"
    heading = _get(state, space + "_heading")
    return tuple(ray_distance(_get(state, space + "_position"), heading + offset,
                              _get(state, space + "_border"),
                              _get(state, space + "_obstacles", ()),
                              _get(state, "others", ()) if physical else ())
                 for offset in (0.0, math.pi / 2.0, -math.pi / 2.0))


def alignment(state):
    """Eqs. (5-6), L1 alignment error in metres, never signed cancellation."""
    return math.fsum(abs(p - v) for p, v in zip(proximity(state), proximity(state, False)))


def _normal(state, reason):
    """Free-side normal of closest polygon face, independent of winding."""
    position = _get(state, "physical_position")
    border = _get(state, "physical_border")
    obstacles = _get(state, "physical_obstacles", ())
    polygons = ((border, True),) if reason == "boundary" else tuple((p, False) for p in obstacles)
    best = None
    for polygon, inward in polygons:
        signed_area = math.fsum(_cross(a, b) for a, b in edges(polygon))
        winding = 1.0 if signed_area > 0.0 else -1.0
        for a, b in edges(polygon):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = math.hypot(dx, dy)
            if length <= EPS:
                continue
            q = closest_point(position, a, b)
            distance = math.dist(position, q)
            if best is None or distance < best[0] - EPS:
                sign = winding if inward else -winding
                best = distance, (-dy * sign / length, dx * sign / length)
    return None if best is None else best[1]


class ArcController:
    """Stateful ARC controller; one instance may safely serve multiple users."""

    def __init__(self):
        self._history = {}

    def on_reset(self, state):
        """Clear this user's history after either shared or native Reset.

        A reset reorientation is not evidence about ordinary turning alignment.
        Keep notification separate from reset()'s side-effect-free proposal.
        """
        self._history.pop(_get(state, "user_id", 0), None)

    def gains(self, state):
        options = _options(state)
        physical, virtual = proximity(state), proximity(state, False)
        mismatch = tuple(p - v for p, v in zip(physical, virtual))
        loss = math.fsum(abs(value) for value in mismatch)
        key = _get(state, "user_id", 0)
        previous_loss, previous_rotation = self._history.get(key, (None, 1.0))
        gains, rotation = (1.0, 1.0, 0.0), 1.0
        if loss > EPS:
            if _get(state, "virtual_turn", 0.0):
                # Eq. (13), then paper section 3.2.1's previous-frame weight.
                target = 1.0
                if previous_loss is not None:
                    if loss > previous_loss + EPS:
                        target = 1.0 / options["rotation_max"]
                    elif loss < previous_loss - EPS:
                        target = 1.0 / options["rotation_min"]
                    rotation = 0.125 * previous_rotation + 0.875 * target
                gains = 1.0, 1.0 / rotation, 0.0
            elif _get(state, "virtual_distance", 0.0) > 0.0:
                # Eq. (9): clamp author's physical/virtual gain before inversion.
                ratio = physical[0] / virtual[0] if virtual[0] > EPS else math.inf
                author_translation = max(1.0 / options["translation_max"],
                                         min(1.0 / options["translation_min"], ratio))
                curvature = 0.0
                left, right = mismatch[1:]
                if abs(left - right) > EPS:
                    selected = left if left > right else right
                    curvature = min(abs(selected), 1.0) / options["curvature_radius"]
                    if right > left:
                        curvature = -curvature
                gains = 1.0 / author_translation, 1.0, curvature
        self._history[key] = loss, rotation
        return gains

    def reset(self, state, reason):
        """Propose section 3.2.2 heading, or None for shared safe fallback.

        Native selection adds a short swept-disc feasibility check. It filters
        impossible immediate continuation but is not a collision-free guarantee.
        """
        if reason not in ("boundary", "obstacle"):
            return None
        normal = _normal(state, reason)
        if normal is None:
            return None
        position = _get(state, "physical_position")
        border = _get(state, "physical_border")
        obstacles = _get(state, "physical_obstacles", ())
        radius = _get(state, "radius", 0.0)
        others = _get(state, "others", ())
        # Numerical/safety adaptation: verify one neutral planned step. The
        # simulator also validates the complete next motion after any reset.
        probe = max(0.05, _get(state, "virtual_distance", 0.0))
        target = proximity(state, False)[0]
        candidates = []
        for index in range(20):
            heading = index * 2.0 * math.pi / 20.0
            direction = math.cos(heading), math.sin(heading)
            if direction[0] * normal[0] + direction[1] * normal[1] <= EPS:
                continue
            end = position[0] + probe * direction[0], position[1] + probe * direction[1]
            if segment_collision(position, end, radius, border, obstacles):
                continue
            if any(math.dist(closest_point((x, y), position, end), (x, y)) <= radius + r + EPS
                   for x, y, r in others):
                continue
            distance = ray_distance(position, heading, border, obstacles, others)
            candidates.append((distance, index, heading))
        if not candidates:
            return None
        preferred = [candidate for candidate in candidates if candidate[0] >= target - EPS]
        chosen = min(preferred or candidates, key=lambda candidate: (abs(candidate[0] - target), candidate[1]))
        return wrap_angle(chosen[2])
