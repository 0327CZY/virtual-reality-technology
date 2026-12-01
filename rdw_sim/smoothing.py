"""Ordinary EMA and risk-gated EMA ablation over the same P2R commands.

This is an original gain-filter experiment, not a paper reproduction. Related
work: Hirt et al. (2024), doi:10.3389/frvir.2024.1259429 smooth observed HMD
trajectories for prediction, rather than the gains filtered here. Dong et al.
(2020), doi:10.1109/VR46266.2020.00033 model moving users using dynamic APFs;
our conservative proximity gate does not predict other users' velocities.
"""
from __future__ import annotations

import math
from collections.abc import Mapping

from .controllers import calculate_gains
from .geometry import edges, point_segment_distance


def _get(state, key, default=None):
    return state.get(key, default) if isinstance(state, Mapping) else getattr(state, key, default)


def _circle_entry(position, forward, center, radius):
    dx, dy = center[0] - position[0], center[1] - position[1]
    squared = dx * dx + dy * dy
    if squared <= radius * radius:
        return 0.0
    along = dx * forward[0] + dy * forward[1]
    discriminant = radius * radius - (squared - along * along)
    if along < 0 or discriminant < 0:
        return math.inf
    return max(0.0, along - math.sqrt(max(0.0, discriminant)))


def _capsule_entry(position, forward, a, b, radius):
    """First nonnegative ray distance to a segment expanded by a circular body."""
    if point_segment_distance(position, a, b) <= radius:
        return 0.0
    result = min(_circle_entry(position, forward, a, radius),
                 _circle_entry(position, forward, b, radius))
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length <= 1e-12:
        return result
    tangent = dx / length, dy / length
    normal = -tangent[1], tangent[0]
    perpendicular_speed = forward[0] * normal[0] + forward[1] * normal[1]
    offset = (position[0] - a[0]) * normal[0] + (position[1] - a[1]) * normal[1]
    if abs(perpendicular_speed) > 1e-12:
        for side in (-radius, radius):
            travel = (side - offset) / perpendicular_speed
            if travel < 0:
                continue
            hit = position[0] + travel * forward[0], position[1] + travel * forward[1]
            projection = (hit[0] - a[0]) * tangent[0] + (hit[1] - a[1]) * tangent[1]
            if 0 <= projection <= length:
                result = min(result, travel)
    return result


def risk_diagnostics(state):
    """Current-heading swept-disc free distance; proximity for moving users.

    Others contain positions and radii only. The additional isotropic proximity
    gate reacts to possible crossing traffic without inventing velocities/TTC.
    The gate is a lag-reduction heuristic, not a collision-safety certificate.
    """
    position = _get(state, "physical_position")
    heading = _get(state, "physical_heading")
    radius = _get(state, "radius", .2)
    forward = math.cos(heading), math.sin(heading)
    ahead = math.inf
    polygons = (_get(state, "physical_border"),) + tuple(_get(state, "physical_obstacles", ()))
    for polygon in polygons:
        for a, b in edges(polygon):
            ahead = min(ahead, _capsule_entry(position, forward, a, b, radius))
    dynamic_gap = math.inf
    for x, y, other_radius in _get(state, "others", ()):
        combined = radius + other_radius
        dynamic_gap = min(dynamic_gap, max(0.0, math.dist(position, (x, y)) - combined))
        ahead = min(ahead, _circle_entry(position, forward, (x, y), combined))
    clamp = lambda value: max(0.0, min(1.0, value))
    return {"forward_clearance": ahead if math.isfinite(ahead) else None,
            "nearest_user_clearance": dynamic_gap if math.isfinite(dynamic_gap) else None,
            "risk": max(clamp((2.0 - ahead) / 1.5), clamp((1.5 - dynamic_gap) / 1.2))}


class SmoothedP2RController:
    """Dimension-separated filters with identical 0.25s EMA in both ablations.

    At risk=1 the risk-aware filter bypasses smoothing and responds immediately
    to raw APF. Each mode starts from neutral, so turning never inherits walking
    curvature and a later walking phase does not reuse a stale curvature sign.
    Reset removes that user's state. ``last_diagnostics`` supports logging.
    """

    def __init__(self, risk_aware=False):
        self.risk_aware = bool(risk_aware)
        self._history = {}
        self.last_diagnostics = {}

    def on_reset(self, state):
        self._history.pop(_get(state, "user_id", 0), None)

    def gains(self, state):
        user_id = _get(state, "user_id", 0)
        options = _get(state, "options", {})
        dt = float(_get(state, "dt"))
        tau = float(options.get("smoothing_time_constant", .25))
        if not math.isfinite(dt) or dt <= 0 or not math.isfinite(tau) or tau <= 0:
            raise ValueError("dt and smoothing_time_constant must be finite and positive")
        raw = calculate_gains("p2r", _get(state, "physical_position"),
                              _get(state, "physical_heading"), _get(state, "physical_border"),
                              _get(state, "physical_obstacles", ()), _get(state, "virtual_turn", 0),
                              _get(state, "others", ()), options)
        mode = "turn" if _get(state, "virtual_turn", 0) else "walk"
        history_mode, previous = self._history.get(user_id, (mode, (1.0, 1.0, 0.0)))
        if history_mode != mode:
            previous = (1.0, 1.0, 0.0)
        base_alpha = -math.expm1(-dt / tau)
        diagnostic = risk_diagnostics(state)
        alpha = base_alpha + diagnostic["risk"] * (1 - base_alpha) if self.risk_aware else base_alpha
        # Each channel retains its own physical unit; never norm/mix gains.
        filtered = raw if alpha == 1.0 else tuple(old + alpha * (target - old) for old, target in zip(previous, raw))
        result = (1.0, filtered[1], 0.0) if mode == "turn" else (filtered[0], 1.0, filtered[2])
        self._history[user_id] = mode, result
        self.last_diagnostics = {**diagnostic, "alpha": alpha, "base_alpha": base_alpha,
                                 "risk_aware": self.risk_aware, "mode": mode, "user_id": user_id}
        return result
