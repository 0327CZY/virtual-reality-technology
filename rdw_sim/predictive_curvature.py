"""Slew-aware receding-horizon curvature control (an original project method).

This is NOT a reproduction, or a claim to invent predictive RDW. Planning RDW
with MPC appears in Nescher, Huang & Kunz (2014), doi:10.1109/3DUI.2014.6798851.
Hirt et al. (2024), doi:10.3389/frvir.2024.1259429, already score predicted
paths with APF, orientation and action/reset costs. Our testable design is the
combination of a physically bounded curvature-slew rollout, swept-disc first
contact and clearance costs, a curvature-switch penalty, and past-observation
velocity estimates for other walkers. No future POI or virtual route is read.
Translation and in-place rotation use the unchanged P2R rules. The simulator's
common Reset is unchanged. The model is deliberately local: constant current
walking speed, a constant candidate curvature target, and linear peer motion;
its predictions are estimates, not guarantees of future collision avoidance.
The predictive branch targets complex spaces: when there are no physical
obstacles and no other users, gains are exactly the existing continuous P2R.
All defaults were chosen using only the original six development scenarios.
The complete v0/v1/v2/v3 results and source snapshots are preserved under
rdw_results/predictive_dev_v*. Weight 4 was selected over 1 and 2 because it
preserved P2R's total reset count while reducing variation below continuous P2R.
"""
from __future__ import annotations

import math

from .controllers import p2r_gains_and_direction
from .continuous_curvature import ContinuousCurvatureP2RController
from .geometry import clearance, point_segment_distance, segment_collision
from .smoothing import _get


DEFAULT_PREDICTIVE_OPTIONS = {
    "predictive_horizon": 6.0,
    "predictive_steps": 12,
    "predictive_replan_interval": .3,
    "predictive_time_rate": .4,
    "predictive_distance_rate": .4,
    "predictive_switch_weight": 4.0,
    "predictive_clearance_weight": 1.0,
    "predictive_collision_weight": 20.0,
    "predictive_peer_prediction_time": 2.0,
    "predictive_peer_speed_limit": 2.5,
}


def slew_curvature(previous, target, dt, distance, time_rate, distance_rate):
    """The same time AND physical-distance bounded update in model and action."""
    limit = min(time_rate * dt, distance_rate * distance)
    return previous + max(-limit, min(limit, target - previous))


def _arc_step(position, heading, length, curvature):
    half = length * curvature / 2
    chord = length * (math.sin(half) / half if half else 1.)
    angle = heading + half
    return (position[0] + chord * math.cos(angle),
            position[1] + chord * math.sin(angle)), heading + 2 * half


def _config(options):
    result = {key: float(options.get(key, value))
              for key, value in DEFAULT_PREDICTIVE_OPTIONS.items()}
    for key, value in result.items():
        if not math.isfinite(value) or value < 0 or (value == 0 and key not in
                ("predictive_switch_weight", "predictive_clearance_weight",
                 "predictive_peer_prediction_time")):
            raise ValueError(f"{key} must be finite and positive (cost weights may be zero)")
    steps = result["predictive_steps"]
    if not steps.is_integer() or not 2 <= steps <= 120:
        raise ValueError("predictive_steps must be an integer in [2, 120]")
    result["predictive_steps"] = int(steps)
    return result


class PredictiveCurvatureController:
    """Run-local, per-user MPC with bounded continuous walking curvature.

    Replan at most every 0.3 s, hold the selected target between plans, and
    execute one bounded-slew step each frame. Rollout substeps are no coarser
    than the observed dt (at least predictive_steps). Candidate targets are -K, -K/2,
    0, K/2, K and the previous target. Score = mean inverse clearance +
    collision_weight*(1-first_contact/horizon) + switch_weight*((q-k)/K)^2.
    Exact-score ties keep the old target, then the P2R target, then CCW.
    predictive_peer_prediction_time=0 is the predeclared stationary-peer
    ablation: peers remain collision objects, but history adds no extrapolation.
    Turns/Reset start a fresh walking segment; continuity is only promised
    inside walking segments. No distance means no curvature advance.
    """

    def __init__(self):
        self._history = {}
        self._peer_history = {}
        self._fallback = ContinuousCurvatureP2RController()
        self.last_diagnostics = {}

    def on_reset(self, state):
        user_id = _get(state, "user_id", 0)
        self._history.pop(user_id, None)
        self._peer_history.pop(user_id, None)
        self._fallback.on_reset(state)

    def _peers(self, user_id, others, dt, config):
        """Associate discs by nearest unused previous position, without IDs.

        ControlState supplies no peer IDs or velocity. Association is ambiguous
        at crossings; unmatched/implausible observations assume stationary
        peers. A hard speed cap bounds spurious estimates. No shared user
        history is mutated during another user's gains call.
        """
        previous = list(self._peer_history.get(user_id, ()))
        self._peer_history[user_id] = tuple(others)
        result = []
        for x, y, radius in others:
            velocity = (0., 0.)
            if previous:
                index = min(range(len(previous)), key=lambda i:
                            (x - previous[i][0]) ** 2 + (y - previous[i][1]) ** 2)
                old = previous.pop(index)
                dx, dy = x - old[0], y - old[1]
                speed = math.hypot(dx, dy) / dt
                if speed <= config["predictive_peer_speed_limit"]:
                    velocity = dx / dt, dy / dt
            result.append((x, y, radius, *velocity))
        return result

    @staticmethod
    def _score(state, previous, target, speed, peers, config, bound):
        horizon = config["predictive_horizon"]
        # Never integrate the slew in a block coarser than the actual frame.
        # Constant speed/target/peer motion are local prediction assumptions.
        steps = max(config["predictive_steps"], math.ceil(horizon / float(_get(state, "dt"))))
        step = horizon / steps
        length = speed * step
        position, heading = _get(state, "physical_position"), _get(state, "physical_heading")
        border, obstacles = _get(state, "physical_border"), _get(state, "physical_obstacles", ())
        radius = float(_get(state, "radius", .2))
        k, inverse_clearance, first_contact, minimum_clearance = previous, 0., horizon, math.inf
        for i in range(steps):
            k = slew_curvature(k, target, step, length,
                               config["predictive_time_rate"], config["predictive_distance_rate"])
            point, next_heading = _arc_step(position, heading, length, k)
            # Inflating the chord by the arc's maximum sagitta gives a
            # conservative swept-disc check between the coarse model samples.
            sagitta = abs(k) * length * length / 8
            collision = bool(segment_collision(position, point, radius + sagitta, border, obstacles))
            gap = clearance(point, border, obstacles) - radius
            old_t = min(i * step, config["predictive_peer_prediction_time"])
            new_t = min((i + 1) * step, config["predictive_peer_prediction_time"])
            for x, y, other_radius, vx, vy in peers:
                a = position[0] - x - vx * old_t, position[1] - y - vy * old_t
                b = point[0] - x - vx * new_t, point[1] - y - vy * new_t
                separation = point_segment_distance((0., 0.), a, b) - radius - other_radius
                collision |= separation <= sagitta
                gap = min(gap, separation)
            minimum_clearance = min(minimum_clearance, gap)
            inverse_clearance += 1 / max(.05, gap + .25)
            if collision:
                first_contact = i * step
                # Unreachable portions of this trajectory carry the contact
                # cost; do not integrate geometric clearance outside the room.
                inverse_clearance += (steps - i - 1) / .25
                break
            position, heading = point, next_heading
        switch = ((target - previous) / bound) ** 2
        score = (config["predictive_clearance_weight"] * inverse_clearance / steps
                 + config["predictive_collision_weight"] * (1 - first_contact / horizon)
                 + config["predictive_switch_weight"] * switch)
        return score, first_contact, minimum_clearance

    def gains(self, state):
        options = _get(state, "options", {})
        config = _config(options)
        dt = float(_get(state, "dt"))
        virtual_distance = float(_get(state, "virtual_distance", 0.))
        if not math.isfinite(dt) or dt <= 0 or not math.isfinite(virtual_distance) or virtual_distance < 0:
            raise ValueError("dt must be positive and virtual_distance nonnegative, both finite")
        if not _get(state, "physical_obstacles", ()) and not _get(state, "others", ()):
            # The project hypothesis concerns obstacle and multi-user spaces.
            # Preserve the established continuous policy in simple empty rooms.
            user_id = _get(state, "user_id", 0)
            if user_id in self._history and not _get(state, "virtual_turn", 0.):
                previous, previous_target, _ = self._history[user_id]
                # If peers appear/disappear, preserve the applied curvature
                # when entering the fallback instead of reviving stale history.
                self._fallback._history[user_id] = (previous, previous_target)
            result = self._fallback.gains(state)
            if _get(state, "virtual_turn", 0.):
                self._history.pop(user_id, None)
            else:
                self._history[user_id] = (result[2], self._fallback.last_diagnostics["target_curvature"], math.inf)
            self.last_diagnostics = dict(self._fallback.last_diagnostics, predictive_active=False)
            return result
        raw, _ = p2r_gains_and_direction(_get(state, "physical_position"),
                    _get(state, "physical_heading"), _get(state, "physical_border"),
                    _get(state, "physical_obstacles", ()), _get(state, "virtual_turn", 0.),
                    _get(state, "others", ()), options)
        bound = 1 / float(options.get("curvature_radius", 7.5))
        user_id = _get(state, "user_id", 0)
        peers = self._peers(user_id, _get(state, "others", ()), dt, config)
        if _get(state, "virtual_turn", 0.):
            self._history.pop(user_id, None)
            self.last_diagnostics = {"user_id": user_id, "mode": "turn", "target_curvature": 0.}
            return raw
        segment_start = user_id not in self._history
        previous, target, age = self._history.get(user_id, (raw[2], raw[2], math.inf))
        previous = max(-bound, min(bound, previous))
        physical_distance = virtual_distance / raw[0]
        replanned = physical_distance > 0 and age + 1e-12 >= config["predictive_replan_interval"]
        detail = None
        if replanned:
            targets = set((-bound, -.5 * bound, 0., .5 * bound, bound,
                           max(-bound, min(bound, target))))
            candidates = []
            for candidate in targets:
                score, contact, gap = self._score(state, previous, candidate,
                              physical_distance / dt, peers, config, bound)
                candidates.append((score, abs(candidate - target), abs(candidate - raw[2]),
                                   -candidate, candidate, contact, gap))
            detail = min(candidates)
            target, age = detail[4], 0.
        k = slew_curvature(previous, target, dt, physical_distance,
                           config["predictive_time_rate"], config["predictive_distance_rate"])
        self._history[user_id] = k, target, age + dt
        self.last_diagnostics = {"user_id": user_id, "mode": "walk", "segment_start": segment_start,
            "predictive_active": True,
            "replanned": replanned, "target_curvature": target, "curvature": k,
            "physical_distance": physical_distance, "raw_curvature": raw[2],
            "predicted_score": detail[0] if detail else None,
            "predicted_contact_time": detail[5] if detail else None,
            "predicted_minimum_clearance": detail[6] if detail else None,
            "peer_velocities": [(p[3], p[4]) for p in peers]}
        return raw[0], raw[1], k
