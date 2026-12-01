"""Continuous bounded APF curvature with time and physical-distance limits.

This is an original P2R extension, not a reproduction of Sakono et al. (2021),
doi:10.1109/TVCG.2021.3106501. That work motivates continuous curvature; the
angular target and first-order filter below are local design choices. All
defaults were specified before evaluating this controller on the holdout set.
An earlier neutral-start sine target was rejected on development only: 22
resets, total variation 5.9534717322, including zero steering in the symmetric
head-on case. This motivated preserving the P2R side and segment initialization.
Development-only design comparison: A used tanh(error/15deg) and rear-side
hysteresis (21 resets, total variation 3.1354752733); B uses full-amplitude
front/rear hysteresis (20 resets, total variation 2.5628093155). B was selected
by fewer resets, then lower variation, subject to variation below P2R and old
risk-EMA and at least 50 percent steering retention. Parameters stayed fixed.
Translation and rotation retain the original P2R commands for a clean ablation.
"""
from __future__ import annotations

import math

from .controllers import p2r_gains_and_direction
from .smoothing import _get


# Units: angle rad; time s; distance physical m; rates rad/(m*s), rad/m**2.
DEFAULT_CONTINUOUS_OPTIONS = {
    "continuous_transition_angle": math.radians(15.0),
    "continuous_time_constant": .25,
    "continuous_distance_constant": .25,
    "continuous_time_rate": .4,
    "continuous_distance_rate": .4,
}


def curvature_target(direction, heading, radius=7.5, transition_angle=math.radians(15.0),
                     preferred_side=0.0):
    """Full-amplitude hysteretic target; exact opposition uses P2R's tie-break.

    Within transition_angle of either alignment or +/-pi a remembered side
    avoids perturbation-induced flips. Exiting these bands restores the current
    angular side, allowing sustained opposite-side demands to reverse steering.
    This target can jump at a hysteresis boundary; the applied
    curvature stays continuous within walking segments through slew limiting.
    A zero APF vector also yields zero, with no retained or invented direction.
    """
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("curvature radius must be finite and positive")
    if not math.isfinite(transition_angle) or not 0 < transition_angle <= math.pi / 2:
        raise ValueError("continuous_transition_angle must be in (0, pi/2]")
    length = math.hypot(*direction)
    if length == 0:
        return 0.0
    error = (math.atan2(direction[1], direction[0]) - heading + math.pi) % (2 * math.pi) - math.pi
    if abs(error + math.pi) <= 1e-12:
        error = math.pi
    if preferred_side and (abs(error) <= transition_angle or abs(error) >= math.pi - transition_angle):
        return math.copysign(1.0 / radius, preferred_side)
    return math.copysign(1.0 / radius, error) if error else 0.0


class ContinuousCurvatureP2RController:
    """Run-local, per-user filter; never bypasses either finite slew limit.

    With fixed gain options, physical distance ds and frame time dt,
    q=min(dt/tau, ds/length).
    The exponential target update is then clipped to
    |delta k| <= min(time_rate*dt, distance_rate*ds). Before slew clipping the
    exponential is subdivision-invariant for constant target and speed. In-place
    turns and Reset clear walking history; the next walking segment initializes
    from the original P2R command. No distance means no filter advance.
    Mode boundaries and Reset are discrete events, not continuity guarantees.
    """

    def __init__(self):
        self._history = {}
        self.last_diagnostics = {}

    def on_reset(self, state):
        self._history.pop(_get(state, "user_id", 0), None)

    def gains(self, state):
        options = _get(state, "options", {})
        config = {key: float(options.get(key, value)) for key, value in DEFAULT_CONTINUOUS_OPTIONS.items()}
        if any(not math.isfinite(value) or value <= 0 for value in config.values()):
            raise ValueError("continuous curvature parameters must be finite and positive")
        if config["continuous_transition_angle"] > math.pi / 2:
            raise ValueError("continuous_transition_angle must be in (0, pi/2]")
        dt = float(_get(state, "dt"))
        virtual_distance = float(_get(state, "virtual_distance", 0.0))
        if not math.isfinite(dt) or dt <= 0 or not math.isfinite(virtual_distance) or virtual_distance < 0:
            raise ValueError("dt must be positive and virtual_distance nonnegative, both finite")
        user_id = _get(state, "user_id", 0)
        raw, direction = p2r_gains_and_direction(_get(state, "physical_position"),
                              _get(state, "physical_heading"), _get(state, "physical_border"),
                              _get(state, "physical_obstacles", ()), _get(state, "virtual_turn", 0),
                              _get(state, "others", ()), options)
        if _get(state, "virtual_turn", 0):
            self._history.pop(user_id, None)
            self.last_diagnostics = {"user_id": user_id, "mode": "turn", "target_curvature": 0.0}
            return raw
        segment_start = user_id not in self._history
        previous, preferred_side = self._history.get(user_id, (raw[2], raw[2]))
        target = curvature_target(direction, _get(state, "physical_heading"),
                                  float(options.get("curvature_radius", 7.5)),
                                  config["continuous_transition_angle"], preferred_side)
        physical_distance = virtual_distance / raw[0]
        progress = min(dt / config["continuous_time_constant"],
                       physical_distance / config["continuous_distance_constant"])
        alpha = -math.expm1(-progress)
        limit = min(config["continuous_time_rate"] * dt,
                    config["continuous_distance_rate"] * physical_distance)
        change = max(-limit, min(limit, alpha * (target - previous)))
        curvature = previous + change
        # A changed configured radius must also respect the current gain bound.
        bound = 1.0 / float(options.get("curvature_radius", 7.5))
        curvature = max(-bound, min(bound, curvature))
        side = math.copysign(1.0, target) if target else preferred_side
        self._history[user_id] = curvature, side
        self.last_diagnostics = {"user_id": user_id, "mode": "walk", "target_curvature": target,
                                 "physical_distance": physical_distance, "alpha": alpha,
                                 "curvature_change_limit": limit, "curvature": curvature,
                                 "preferred_side": side, "segment_start": segment_start,
                                 "raw_curvature": raw[2]}
        return raw[0], raw[1], curvature
