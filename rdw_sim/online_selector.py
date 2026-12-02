"""Online safety arbitration between APF-S2T and P2R, with bounded lookahead.

Finite-horizon safety prediction is inspired by Nescher et al. (3DUI 2014),
doi:10.1109/3DUI.2014.6798851. SRC (TVCG 2024),
doi:10.1109/TVCG.2024.3372056, already studies controller switching; this
original geometric arbiter is not its reinforcement-learning algorithm.

The horizon holds each proposed gain constant and extrapolates measured peer
velocities; it never simulates the remaining scenario or reads route outcomes.
"""
from __future__ import annotations

import copy
import math

from .controllers import calculate_gains
from .geometry import clearance, distance, point_segment_distance, segment_collision


DEFAULT_SETTINGS = {
    "version": 1,
    "horizon_seconds": 4.0,
    "prediction_samples": 12,
    "decision_interval_seconds": .3,
    "safety_margin_metres": .75,
    "switch_tolerance": .12,
    "apf_preference": .04,
    "max_peer_speed": 3.0,
}


def _bounded(gains):
    limits = ((.86, 1.26), (.85, 1.24), (-1/7.5, 1/7.5))
    return tuple(max(a, min(b, v)) for v, (a, b) in zip(gains, limits))


def _point_on_arc(position, heading, length, curvature):
    turn = curvature * length
    if abs(turn) < 1e-10:
        return position[0] + length*math.cos(heading), position[1] + length*math.sin(heading)
    half = turn / 2
    chord = length * math.sin(half) / half
    return position[0] + chord*math.cos(heading+half), position[1] + chord*math.sin(heading+half)


def predict_safety(state, gains, velocities, settings):
    """Score a constant-gain arc; swept collision checks include chord sagitta."""
    horizon, count = settings["horizon_seconds"], settings["prediction_samples"]
    speed = state.virtual_distance / max(state.dt, 1e-9) / gains[0]
    ds = speed * horizon / count
    inflation = ds * abs(gains[2]*ds) / 8
    prior = state.physical_position
    minimum, margin_sum, contact = math.inf, 0.0, 1.0
    for index in range(1, count+1):
        t = horizon * index / count
        point = _point_on_arc(state.physical_position, state.physical_heading, speed*t, gains[2])
        free = clearance(point, state.physical_border, state.physical_obstacles) - state.radius
        collision = bool(segment_collision(prior, point, state.radius+inflation,
                                           state.physical_border, state.physical_obstacles))
        for peer, velocity in zip(state.others, velocities):
            start = (peer[0]+velocity[0]*(t-horizon/count), peer[1]+velocity[1]*(t-horizon/count))
            end = (peer[0]+velocity[0]*t, peer[1]+velocity[1]*t)
            a, b = (prior[0]-start[0], prior[1]-start[1]), (point[0]-end[0], point[1]-end[1])
            gap = point_segment_distance((0, 0), a, b) - state.radius - peer[2] - inflation
            free = min(free, gap)
            collision = collision or gap <= 0
        minimum = min(minimum, free)
        if collision:
            contact = (index-1)/count
            break
        margin_sum += max(0.0, min(1.0, free/settings["safety_margin_metres"]))
        prior = point
    utility = 2*contact + margin_sum/count
    return {"utility": utility, "first_contact_fraction": contact,
            "minimum_clearance_metres": minimum, "evaluated_samples": index}


class OnlineAdaptiveController:
    """Default APF; switch only when another suggestion has a safety advantage."""

    def __init__(self, settings=None):
        self.settings = copy.deepcopy(DEFAULT_SETTINGS if settings is None else settings)
        for key in ("horizon_seconds", "decision_interval_seconds", "safety_margin_metres", "max_peer_speed"):
            value = self.settings[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(key+" must be finite and positive")
        for key in ("switch_tolerance", "apf_preference"):
            value = self.settings[key]
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError(key+" must be finite and nonnegative")
        n = self.settings["prediction_samples"]
        if isinstance(n, bool) or not isinstance(n, int) or not 2 <= n <= 100:
            raise ValueError("prediction_samples must be an integer from 2 to 100")
        self._users, self._apf = {}, {}
        self._stats = dict(decisions=0, switches=0, reset_notifications=0,
                           candidate_calls={"apf_s2t": 0, "p2r": 0},
                           selected_frames={"apf_s2t": 0, "p2r": 0},
                           predicted_samples=0, rescue_decisions=0, advantage_sum=0.0)
        self.last_decisions = {}

    def _controller(self, state):
        if state.radius not in self._apf:
            from .apf_s2t import ApfS2TController
            self._apf[state.radius] = ApfS2TController()
        return self._apf[state.radius]

    def _gains(self, method, state):
        self._stats["candidate_calls"][method] += 1
        if method == "apf_s2t":
            return _bounded(self._controller(state).gains(state))
        return _bounded(calculate_gains("p2r", state.physical_position, state.physical_heading,
                                       state.physical_border, state.physical_obstacles,
                                       state.virtual_turn, state.others, state.options))

    def gains(self, state):
        user = self._users.setdefault(state.user_id, dict(selected="apf_s2t", elapsed=math.inf, peers=None))
        previous = user["peers"]
        velocities = []
        for index, peer in enumerate(state.others):
            vx = vy = 0.0
            if previous is not None and len(previous) == len(state.others):
                vx, vy = (peer[0]-previous[index][0])/state.dt, (peer[1]-previous[index][1])/state.dt
                speed = math.hypot(vx, vy)
                if speed > self.settings["max_peer_speed"]:
                    vx, vy = vx*self.settings["max_peer_speed"]/speed, vy*self.settings["max_peer_speed"]/speed
            velocities.append((vx, vy))
        user["peers"] = tuple(state.others)
        user["elapsed"] += state.dt
        outputs = {}
        # In-place turns keep APF's environment alignment rule. A new walking
        # segment is reconsidered immediately rather than reusing an old arc.
        if abs(state.virtual_turn) > 1e-9 or state.virtual_distance <= 1e-9:
            selected = "apf_s2t"
            user["elapsed"] = math.inf
        elif user["elapsed"] + 1e-9 >= self.settings["decision_interval_seconds"]:
            user["elapsed"] = 0.0
            outputs = {m: self._gains(m, state) for m in ("apf_s2t", "p2r")}
            predictions = {m: predict_safety(state, g, velocities, self.settings) for m, g in outputs.items()}
            apf, p2r = predictions["apf_s2t"], predictions["p2r"]
            advantage = p2r["utility"] - apf["utility"] - self.settings["apf_preference"]
            threatened = (apf["first_contact_fraction"] < 1 or
                          apf["minimum_clearance_metres"] < self.settings["safety_margin_metres"])
            tolerance = self.settings["switch_tolerance"] if user["selected"] == "apf_s2t" else 0.0
            selected = "p2r" if threatened and advantage > tolerance else "apf_s2t"
            self._stats["decisions"] += 1
            self._stats["predicted_samples"] += sum(p["evaluated_samples"] for p in predictions.values())
            self._stats["rescue_decisions"] += selected == "p2r"
            self._stats["advantage_sum"] += max(0.0, advantage) if selected == "p2r" else 0.0
            self.last_decisions[str(state.user_id)] = dict(selected=selected, previous=user["selected"],
                                                          advantage=advantage, threatened=threatened,
                                                          predictions=predictions)
        else:
            selected = user["selected"]
        self._stats["switches"] += selected != user["selected"]
        self._stats["selected_frames"][selected] += 1
        user["selected"] = selected
        return outputs[selected] if selected in outputs else self._gains(selected, state)

    def reset(self, state, reason):
        user = self._users.get(state.user_id, {})
        return self._controller(state).reset(state, reason) if user.get("selected", "apf_s2t") == "apf_s2t" else None

    def on_reset(self, state):
        self._stats["reset_notifications"] += 1
        if state.user_id in self._users:
            self._users[state.user_id]["elapsed"] = math.inf

    def diagnostics(self):
        return dict(algorithm="online-short-arc-safety-v1", settings=copy.deepcopy(self.settings),
                    **copy.deepcopy(self._stats), last_decisions=copy.deepcopy(self.last_decisions))
