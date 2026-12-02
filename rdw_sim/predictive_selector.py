"""Bounded counterfactual route-prefix selection, performed before the real run.

This is an original small deterministic simulator-based heuristic, not a
reproduction of a learned selector or a claim of human comfort improvement.
Finite-horizon counterfactual planning is inspired by Nescher et al. (2014),
DOI:10.1109/3DUI.2014.6798851, section 3.5.2. The selector, score, and
budgets below are project-specific; they do not reproduce that MPC algorithm.
Only a strict fraction of each supplied route can be simulated. Candidate
controllers are discarded afterwards; the selected full run starts afresh.
"""
from __future__ import annotations

import copy
import math
import time

from .adaptive import _point, _polygon
from .geometry import clearance, distance
from .registry import COMMON_LIMITS, make_controller
from .simulation import run_scenario


DEFAULT_SETTINGS = {
    "version": 1,
    "candidate_methods": ["p2r", "apf_s2t"],
    "max_prefix_metres": 12.0,
    "max_route_fraction": 0.30,
    "max_probe_steps": 160,
    "safety_margin_metres": 0.75,
    "fallback_method": "p2r",
}

COMMON_OPTIONS = {
    "translation_min": COMMON_LIMITS[0][0], "translation_max": COMMON_LIMITS[0][1],
    "rotation_min": COMMON_LIMITS[1][0], "rotation_max": COMMON_LIMITS[1][1],
    "curvature_radius": 1 / COMMON_LIMITS[2][1],
}


class _RadiusCachedAPF:
    """Keep APF's static field for each radius instead of rebuilding each frame.

    APF-S2T has no temporal steering state; its only mutable state is static
    geometry caches / diagnostics. Mixed-radius users otherwise alternate its
    single cache key every frame. Each underlying instance remains run-local.
    """

    def __init__(self):
        self.controllers = {}

    def _controller(self, state):
        if state.radius not in self.controllers:
            self.controllers[state.radius] = make_controller("apf_s2t", common_limits=True)
        return self.controllers[state.radius]

    def gains(self, state):
        return self._controller(state).gains(state)

    def reset(self, state, reason):
        return self._controller(state).reset(state, reason)

    def on_reset(self, state):
        self._controller(state).on_reset(state)


def _probe_controller(method, config):
    radii = {user.get("user_radius", config.get("user_radius", .2))
             for user in config.get("users", [config])}
    if method == "apf_s2t" and len(radii) > 1:
        return _RadiusCachedAPF()
    return make_controller(method, common_limits=True)


def _prefix(points, start, limit):
    result, previous, remaining = [], start, limit
    for raw in points:
        target = _point(raw)
        length = distance(previous, target)
        if length > remaining:
            ratio = remaining / length
            result.append([previous[0] + ratio * (target[0] - previous[0]),
                           previous[1] + ratio * (target[1] - previous[1])])
            break
        result.append(list(target))
        remaining -= length
        previous = target
        if remaining <= 1e-10:
            break
    return result


def prefix_scenario(config, settings):
    """Copy and strictly truncate every nonempty user route independently."""
    probe = copy.deepcopy(config)
    users = probe.get("users", [probe])
    route_budgets = []
    for user in users:
        start = _point(user["initial_user_virt"])
        points = user.get("poi", probe.get("poi", []))
        previous, length = start, 0.0
        for raw in points:
            target = _point(raw)
            length += distance(previous, target)
            previous = target
        budget = min(settings["max_prefix_metres"], length * settings["max_route_fraction"])
        user["poi"] = _prefix(points, start, budget) if budget > 0 else []
        route_budgets.append({"route_metres": length, "probe_metres": budget})
    probe["max_steps"] = min(probe.get("max_steps", 20000), settings["max_probe_steps"])
    return probe, route_budgets


def _probe_metrics(result, config, margin):
    border = _polygon(config["border_phys"])
    obstacles = tuple(_polygon(p) for p in config.get("obstacles_phys", []))
    risk, count, minimum = 0.0, 0, math.inf
    users = result["users"]
    for user in users:
        trace = user["physical_trajectory"]
        for index, pose in enumerate(trace[1:], 1):
            point = (pose["x"], pose["y"])
            free = clearance(point, border, obstacles) - user["radius"]
            for other in users:
                if other is user:
                    continue
                peer = other["physical_trajectory"][index]
                free = min(free, distance(point, (peer["x"], peer["y"]))
                           - user["radius"] - other["radius"])
            minimum = min(minimum, free)
            risk += max(0.0, 1 - free / margin)
            count += 1
    return {
        "reset_count": len(result["events"]),
        "blocked": result["status"] == "blocked",
        "progress_fraction": sum(u["progress"]["fraction"] for u in users) / len(users),
        "mean_clearance_deficit": risk / max(1, count),
        "minimum_clearance_metres": minimum if math.isfinite(minimum) else None,
        "steps": result["steps"],
        "controller_calls": sum(len(u["gains"]) for u in users),
        "virtual_distance_metres": sum(u["progress"]["virtual_distance"] for u in users),
    }


class PredictiveSelector:
    """Choose with bounded route-prefix resets, progress, and clearance risk.

    No fitted outcomes, scenario identifiers, stored full-run results, or
    case-generator imports are consulted at inference time.
    """

    def __init__(self, settings=None):
        self.settings = copy.deepcopy(DEFAULT_SETTINGS if settings is None else settings)
        s = self.settings
        if not isinstance(s, dict):
            raise ValueError("predictive selector settings must be an object")
        if s.get("version") != 1:
            raise ValueError("unsupported predictive selector settings version")
        if not (0 < s["max_route_fraction"] < 1):
            raise ValueError("probe route fraction must be strictly between zero and one")
        if not (isinstance(s["max_probe_steps"], int) and not isinstance(s["max_probe_steps"], bool)
                and s["max_probe_steps"] > 0):
            raise ValueError("max_probe_steps must be a positive integer")
        for key in ("max_prefix_metres", "safety_margin_metres"):
            if not isinstance(s[key], (int, float)) or isinstance(s[key], bool) or not math.isfinite(s[key]) or s[key] <= 0:
                raise ValueError(key + " must be finite and positive")
        methods = s["candidate_methods"]
        if not methods or len(set(methods)) != len(methods) or s["fallback_method"] not in methods:
            raise ValueError("distinct candidates including the fallback are required")
        for method in methods:
            make_controller(method, common_limits=True)

    def to_dict(self):
        return copy.deepcopy(self.settings)

    @classmethod
    def from_dict(cls, settings):
        return cls(settings)

    def explain(self, config, *, native_reset=False):
        started = time.perf_counter()
        probe, budgets = prefix_scenario(config, self.settings)
        scores = {}
        for method in self.settings["candidate_methods"]:
            result = run_scenario(probe, _probe_controller(method, probe),
                                  options=COMMON_OPTIONS, native_reset=native_reset)
            metrics = _probe_metrics(result, probe, self.settings["safety_margin_metres"])
            # Completion of a deliberately truncated probe is not completion
            # of the actual scenario. Timeout is budget exhaustion, not failure.
            metrics["score"] = [int(metrics["blocked"]), metrics["reset_count"],
                                1 - metrics["progress_fraction"], metrics["mean_clearance_deficit"]]
            scores[method] = metrics
        fallback = self.settings["fallback_method"]
        ordered = [fallback] + [m for m in scores if m != fallback]
        method = min(ordered, key=lambda m: scores[m]["score"])
        return {"method": method, "algorithm": "bounded-prefix-counterfactual-v1",
                "candidate_scores": scores, "route_budgets": budgets,
                "score_order": ["blocked", "reset_count", "uncompleted_prefix_fraction", "mean_clearance_deficit"],
                "total_probe_steps": sum(m["steps"] for m in scores.values()),
                "total_probe_controller_calls": sum(m["controller_calls"] for m in scores.values()),
                "common_gain_options": dict(COMMON_OPTIONS),
                "requested_reset_policy": "native" if native_reset else "common",
                "settings": self.to_dict(), "elapsed_seconds": time.perf_counter() - started,
                "selection_stage": "before_full_run", "uses_full_candidate_outcomes": False}

    def select(self, config, *, native_reset=False):
        return self.explain(config, native_reset=native_reset)["method"]
