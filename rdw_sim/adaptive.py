"""Development-only, serializable context selection (standard library only).

Inspired by the empirical context partitioning of Azmandian et al. (2022),
doi:10.1109/TVCG.2022.3150500. This is a small original 1-nearest-context
experiment, not a reproduction of their learned model or COPPER controller.
All features are available before simulation; no outcome enters ``select``.
"""
from __future__ import annotations

import copy
import math

from .geometry import clearance, distance, wrap_angle

FEATURE_NAMES = ("log_area", "aspect_ratio", "obstacle_area_fraction",
                 "route_length_over_room_scale", "turns_per_metre",
                 "user_count", "initial_clearance_over_room_scale")


def _point(value):
    return (float(value["x"]), float(value["y"])) if isinstance(value, dict) else tuple(value)


def _polygon(values):
    points = tuple(map(_point, values))
    return points[:-1] if points and points[0] == points[-1] else points


def _area(points):
    return abs(sum(a[0] * b[1] - b[0] * a[1]
                   for a, b in zip(points, points[1:] + points[:1]))) / 2


def context_features(config):
    """Geometry, known route, user count and initial poses only; metres/radians."""
    border = _polygon(config["border_phys"])
    obstacles = tuple(_polygon(p) for p in config.get("obstacles_phys", ()))
    area = max(_area(border), 1e-9)
    width = max(p[0] for p in border) - min(p[0] for p in border)
    height = max(p[1] for p in border) - min(p[1] for p in border)
    scale = math.sqrt(area)
    users = config.get("users") or [config]
    length = turns = 0.0
    clearances = []
    for user in users:
        physical = _point(user["initial_user_phys"])
        radius = user.get("user_radius", config.get("user_radius", .2))
        clearances.append(max(0.0, clearance(physical, border, obstacles) - radius) / scale)
        previous = _point(user["initial_user_virt"])
        heading = float(user["initial_user_virt"].get("angle", 0))
        for target in user.get("poi", config.get("poi", [])):
            target = _point(target)
            segment = distance(previous, target)
            if segment > 1e-9:
                angle = math.atan2(target[1] - previous[1], target[0] - previous[0])
                turns += abs(wrap_angle(angle - heading)) / math.pi
                heading = angle
                length += segment
            previous = target
    return [math.log(area), max(width, height) / max(min(width, height), 1e-9),
            sum(_area(p) for p in obstacles) / area,
            length / len(users) / scale, turns / max(length, 1e-9),
            float(len(users)), min(clearances)]


class SelectionModel:
    """Frozen fitted data. 1NN and a single-threshold rule share the same budget."""

    def __init__(self, data):
        self.data = copy.deepcopy(data)
        self.fixed_method = self.data["fixed_method"]

    def to_dict(self):
        return copy.deepcopy(self.data)

    @classmethod
    def from_dict(cls, data):
        if not isinstance(data, dict) or data.get("version") != 1:
            raise ValueError("unsupported selector model version")
        return cls(data)

    def explain(self, config):
        features = context_features(config)
        def key(sample):
            squared = sum(((a - b) / scale) ** 2 for a, b, scale in
                          zip(features, sample["features"], self.data["feature_scales"]))
            return squared, sample["case_id"]
        nearest = min(self.data["samples"], key=key)
        return {"method": nearest["method"], "nearest_case_id": nearest["case_id"],
                "squared_standardized_distance": key(nearest)[0],
                "features": dict(zip(FEATURE_NAMES, features))}

    def select(self, config):
        return self.explain(config)["method"]

    def simple_select(self, config):
        rule = self.data["simple_rule"]
        if rule["feature"] is None:
            return self.fixed_method
        return rule["left_method"] if context_features(config)[rule["feature"]] <= rule["threshold"] else rule["right_method"]


def fit_selector(development_cases, development_rows, candidate_methods):
    """Fit solely on a complete paired development matrix.

    Objective is lexicographic (failed runs, total resets); each paired case has
    an identical prescribed route. Runtime never selects a winner. Every row
    must explicitly declare split='development' or 'dev' to guard leakage.
    Candidate order is the deterministic tie break; no seed or third-party ML.
    """
    cases = dict(development_cases)
    methods = tuple(candidate_methods)
    if not cases or not methods or len(set(methods)) != len(methods):
        raise ValueError("nonempty cases and distinct candidate methods required")
    rows = {}
    for row in development_rows:
        if row.get("split") not in ("development", "dev") or row["case_id"] not in cases:
            raise ValueError("fit_selector accepts development rows only")
        if row["method"] not in methods:
            continue
        key = row["case_id"], row["method"]
        if key in rows:
            raise ValueError("duplicate paired development result")
        resets = row.get("reset_count")
        if (not isinstance(row.get("completed"), bool)
                or (resets is None and row["completed"])
                or (resets is not None and (isinstance(resets, bool)
                    or not isinstance(resets, (int, float))
                    or not math.isfinite(resets) or resets < 0))):
            raise ValueError("invalid development outcome")
        rows[key] = row
    ids = sorted(cases)
    if any((case_id, method) not in rows for case_id in ids for method in methods):
        raise ValueError("complete paired development matrix required")
    def score(subset, method):
        selected = [rows[case_id, method] for case_id in subset]
        # A controller error has no observed reset count. Infinity is used only
        # for ranking, never serialized or reported as an observed measurement.
        return (sum(not row["completed"] for row in selected),
                sum(row["reset_count"] if row.get("reset_count") is not None else math.inf
                    for row in selected))
    def best(subset, ordered=methods):
        return min(ordered, key=lambda method: score(subset, method))
    fixed = best(ids)
    ordered = (fixed,) + tuple(method for method in methods if method != fixed)
    features = {case_id: context_features(cases[case_id]) for case_id in ids}
    scales = [max(max(values) - min(values), 1e-9)
              for values in zip(*(features[case_id] for case_id in ids))]
    # Constant features carry no distance, even under distribution shift.
    scales = [scale if scale > 1e-9 else 1.0 for scale in scales]
    rule = {"feature": None, "threshold": None, "left_method": fixed, "right_method": fixed}
    rule_score = score(ids, fixed)
    tested = 0
    for feature in range(len(FEATURE_NAMES)):
        values = sorted({features[case_id][feature] for case_id in ids})
        for low, high in zip(values, values[1:]):
            threshold = (low + high) / 2
            left = [case_id for case_id in ids if features[case_id][feature] <= threshold]
            right = [case_id for case_id in ids if case_id not in left]
            lm, rm = best(left, ordered), best(right, ordered)
            objective = tuple(a + b for a, b in zip(score(left, lm), score(right, rm)))
            tested += 1
            if objective < rule_score:
                rule_score = objective
                rule = {"feature": feature, "feature_name": FEATURE_NAMES[feature],
                        "threshold": threshold, "left_method": lm, "right_method": rm}
    return SelectionModel({"version": 1, "algorithm": "1-nearest-context",
                           "feature_names": list(FEATURE_NAMES), "feature_scales": scales,
                           "training_case_ids": ids, "candidate_methods": list(methods),
                           "fit_budget": {"paired_runs": len(ids) * len(methods),
                                          "stump_thresholds": tested, "nearest_neighbors": 1},
                           "objective": ["failed_runs", "total_resets"],
                           "missing_reset_policy": "failed run; unknown reset count ranks as infinity, never as zero",
                           "fixed_method": fixed, "simple_rule": rule,
                           "samples": [{"case_id": case_id, "features": features[case_id],
                                        "method": best([case_id], ordered)} for case_id in ids]})
