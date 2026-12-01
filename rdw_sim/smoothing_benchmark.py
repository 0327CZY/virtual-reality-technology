"""Frozen independent smoothing evaluation, separate from the original benchmark.

Freeze first: python -m rdw_sim.smoothing_benchmark --output rdw_results/lock --freeze-only
Development: python -m rdw_sim.smoothing_benchmark --output rdw_results/dev --group development
Use --protocol rdw_results/lock/protocol.json to replay the exact locked cases.
No fitting, controller tuning, case filtering or selector is performed here.
"""
from __future__ import annotations

import argparse
from collections import Counter
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time

from .benchmark import COMMON_LIMITS, _csv, _json, result_metrics
from .benchmark_cases import benchmark_cases, rectangle
from .simulation import run_scenario


def _user(physical, virtual, route, angle=0, user_id="0"):
    return {"id": user_id,
            "initial_user_phys": dict(x=physical[0], y=physical[1], angle=angle),
            "initial_user_virt": dict(x=virtual[0], y=virtual[1], angle=angle), "poi": route}


def _fresh(case_id, seed, family, border, start, route, *, obstacles=(),
           virtual_border=None, virtual_obstacles=(), users=None):
    return {"id": case_id, "split": "fresh_holdout", "seed": seed,
            "scene_family": family, "layout_family": case_id + "_geometry",
            "path_family": case_id + "_route",
            "config": {"border_phys": border, "border_virt": virtual_border or rectangle(40, 40),
                       "obstacles_phys": list(obstacles), "obstacles_virt": list(virtual_obstacles),
                       "users": users or [_user(start, route[0], route[1:])],
                       "dt": .1, "max_steps": 2200, "blocked_steps": 100,
                       "walk_speed": 1.2, "turn_speed": math.pi / 2, "user_radius": .2,
                       "reset_probe_distance": .8}}


def fresh_cases():
    """Six literal layouts/routes locked before evaluating the candidate."""
    return [
        _fresh("fresh_trapezoid", 3301, "rectangle",
               [[0, 0], [15, 0], [12, 10], [2, 10]], (4, 3),
               [[4, 4], [24, 15], [10, 26], [5, 10]]),
        _fresh("fresh_tapered_corridor", 3302, "narrow",
               [[0, 0], [5, 0], [4, 24], [1, 24]], (2.5, 4),
               [[3, 3], [14, 8], [5, 19], [20, 25]]),
        _fresh("fresh_notched_room", 3303, "concave",
               [[0, 0], [16, 0], [16, 12], [10, 12], [10, 7], [6, 7], [6, 12], [0, 12]],
               (3, 3), [[3, 3], [21, 5], [16, 24], [4, 17]]),
        _fresh("fresh_triangle_obstacles", 3304, "obstacle", rectangle(16, 14), (3, 3),
               [[3, 3], [23, 9], [8, 23], [24, 26]],
               obstacles=[[[6, 3], [9, 4], [7, 8]], [[10, 9], [13, 8], [13, 12]]]),
        _fresh("fresh_dual_diamond", 3305, "dual_enclosed", rectangle(13, 9), (3, 3),
               [[3, 3], [18, 3], [18, 14], [3, 14], [3, 8]],
               virtual_border=rectangle(21, 17),
               virtual_obstacles=[[[8, 8], [10, 6], [12, 8], [10, 11]]]),
        _fresh("fresh_oblique_crossing", 3306, "multi_user", rectangle(16, 12), (0, 0), [],
               users=[_user((3, 3), (3, 3), [[23, 13], [14, 24]], math.atan2(1, 2), "a"),
                      _user((12, 3), (24, 3), [[6, 15], [19, 24]], math.atan2(2, -3), "b")]),
    ]


def _digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"),
                                     ensure_ascii=False, allow_nan=False).encode("utf-8")).hexdigest()


def frozen_protocol():
    cases = benchmark_cases()
    for case in cases:
        case["split"] = "existing_holdout" if case["split"] == "holdout" else "development"
    protocol = {
        "schema_version": 1, "cases": cases + fresh_cases(), "common_limits": COMMON_LIMITS,
        "reset_protocol": "common", "baseline": "p2r", "candidate": "p2r_continuous",
        "primary_metric": "sum(curvature_total_variation) / sum(actual_virtual_distance)",
        "continuity": "applied adjacent same-mode walk frames; reset/reject/gap/mode change breaks chain",
        "original_targets": {"completion_rate_not_lower": True, "curvature_reduction_gt": 0,
                             "mean_extra_resets_le": 1},
        "strict_targets": {"completion_rate_not_lower": True, "curvature_reduction_ge": .20,
                           "extra_resets_le": 0, "steering_integral_retention_ge": .50,
                           "nonzero_walk_fraction_retention_ge": .50},
        "large_case_reset_regression_gt": 2,
        "nonzero_curvature_epsilon": 1e-8,
        "policy": "development only for design; existing holdout previously exposed; fresh holdout locked before candidate evaluation; no post-result exclusions",
    }
    return {**protocol, "protocol_sha256": _digest(protocol)}


def read_protocol(path=None):
    protocol = json.loads(Path(path).read_text(encoding="utf-8")) if path else frozen_protocol()
    payload = {k: v for k, v in protocol.items() if k != "protocol_sha256"}
    if protocol.get("protocol_sha256") != _digest(payload):
        raise ValueError("protocol digest mismatch")
    return protocol


def steering_metrics(result):
    gains = [g for u in result.get("users", []) for g in u.get("gains", [])
             if g.get("applied", True) and g["mode"] == "walk"]
    distance = sum(abs(g["physical_distance"]) for g in gains)
    integral = sum(abs(g["curvature"] * g["physical_distance"]) for g in gains)
    active = sum(abs(g["curvature"]) > 1e-8 for g in gains)
    all_mode_tv = 0.0
    for user in result.get("users", []):
        previous, previous_frame = 0.0, None
        for gain in user.get("gains", []):
            if previous_frame is not None and gain["frame"] != previous_frame + 1:
                all_mode_tv += abs(previous)
                previous = 0.0
            effective = gain["curvature"] if (gain.get("applied", True) and gain["mode"] == "walk"
                                                     and abs(gain["physical_distance"]) > 1e-12) else 0.0
            all_mode_tv += abs(effective - previous)
            previous, previous_frame = effective, gain["frame"]
        all_mode_tv += abs(previous)
    virtual = sum(u["progress"]["virtual_distance"] for u in result.get("users", []))
    return {"walk_frames": len(gains), "nonzero_walk_frames": active,
            "nonzero_walk_fraction": active / len(gains) if gains else None,
            "walk_physical_distance": distance, "steering_integral_rad": integral,
            "mean_absolute_curvature": integral / distance if distance else None,
            "zero_steering": bool(gains) and active == 0,
            "all_mode_command_curvature_total_variation": all_mode_tv,
            "all_mode_command_curvature_variation_per_virtual_m": all_mode_tv / virtual if virtual else None}


class _ObservedController:
    """Observe diagnostics without altering commands or reset lifecycle."""
    def __init__(self, controller):
        self.controller = controller
        self.diagnostics = []

    def gains(self, state):
        result = self.controller.gains(state)
        leaf = self.controller
        while hasattr(leaf, "controller"):
            leaf = leaf.controller
        diagnostic = deepcopy(getattr(leaf, "last_diagnostics", {}))
        if diagnostic:
            self.diagnostics.append(diagnostic)
        return result

    def on_reset(self, state):
        callback = getattr(self.controller, "on_reset", None)
        if callback:
            callback(state)

    def reset(self, state, reason):
        callback = getattr(self.controller, "reset", None)
        return callback(state, reason) if callback else None


def _ratio(numerator, denominator):
    return numerator / denominator if denominator else None


def pooled(rows):
    valid = [r for r in rows if r["status"] != "error"]
    distance = sum(r["virtual_distance"] for r in valid)
    walk = sum(r["walk_frames"] for r in valid)
    comparable = [r for r in valid if r.get("curvature_total_variation") is not None
                  and r.get("curvature_variation_pairs", 0) > 0 and r["virtual_distance"] > 0]
    all_comparable = bool(rows) and len(comparable) == len(rows)
    variation = sum(r["curvature_total_variation"] for r in comparable) if comparable else None
    return {"runs": len(rows), "completed": sum(r["completed"] for r in rows),
            "completion_rate": _ratio(sum(r["completed"] for r in rows), len(rows)),
            "errors": len(rows) - len(valid), "virtual_distance": distance,
            "reset_count": sum(r["reset_count"] for r in valid),
            "curvature_total_variation": variation if all_comparable else None,
            "curvature_variation_per_virtual_m": _ratio(variation, distance) if all_comparable else None,
            "primary_metric_complete": all_comparable,
            "curvature_comparable_cases": len(comparable),
            "curvature_comparable_pairs": sum(r.get("curvature_variation_pairs", 0) for r in comparable),
            "curvature_missing_cases": [r.get("case_id") for r in rows if r not in comparable],
            "all_mode_command_curvature_variation_per_virtual_m": _ratio(sum(r["all_mode_command_curvature_total_variation"] for r in valid), distance),
            "steering_integral_rad": sum(r["steering_integral_rad"] for r in valid),
            "nonzero_walk_fraction": _ratio(sum(r["nonzero_walk_frames"] for r in valid), walk),
            "zero_steering_runs": sum(r["zero_steering"] for r in valid)}


def compare(rows, baseline="p2r", group="unspecified", protocol=None, expected_methods=None):
    """Pair each method to raw P2R; preserve failures and case regressions."""
    protocol = protocol or frozen_protocol()
    original_targets, strict_targets = protocol["original_targets"], protocol["strict_targets"]
    split, _, scene = group.partition(":")
    expected = {c["id"] for c in protocol["cases"]
                if (c["split"] == split or split == "combined_holdout" and c["split"] != "development")
                and (not scene or c["scene_family"] == scene)}
    if split == "unspecified":
        expected = {r["case_id"] for r in rows}
    reference = {r["case_id"]: r for r in rows if r["method"] == baseline}
    output = []
    for method in sorted(set(expected_methods or {r["method"] for r in rows}) - {baseline}):
        candidates = [r for r in rows if r["method"] == method]
        ids = {r["case_id"] for r in candidates}
        coverage = (bool(expected) and ids == expected and set(reference) == expected
                    and len(candidates) == len(expected)
                    and sum(r["method"] == baseline for r in rows) == len(expected))
        bases = [reference[i] for i in sorted(ids) if i in reference]
        a, b = pooled(bases), pooled(candidates)
        complete = bool(candidates) and coverage and len(bases) == len(candidates) and a["completed"] == b["completed"] == len(candidates)
        reduction = 1 - b["curvature_variation_per_virtual_m"] / a["curvature_variation_per_virtual_m"] if a["curvature_variation_per_virtual_m"] and b["curvature_variation_per_virtual_m"] is not None else None
        steering = _ratio(b["steering_integral_rad"], a["steering_integral_rad"])
        active = _ratio(b["nonzero_walk_fraction"], a["nonzero_walk_fraction"]) if b["nonzero_walk_fraction"] is not None else None
        delta = b["reset_count"] - a["reset_count"] if complete else None
        completion_ok = coverage and bool(bases) and len(bases) == len(candidates) and b["errors"] == 0 and b["completion_rate"] >= a["completion_rate"]
        original = completion_ok and reduction is not None and reduction > original_targets["curvature_reduction_gt"] and delta is not None and delta / len(candidates) <= original_targets["mean_extra_resets_le"]
        strict = completion_ok and reduction is not None and reduction >= strict_targets["curvature_reduction_ge"] and delta is not None and delta <= strict_targets["extra_resets_le"] and steering is not None and steering >= strict_targets["steering_integral_retention_ge"] and active is not None and active >= strict_targets["nonzero_walk_fraction_retention_ge"]
        pairs = []
        for candidate in candidates:
            base = reference.get(candidate["case_id"])
            both = base is not None and base["completed"] and candidate["completed"]
            difference = candidate["reset_count"] - base["reset_count"] if both else None
            metrics = ("reset_count", "virtual_distance", "curvature_total_variation",
                       "curvature_variation_per_virtual_m", "all_mode_command_curvature_total_variation",
                       "all_mode_command_curvature_variation_per_virtual_m", "steering_integral_rad",
                       "nonzero_walk_fraction", "mean_absolute_curvature")
            pairs.append({"case_id": candidate["case_id"], "scene_family": candidate["scene_family"],
                          "baseline_status": base["status"] if base else "missing", "status": candidate["status"],
                          "both_completed": both, "reset_delta": difference,
                          "baseline_metrics": {key: base.get(key) for key in metrics} if base else None,
                          "candidate_metrics": {key: candidate.get(key) for key in metrics},
                          "large_reset_regression": difference is not None and difference > protocol["large_case_reset_regression_gt"],
                          "zero_steering": candidate.get("zero_steering"),
                          "fallback_counts": candidate.get("diagnostic_counts", {})})
        output.append({"group": group, "method": method, "baseline": baseline,
                       "coverage_complete": coverage, "expected_cases": len(expected),
                       "missing_baseline_case_ids": sorted(expected - set(reference)),
                       "missing_candidate_case_ids": sorted(expected - ids),
                       "unexpected_case_ids": sorted((set(reference) | ids) - expected),
                       "baseline_pooled": a, "candidate_pooled": b, "curvature_reduction": reduction,
                       "all_mode_command_curvature_reduction": 1 - b["all_mode_command_curvature_variation_per_virtual_m"] / a["all_mode_command_curvature_variation_per_virtual_m"] if a["all_mode_command_curvature_variation_per_virtual_m"] and b["all_mode_command_curvature_variation_per_virtual_m"] is not None else None,
                       "reset_delta": delta, "mean_extra_resets": delta / len(candidates) if delta is not None else None,
                       "steering_integral_retention": steering, "nonzero_walk_fraction_retention": active,
                       "completion_gate": completion_ok, "original_target_pass": original,
                       "strict_target_pass": strict, "case_pairs": pairs})
    return output


def write_analysis(output, protocol, rows):
    manifest_path = output / "run_manifest.json"
    if not manifest_path.exists():
        raise ValueError("run_manifest.json is required to verify assigned methods and scenario coverage")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    expected_methods = manifest["methods"]
    comparisons = []
    groups = (sorted({c["split"] for c in protocol["cases"]}) if manifest["group"] == "all"
              else [manifest["group"]])
    for group in groups:
        comparisons.extend(compare([r for r in rows if r["split"] == group], group=group,
                                   protocol=protocol, expected_methods=expected_methods))
    held = [r for r in rows if r["split"] != "development"]
    if "existing_holdout" in groups and "fresh_holdout" in groups:
        comparisons.extend(compare(held, group="combined_holdout", protocol=protocol, expected_methods=expected_methods))
    scenes = [comparison for group in groups
              for scene in sorted({c["scene_family"] for c in protocol["cases"] if c["split"] == group})
              for comparison in compare([r for r in rows if r["split"] == group and r["scene_family"] == scene],
                                        group=group + ":" + scene, protocol=protocol, expected_methods=expected_methods)]
    _json(output / "metrics.json", rows)
    _csv(output / "metrics.csv", rows)
    _json(output / "comparisons.json", comparisons)
    _json(output / "scene_comparisons.json", scenes)
    return {"protocol": protocol, "rows": rows, "comparisons": comparisons, "scene_comparisons": scenes}


def run_benchmark(output, *, methods=None, group="all", protocol_path=None, freeze_only=False):
    from .registry import METHODS, make_controller
    protocol = read_protocol(protocol_path)
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise ValueError("output directory must be empty")
    methods = list(dict.fromkeys(methods or ["p2r", "p2r_smooth", "p2r_risk_smooth", "p2r_continuous"]))
    if not freeze_only and ("p2r" not in methods or any(m not in METHODS for m in methods)):
        raise ValueError("include p2r and use only registered methods")
    output.mkdir(parents=True, exist_ok=True)
    _json(output / "protocol.json", protocol)
    if freeze_only:
        return protocol
    cases = [c for c in protocol["cases"] if group == "all" or c["split"] == group]
    source_hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(Path(__file__).parent.glob("*.py"))}
    try:
        revision = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        revision = None
    _json(output / "run_manifest.json", {"protocol_sha256": protocol["protocol_sha256"], "methods": methods,
          "group": group, "cases": [c["id"] for c in cases], "source_hashes": source_hashes, "revision": revision})
    rows = []
    for case in cases:
        for method in methods:
            row = {key: case[key] for key in ("id", "split", "seed", "scene_family", "layout_family", "path_family")}
            row["case_id"] = row.pop("id")
            row.update(method=method, error=None)
            start = time.perf_counter()
            try:
                controller = _ObservedController(make_controller(method, common_limits=True))
                result = run_scenario(deepcopy(case["config"]), controller,
                                      options=protocol["common_limits"], native_reset=False, record_trace=True)
                result["controller"] = method
                row.update(result_metrics(result))
                row.update(steering_metrics(result))
                counts = Counter(f"{key}={value}" for d in controller.diagnostics for key, value in d.items()
                                 if isinstance(value, (bool, str)))
                row["diagnostic_counts"] = dict(counts)
                result["controller_diagnostics"] = controller.diagnostics
            except Exception as exc:
                row.update(status="error", completed=False, reset_count=None, virtual_distance=None,
                           error=f"{type(exc).__name__}: {exc}")
                result = {"error": row["error"]}
            row["runtime_seconds"] = time.perf_counter() - start
            _json(output / "raw" / f"{case['id']}__{method}.json", result)
            rows.append(row)
            _json(output / "metrics.json", rows)
            print(f"{case['split']} {case['id']} {method}: {row['status']} resets={row['reset_count']}", flush=True)
    return write_analysis(output, protocol, rows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--methods", nargs="+")
    parser.add_argument("--group", choices=("all", "development", "existing_holdout", "fresh_holdout"), default="all")
    parser.add_argument("--protocol", type=Path)
    parser.add_argument("--freeze-only", action="store_true")
    parser.add_argument("--summarize-only", action="store_true")
    args = parser.parse_args(argv)
    try:
        if args.summarize_only:
            write_analysis(args.output, read_protocol(args.output / "protocol.json"),
                           json.loads((args.output / "metrics.json").read_text(encoding="utf-8")))
        else:
            run_benchmark(args.output, methods=args.methods, group=args.group,
                          protocol_path=args.protocol, freeze_only=args.freeze_only)
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
