"""Reproducible development-only runs; never executes holdout/fresh cases.

Use --label v0 --output rdw_results/predictive_dev_v0 for a new immutable run.
Default runs baseline controls plus the project method. --options is a JSON
mapping of proposed predictive defaults; only original six development cases
are used. This utility does not search parameters or select a winner.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import time

from .benchmark import COMMON_LIMITS, result_metrics
from .benchmark_cases import benchmark_cases
from .predictive_curvature import DEFAULT_PREDICTIVE_OPTIONS
from .registry import make_controller
from .simulation import run_scenario


def run_development(output, label, *, methods=None, options=None):
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise ValueError("output must be empty; previous development results are immutable")
    output.mkdir(parents=True, exist_ok=True)
    cases = [c for c in benchmark_cases() if c["split"] == "development"]
    methods = methods or ("p2r", "p2r_continuous", "arc", "apf_s2t", "p2r_predictive")
    source = Path(__file__).with_name("predictive_curvature.py").read_bytes()
    manifest = {"label": label, "policy": "original six development cases only; no holdout selection",
                "case_ids": [c["id"] for c in cases], "cases": cases,
                "source_sha256": hashlib.sha256(source).hexdigest(),
                "defaults": DEFAULT_PREDICTIVE_OPTIONS, "overrides": options or {},
                "common_limits": COMMON_LIMITS, "methods": list(methods), "reset_protocol": "common"}
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    (output / "controller_snapshot.py").write_bytes(source)
    rows = []
    for method in methods:
        for case in cases:
            settings = dict(COMMON_LIMITS)
            if method == "p2r_predictive":
                settings.update(options or {})
            start = time.perf_counter()
            result = run_scenario(case["config"], make_controller(method, common_limits=True),
                                  options=settings, record_trace=False)
            metrics = result_metrics(result)
            walk = [g for u in result["users"] for g in u["gains"]
                    if g["applied"] and g["mode"] == "walk"]
            metrics["steering_integral_rad"] = sum(abs(g["curvature"] * g["physical_distance"]) for g in walk)
            metrics["nonzero_walk_fraction"] = sum(abs(g["curvature"]) > 1e-8 for g in walk) / len(walk) if walk else None
            row = dict(case_id=case["id"], method=method, scene_family=case["scene_family"],
                       wall_seconds=time.perf_counter() - start, **metrics)
            rows.append(row)
            print(label, method, case["id"], metrics["status"], metrics["reset_count"],
                  round(metrics["curvature_total_variation"] or 0, 5), flush=True)
            (output / "metrics.json").write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    summary = []
    for method in methods:
        group = [r for r in rows if r["method"] == method]
        distance = sum(r["virtual_distance"] for r in group)
        variation = sum(r["curvature_total_variation"] or 0 for r in group)
        summary.append(dict(method=method, completed=sum(r["completed"] for r in group),
                            resets=sum(r["reset_count"] for r in group),
                            curvature_total_variation=variation,
                            curvature_variation_per_virtual_m=variation / distance,
                            steering_integral_rad=sum(r["steering_integral_rad"] for r in group),
                            wall_seconds=sum(r["wall_seconds"] for r in group)))
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2), flush=True)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    parser.add_argument("--label", required=True)
    parser.add_argument("--methods", nargs="+")
    parser.add_argument("--options", type=json.loads, default={})
    args = parser.parse_args()
    run_development(args.output, args.label, methods=args.methods, options=args.options)


if __name__ == "__main__":
    main()
