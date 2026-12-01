"""Paired RDW benchmark, using only the Python standard library.

Run ``python -m rdw_sim.benchmark --output results [--quick]``. Configs, raw
results, errors, metrics, summaries, paired differences, selector provenance and
a small Markdown report are saved independently so failures remain visible.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
import statistics
import subprocess
import time

from .benchmark_cases import benchmark_cases
from .simulation import run_scenario

COMMON_LIMITS = {"translation_min": .86, "translation_max": 1.26,
                 "rotation_min": .85, "rotation_max": 1.24, "curvature_radius": 7.5}
FIXED_EXCLUSIONS = {"selector", "simple_selector", "adaptive", "adaptive_selector"}


def _json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def _csv(path, rows):
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows({k: json.dumps(v, ensure_ascii=False) if isinstance(v, (list, dict)) else v
                         for k, v in row.items()} for row in rows)


def _stats(values):
    values = [v for v in values if v is not None]
    return {"n": len(values), "mean": statistics.mean(values) if values else None,
            "stdev": statistics.stdev(values) if len(values) > 1 else None,
            "min": min(values) if values else None, "max": max(values) if values else None}


def gain_variation(result):
    """Applied continuous-mode total variation per second and physical motion.

    Translation and curvature only apply during walking, rotation only during
    turning. Rejects, reset events, skipped frames and mode changes break chains.
    A dimensionless gain's temporal rate has unit 1/s; curvature's is rad/(m*s).
    Physical derivatives are 1/m, 1/rad and rad/m² respectively. No samples => null.
    """
    dt = result["dt"]
    specs = {"translation": ("translation_gain", "walk", "physical_distance"),
             "rotation": ("rotation_gain", "turn", "physical_turn"),
             "curvature": ("curvature", "walk", "physical_distance")}
    accum = {name: {"variation": 0.0, "seconds": 0.0, "motion": 0.0,
                    "peak": None, "squares": 0.0, "pairs": 0} for name in specs}
    for user in result.get("users", []):
        resets = {e["frame"] for e in user.get("resets", [])}
        previous = None
        for gain in user.get("gains", []):
            if not gain.get("applied", True) or gain["frame"] in resets:
                previous = None
                continue
            if (previous is not None and gain["frame"] == previous["frame"] + 1
                    and gain["mode"] == previous["mode"]):
                for name, (key, mode, motion) in specs.items():
                    if gain["mode"] != mode:
                        continue
                    delta = abs(gain[key] - previous[key])
                    item = accum[name]
                    rate = delta / dt
                    item["variation"] += delta
                    item["seconds"] += dt
                    item["motion"] += abs(gain[motion])
                    item["squares"] += rate * rate * dt
                    item["pairs"] += 1
                    item["peak"] = max(item["peak"] or 0, rate)
            previous = gain
    metrics = {}
    virtual_distance = sum(user["progress"]["virtual_distance"] for user in result.get("users", []))
    for name, item in accum.items():
        denominator = item["seconds"]
        metrics.update({f"{name}_total_variation": item["variation"] if item["pairs"] else None,
                        f"{name}_variation_per_virtual_m": item["variation"] / virtual_distance
                        if virtual_distance and item["pairs"] else None,
                        f"{name}_variation_per_second": item["variation"] / denominator if denominator else None,
                        f"{name}_variation_rms_per_second": math.sqrt(item["squares"] / denominator) if denominator else None,
                        f"{name}_variation_peak_per_second": item["peak"],
                        f"{name}_variation_per_physical_unit": item["variation"] / item["motion"] if item["motion"] else None,
                        f"{name}_variation_pairs": item["pairs"]})
    return metrics


def result_metrics(result):
    users = result.get("users", [])
    resets = [event for user in users for event in user.get("resets", [])]
    reasons = {}
    for event in resets:
        reasons[event.get("reason", "unknown")] = reasons.get(event.get("reason", "unknown"), 0) + 1
    virtual = sum(user["progress"]["virtual_distance"] for user in users)
    route = sum(user["progress"]["route_length"] for user in users)
    completed = result["status"] == "completed" and all(user["progress"]["completed"] for user in users)
    row = {"status": result["status"], "completed": completed,
           "completed_users": sum(bool(user["progress"]["completed"]) for user in users),
           "users": len(users), "route_length": route, "virtual_distance": virtual,
           "physical_distance": sum(user["progress"]["physical_distance"] for user in users),
           "progress_fraction": virtual / route if route else 1.0,
           "reset_count": len(resets), "reset_reasons": reasons,
           "resets_per_100m": len(resets) * 100 / virtual if virtual > 0 else None,
           "resets_per_complete_path": len(resets) if completed else None,
           "native_reset_events": sum(bool(e.get("native_reset", False)) for e in resets),
           "steps": result.get("steps"), "simulated_time": result.get("simulated_time")}
    row.update(gain_variation(result))
    return row


def summarize(rows):
    summaries = []
    for split, method in sorted({(row["split"], row["method"]) for row in rows}):
        group = [row for row in rows if row["split"] == split and row["method"] == method]
        valid = [row for row in group if row["status"] != "error"]
        completed = [row for row in group if row["completed"]]
        distance = sum(row.get("virtual_distance", 0) for row in valid)
        reasons = {}
        for row in valid:
            for reason, count in row["reset_reasons"].items():
                reasons[reason] = reasons.get(reason, 0) + count
        summary = {"split": split, "method": method, "runs": len(group),
                   "completed": len(completed), "completion_rate": len(completed) / len(group),
                   "errors": sum(row["status"] == "error" for row in group),
                   "noncompleted": len(group) - len(completed),
                   "status_counts": {status: sum(row["status"] == status for row in group)
                                     for status in sorted({row["status"] for row in group})},
                   "reset_reasons": reasons,
                   "pooled_resets_per_100m": 100 * sum(row["reset_count"] for row in valid) / distance if distance else None}
        for key in ("reset_count", "resets_per_100m", "runtime_seconds",
                    "translation_variation_per_second", "rotation_variation_per_second",
                    "curvature_variation_per_second", "translation_variation_per_virtual_m",
                    "rotation_variation_per_virtual_m", "curvature_variation_per_virtual_m"):
            summary[key] = _stats([row.get(key) for row in valid])
        summary["resets_per_complete_path"] = _stats([row["reset_count"] for row in completed])
        summaries.append(summary)
    return summaries


def paired_differences(rows):
    """Positive b-minus-a reset differences favour method a; retain all statuses."""
    pairs = []
    for case_id in sorted({row["case_id"] for row in rows}):
        group = sorted([row for row in rows if row["case_id"] == case_id], key=lambda row: row["method"])
        for a, b in itertools.combinations(group, 2):
            both = a["completed"] and b["completed"]
            pairs.append({"case_id": case_id, "split": a["split"], "method_a": a["method"],
                          "method_b": b["method"], "status_a": a["status"], "status_b": b["status"],
                          "both_completed": both,
                          "completion_b_minus_a": int(b["completed"]) - int(a["completed"]),
                          "reset_b_minus_a": b["reset_count"] - a["reset_count"] if both else None,
                          "resets_per_100m_b_minus_a": b["resets_per_100m"] - a["resets_per_100m"]
                          if both and a["resets_per_100m"] is not None and b["resets_per_100m"] is not None else None})
    return pairs


def selector_evaluation(cases, fixed_rows, methods):
    """Fit strictly on development; evaluate choices by paired cached fixed runs."""
    from .adaptive import fit_selector
    development = {case["id"]: case["config"] for case in cases if case["split"] == "development"}
    training_rows = [dict(row) for row in fixed_rows if row["split"] == "development"]
    start = time.perf_counter()
    model = fit_selector(development, training_rows, methods)
    fit_seconds = time.perf_counter() - start
    cache = {(row["case_id"], row["method"]): row for row in fixed_rows}
    rows, choices = [], []
    for case in cases:
        for label, select in (("fixed_best", lambda config: model.fixed_method),
                              ("simple_selector", model.simple_select), ("adaptive_selector", model.select)):
            start = time.perf_counter()
            method = select(case["config"])
            elapsed = time.perf_counter() - start
            if method not in methods:
                raise ValueError(f"selector returned noncandidate method: {method}")
            row = dict(cache[(case["id"], method)])
            row.update(method=label, selected_method=method, selection_seconds=elapsed,
                       fixed_runtime_seconds=row["runtime_seconds"],
                       runtime_seconds=row["runtime_seconds"] + elapsed,
                       reused_fixed_run=True)
            rows.append(row)
            choices.append({"case_id": case["id"], "split": case["split"], "selector": label,
                            "selected_method": method, "selection_seconds": elapsed})
    distribution = {}
    for choice in choices:
        key = choice["split"] + ":" + choice["selector"]
        counts = distribution.setdefault(key, {})
        counts[choice["selected_method"]] = counts.get(choice["selected_method"], 0) + 1
    return rows, {"fit_seconds": fit_seconds, "training_case_ids": sorted(development),
                  "candidate_methods": list(methods), "model": model.to_dict(), "choices": choices,
                  "selection_distribution": distribution,
                  "evaluation": "cached paired fixed runs; selection latency added; fitting latency reported separately"}


def _revision():
    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def _report(output, metadata, rows, summary, pairs, selectors):
    def number(value):
        return "—" if value is None else f"{value:.3f}"
    lines = ["# RDW paired benchmark", "", f"Quick: {metadata['quick']}; reset: {metadata['reset_protocol']}; "
             f"cases: {len(metadata['cases'])}; revision: {metadata['revision']}", "",
             "All candidate methods use the same scenario, timestep and gain limits. "
             + ("They use shared Reset. " if metadata["reset_protocol"] == "common" else
                "This is a separate native-Reset comparison: a method's native heading is used when "
                "implemented, otherwise the common fallback applies; native_reset_events records actual use. ") +
             "Seeds identify frozen instances; development and holdout differ in layout and route families. "
             "Quick uses a declared subset of complete routes; it is a smoke benchmark.", "",
             "| Split | Method | Complete / runs | Errors | Reset mean (complete paths) | Reset /100m (all valid) | Runtime mean s |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for item in summary:
        lines.append(f"| {item['split']} | {item['method']} | {item['completed']}/{item['runs']} | "
                     f"{item['errors']} | {number(item['resets_per_complete_path']['mean'])} | "
                     f"{number(item['pooled_resets_per_100m'])} | {number(item['runtime_seconds']['mean'])} |")
    lines += ["", "## Paired holdout comparisons", "",
              "Reset differences only use pairs where both completed. Positive b−a favours a. "
              "Every status pair remains in paired.csv; dispersion and per-case values are in JSON/CSV.", "",
              "| Method a | Method b | Complete pairs | Mean reset b−a |", "| --- | --- | --- | --- |"]
    selected = {"p2r", "p2r_smooth", "p2r_risk_smooth", "fixed_best", "simple_selector", "adaptive_selector"}
    pair_keys = sorted({(p["method_a"], p["method_b"]) for p in pairs
                        if p["method_a"] in selected and p["method_b"] in selected})
    for a, b in pair_keys:
        values = [p["reset_b_minus_a"] for p in pairs if p["split"] == "holdout"
                  and p["method_a"] == a and p["method_b"] == b and p["both_completed"]]
        lines.append(f"| {a} | {b} | {len(values)} | {number(statistics.mean(values) if values else None)} |")
    failures = [r for r in rows if not r["completed"]]
    lines += ["", "## Noncompletion and errors", ""]
    if not failures:
        lines.append("None: every method completed every assigned route.")
    else:
        for row in failures:
            lines.append(f"- {row['case_id']} / {row['method']}: {row['status']}; "
                         f"progress={number(row.get('progress_fraction'))}; "
                         f"reset causes={row.get('reset_reasons', {})}; error={row.get('error') or 'none'}")
    lines += ["", "## Interpretation and reproducibility", "",
              "Noncompleted runs remain in completion rates and all-valid distance-normalized summaries. "
              "Error runs have null distance and reset metrics, never artificial zero resets. "
              "Reset/100m uses actual summed virtual distance across users; zero distance is null. "
              "Complete-path resets are the total for all users in a fully completed case.", "",
              "Gain variation compares adjacent applied frames in the same mode, interrupted by resets. "
              "Translation/rotation temporal rates: 1/s; curvature temporal rate: rad/(m·s). "
              "Physical derivatives: translation 1/m, rotation 1/rad, curvature rad/m². "
              "Inactive modes are excluded; a lack of comparable samples is null. "
              "This excludes discontinuous Reset turns and never mixes gain types.", "",
              "Total gain variation and variation per actual virtual metre are also saved for smoothing "
              "ablation. Curvature variation per virtual metre has units rad/(physical m·virtual m). "
              "Physical-rate denominators include only the motion of compared continuous samples.", "",
              "Ablation: compare p2r, p2r_smooth and p2r_risk_smooth using paired.csv and "
              "ablation.json; smoothing metrics and reset outcomes are independent measures. "
              "No perceptual or real-user benefit is claimed by this simulation.", "",
              "manifest.json freezes configs and common limits; raw/ stores each simulation result; "
              "representative files preserve complete trajectories for the first case of each split. "
              "source_hashes identify dirty-tree implementation contents. Runtime is wall-clock and "
              "depends on hardware; cached selector results reuse deterministic fixed runs."]
    if selectors and "error" not in selectors:
        lines += ["", f"Selector fitting used only {len(selectors['training_case_ids'])} development cases; "
                  f"fit time {selectors['fit_seconds']:.6f}s. Model, candidate list, choices and distributions "
                  "are in selectors.json. Fixed best and simple threshold are chosen on development only."]
    elif selectors:
        lines += ["", "Selector fitting/evaluation failed: " + selectors["error"] +
                  ". Fixed-controller results remain available; see selector_error.json."]
    (output / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_benchmark(output, *, quick=False, methods=None, native_reset=False, selectors=True):
    from .registry import METHODS, make_controller
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise ValueError(f"output directory must be empty to avoid mixing benchmark runs: {output}")
    output.mkdir(parents=True, exist_ok=True)
    cases = benchmark_cases(quick)
    methods = list(methods if methods is not None else METHODS)
    methods = list(dict.fromkeys(m for m in methods if m not in FIXED_EXCLUSIONS))
    if not methods or any(m not in METHODS for m in methods):
        raise ValueError("provide at least one registered fixed method")
    if native_reset:
        # Native control is a separate complete-method comparison, never mixed
        # into the main common-reset selector training or smoothing ablation.
        selectors = False
    source_hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                     for p in sorted(Path(__file__).parent.glob("*.py"))}
    metadata = {"schema_version": 1, "quick": quick, "revision": _revision(), "source_hashes": source_hashes,
                "reset_protocol": "native_if_supported_else_common" if native_reset else "common",
                "common_gain_limits": COMMON_LIMITS, "methods": methods, "cases": cases,
                "split_policy": "disjoint actual layouts and route families, not seed-only",
                "units": {"distance": "m", "time": "s", "angle": "rad", "curvature": "rad/m"}}
    _json(output / "manifest.json", metadata)
    rows = []
    representatives = {next(c["id"] for c in cases if c["split"] == split)
                       for split in ("development", "holdout")}
    for case in cases:
        _json(output / "configs" / (case["id"] + ".json"), case["config"])
        for method in methods:
            row = {"case_id": case["id"], "split": case["split"], "seed": case["seed"],
                   "scene_family": case.get("scene_family", "unspecified"),
                   "layout_family": case["layout_family"], "path_family": case["path_family"],
                   "method": method, "reset_protocol": metadata["reset_protocol"], "error": None}
            start = time.perf_counter()
            try:
                controller = make_controller(method, common_limits=True)
                result = run_scenario(case["config"], controller, options=COMMON_LIMITS,
                                      native_reset=native_reset, record_trace=case["id"] in representatives)
                result["controller"] = method
                row.update(result_metrics(result))
                elapsed = time.perf_counter() - start
                _json(output / "raw" / (case["id"] + "__" + method + ".json"), result)
            except Exception as exc:
                elapsed = time.perf_counter() - start
                row.update(status="error", completed=False, reset_count=None, virtual_distance=None,
                           route_length=None, physical_distance=None, resets_per_100m=None,
                           reset_reasons={}, error=f"{type(exc).__name__}: {exc}")
                _json(output / "raw" / (case["id"] + "__" + method + ".json"), {"error": row["error"]})
            row["runtime_seconds"] = elapsed
            rows.append(row)
            print(f"{case['split']} {case['id']} {method}: {row['status']} "
                  f"resets={row['reset_count']} ({elapsed:.3f}s)", flush=True)
        # Persist partial metrics even if a later run is interrupted.
        _json(output / "metrics.json", rows)
    selector_info = None
    if selectors:
        try:
            selector_rows, selector_info = selector_evaluation(cases, rows, methods)
            rows.extend(selector_rows)
            _json(output / "selectors.json", selector_info)
            _json(output / "selector_model.json", selector_info["model"])
        except Exception as exc:
            selector_info = {"error": f"{type(exc).__name__}: {exc}",
                             "fixed_results_preserved": True,
                             "training_case_ids": [c["id"] for c in cases if c["split"] == "development"]}
            _json(output / "selector_error.json", selector_info)
            print("Selector unavailable: " + selector_info["error"], flush=True)
    _json(output / "representatives.json", [
        {"case_id": case["id"], "split": case["split"], "config": f"configs/{case['id']}.json",
         "results": {method: f"raw/{case['id']}__{method}.json" for method in methods}}
        for case in cases if case["id"] in representatives])
    return write_analysis(output, metadata, rows, selector_info)


def write_analysis(output, metadata, rows, selector_info=None):
    """Regenerate every comparison from recorded per-run metrics, without fitting."""
    output = Path(output)
    summaries, pairs = summarize(rows), paired_differences(rows)
    scene_summary = [{**item, "scene_family": family}
                     for family in sorted({r["scene_family"] for r in rows})
                     for item in summarize([r for r in rows if r["scene_family"] == family])]
    for filename, value in (("metrics", rows), ("summary", summaries), ("paired", pairs)):
        _json(output / (filename + ".json"), value)
        _csv(output / (filename + ".csv"), value)
    _json(output / "scene_summary.json", scene_summary)
    _csv(output / "scene_summary.csv", scene_summary)
    ablation_methods = {"p2r", "p2r_smooth", "p2r_risk_smooth"}
    _json(output / "ablation.json", {"methods": sorted(ablation_methods.intersection(metadata["methods"])),
          "reset_protocol": metadata["reset_protocol"],
          "summary": [s for s in summaries if s["method"] in ablation_methods],
          "paired": [p for p in pairs if p["method_a"] in ablation_methods and p["method_b"] in ablation_methods]})
    _report(output, metadata, rows, summaries, pairs, selector_info)
    return {"manifest": metadata, "rows": rows, "summary": summaries, "paired": pairs, "selectors": selector_info}


def regenerate_analysis(output):
    """Read saved metrics; do not rerun simulations or refit on holdout results."""
    output = Path(output)
    metadata = json.loads((output / "manifest.json").read_text(encoding="utf-8"))
    rows = json.loads((output / "metrics.json").read_text(encoding="utf-8"))
    selector_info = None
    for filename in ("selectors.json", "selector_error.json"):
        if (output / filename).is_file():
            selector_info = json.loads((output / filename).read_text(encoding="utf-8"))
            break
    result = write_analysis(output, metadata, rows, selector_info)
    _json(output / "analysis_provenance.json", {
        "source": "metrics.json; no new simulation or model fitting",
        "benchmark_source_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "metrics_sha256": hashlib.sha256((output / "metrics.json").read_bytes()).hexdigest()})
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--quick", action="store_true", help="fixed 3 development + 4 holdout smoke matrix")
    parser.add_argument("--methods", nargs="+", help="registered fixed controllers (default: all)")
    parser.add_argument("--native-reset", action="store_true", help="separate native-reset comparison; disables selectors")
    parser.add_argument("--no-selectors", action="store_true", help="run only fixed controllers")
    parser.add_argument("--summarize-only", action="store_true", help="regenerate tables/report from recorded metrics; no fitting")
    args = parser.parse_args(argv)
    try:
        if args.summarize_only:
            regenerate_analysis(args.output)
        else:
            run_benchmark(args.output, quick=args.quick, methods=args.methods,
                          native_reset=args.native_reset, selectors=not args.no_selectors)
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
