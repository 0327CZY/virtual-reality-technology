"""Independent preregistered experiment, separate from the original benchmark.

python -m rdw_sim.independent_evaluation --output independent-eval3-results --phase baseline
python -m rdw_sim.independent_evaluation --output independent-eval3-results --phase final --static-model rdw_sim/models/contextual_policy_v1.json
Final is run only after developers declare frozen source hashes. Baseline metrics
are immutable cached paired full-route runs. A final run is single-use.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import time

from .adaptive import fit_selector
from .benchmark import COMMON_LIMITS, _csv, _json, _revision, result_metrics, summarize
from .benchmark_cases import benchmark_cases
from .independent_cases import independent_cases, validate_cases
from .registry import make_controller
from .simulation import run_scenario

BASE_METHODS = ("none", "s2c", "s2o", "p2r", "arc", "apf_s2t", "p2r_smooth", "p2r_risk_smooth", "p2r_continuous")
PRIMARY_POOL = ("p2r", "apf_s2t")
PEER_ABLATION = {"predictive_peer_prediction_time": 0.0}


def canonical_hash(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def source_hashes():
    return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(Path(__file__).parent.glob("*.py"))}


def frozen_cases():
    cases = [c for c in benchmark_cases() if c["split"] == "development"] + independent_cases()
    validate_cases(cases)
    return cases


def protocol(cases):
    return {"schema": 1, "preregistered_before_outcomes": True, "revision": _revision(),
            "cases_sha256": canonical_hash(cases), "cases": cases,
            "primary_objective": ["failed_runs", "total_resets_on_complete_paired_routes"],
            "primary_comparisons": ["predictive_selector vs matched old stump and matched old 1NN (p2r/apf_s2t)",
                                    "p2r_predictive vs development-frozen strongest original fixed controller"],
            "secondary_metrics": ["pooled resets per 100m using all valid observed virtual metres",
                                  "completion fraction and all error statuses", "per-case and family regressions",
                                  "gain variation per second and per virtual metre", "fit, selection and full deploy wall seconds"],
            "target": "Reduce resets without increasing failures; report regressions and neutral/negative outcomes.",
            "original_development_cases": [c["id"] for c in cases if c["split"] == "development"],
            "original_fixed_pool": list(BASE_METHODS), "primary_selector_pool": list(PRIMARY_POOL),
            "pool_control": "Old stump and old 1NN are fit on identical original dev6 outcomes for primary pool; also original and augmented all-controller pools.",
            "oracle": "Per-case post-hoc minimum (failure, resets); unattainable outcome-informed upper bound; never selects deployed policy.",
            "failure_policy": "Every assigned run remains in denominator; exceptions have null resets, never zero. Reset comparisons require both complete; failures ranked first.",
            "split_policy": "24 new cases; six families x four independent physical layouts and paths, no rotated clones. Original six dev only in primary fit.",
            "common_gain_limits": COMMON_LIMITS, "reset_protocol": "common", "dt": .1,
            "timing_policy": "Single deterministic run per method/case; full-route runtime includes controller construction and simulation, excludes JSON IO. Cached selector deploy runtime adds measured inference including candidate prefix simulations. Fit reported separately.",
            "mechanism_ablation": {"label": "p2r_predictive_static_peers", "options": PEER_ABLATION,
                                   "scope": "dev multi-user and four independent multi_user cases only; no history velocity extrapolation, current peer discs retained"},
            "source_hashes_before_baseline": source_hashes()}


def run_fixed(case, method, output, *, controller_method=None, extra_options=None):
    row = {k: case[k] for k in ("id", "split", "scene_family", "layout_family", "path_family", "seed")}
    row["case_id"] = row.pop("id")
    row.update(method=method, reset_protocol="common", error=None)
    start = time.perf_counter()
    try:
        controller = make_controller(controller_method or method, common_limits=True)
        result = run_scenario(case["config"], controller, options={**COMMON_LIMITS, **(extra_options or {})}, native_reset=False, record_trace=False)
        row.update(result_metrics(result))
    except Exception as exc:
        result = {"error": f"{type(exc).__name__}: {exc}"}
        row.update(status="error", completed=False, reset_count=None, virtual_distance=None,
                   route_length=None, physical_distance=None, resets_per_100m=None, reset_reasons={}, error=result["error"])
    row["runtime_seconds"] = time.perf_counter() - start
    _json(output / "raw" / f"{case['id']}__{method}.json", result)
    print(f"{case['id']} {method}: {row['status']} resets={row['reset_count']} seconds={row['runtime_seconds']:.3f}", flush=True)
    return row


def baseline(output):
    cases = frozen_cases()
    output.mkdir(parents=True, exist_ok=True)
    if (output / "preregistration.json").exists():
        saved = json.loads((output / "preregistration.json").read_text(encoding="utf-8"))
        if saved["cases_sha256"] != canonical_hash(cases):
            raise ValueError("frozen cases changed")
    else:
        _json(output / "preregistration.json", protocol(cases))
    path = output / "fixed_metrics.json"
    rows = json.loads(path.read_text(encoding="utf-8")) if path.exists() else []
    cache = {(r["case_id"], r["method"]) for r in rows}
    for case in cases:
        for method in BASE_METHODS:
            if (case["id"], method) not in cache:
                rows.append(run_fixed(case, method, output))
                _json(path, rows)
    _json(output / "baseline_complete.json", {"runs": len(rows), "source_hashes": source_hashes(), "fixed_metrics_sha256": canonical_hash(rows)})


def outcome(row):
    return (int(not row["completed"]), row["reset_count"] if row.get("reset_count") is not None else math.inf)


def dose_metrics(result):
    """Motion-weighted gain distortion; engineering proxy, not human comfort."""
    applied = [g for u in result.get("users", []) for g in u.get("gains", []) if g.get("applied", True)]
    walks = [g for g in applied if g["mode"] == "walk"]
    turns = [g for g in applied if g["mode"] == "turn"]
    metres = sum(abs(g["physical_distance"]) for g in walks)
    radians = sum(abs(g["physical_turn"]) for g in turns)
    td = sum(abs(g["translation_gain"] - 1) * abs(g["physical_distance"]) for g in walks)
    rd = sum(abs(g["rotation_gain"] - 1) * abs(g["physical_turn"]) for g in turns)
    cd = sum(abs(g["curvature"]) * abs(g["physical_distance"]) for g in walks)
    return {"translation_distortion_dose_m": td, "rotation_distortion_dose_rad": rd,
            "curvature_distortion_dose_rad": cd,
            "translation_motion_weighted_abs_deviation": td / metres if metres else None,
            "rotation_motion_weighted_abs_deviation": rd / radians if radians else None,
            "curvature_motion_weighted_abs_rad_per_m": cd / metres if metres else None}


def evaluate_policy(cases, cache, label, select):
    rows, choices = [], []
    for case in cases:
        start = time.perf_counter()
        try:
            explanation = select(case["config"])
            method = explanation if isinstance(explanation, str) else explanation["method"]
            elapsed = time.perf_counter() - start
            row = dict(cache[case["id"], method])
            row.update(method=label, selected_method=method, selection_seconds=elapsed,
                       full_route_seconds=row["runtime_seconds"], runtime_seconds=row["runtime_seconds"] + elapsed,
                       reused_fixed_run=True)
            choices.append({"case_id": case["id"], "selector": label, "selected_method": method,
                            "selection_seconds": elapsed, "explanation": explanation})
        except Exception as exc:
            elapsed = time.perf_counter() - start
            row = {"case_id": case["id"], "split": case["split"], "scene_family": case["scene_family"],
                   "method": label, "status": "error", "completed": False, "reset_count": None,
                   "virtual_distance": None, "reset_reasons": {}, "runtime_seconds": elapsed,
                   "selection_seconds": elapsed, "users": len(case["config"]["users"]),
                   "error": f"{type(exc).__name__}: {exc}"}
            choices.append({"case_id": case["id"], "selector": label, "selection_seconds": elapsed, "error": row["error"]})
        rows.append(row)
    return rows, choices


def paired_comparison(rows, method, reference):
    cache = {(r["case_id"], r["method"]): r for r in rows if r["split"] == "independent_holdout"}
    ids = sorted({r["case_id"] for r in rows if r["split"] == "independent_holdout"})
    pairs = []
    for cid in ids:
        a, b = cache[cid, method], cache[cid, reference]
        both = a["completed"] and b["completed"]
        pairs.append({"case_id": cid, "scene_family": a["scene_family"], "method": method, "reference": reference,
                      "method_completed": a["completed"], "reference_completed": b["completed"],
                      "both_completed": both, "method_resets": a["reset_count"], "reference_resets": b["reset_count"],
                      "reset_delta_method_minus_reference": a["reset_count"] - b["reset_count"] if both else None,
                      "runtime_ratio": a["runtime_seconds"] / b["runtime_seconds"] if b["runtime_seconds"] else None})
    return pairs


def selector_diagnostics(rows, choices):
    held = [r for r in rows if r["split"] == "independent_holdout"]
    cache = {(r["case_id"], r["method"]): r for r in held}
    records = []
    for label in sorted({c["selector"] for c in choices}):
        selected = [r for r in held if r["method"] == label]
        pool_name = ("stage4_pool" if label.startswith("stage4_pool") else
                     "original_pool" if label.startswith("original_pool") else
                     "augmented_pool" if label.startswith("augmented_pool") else "matched")
        per_case = []
        distribution = {}
        for row in selected:
            chosen = row.get("selected_method", "ERROR")
            distribution[chosen] = distribution.get(chosen, 0) + 1
            oracle = cache[row["case_id"], pool_name + "_oracle"]
            paired = row["completed"] and oracle["completed"]
            per_case.append({"case_id": row["case_id"], "scene_family": row["scene_family"],
                             "selected_method": chosen, "oracle_method": oracle["selected_method"],
                             "reset_regret": row["reset_count"] - oracle["reset_count"] if paired else None,
                             "failure_gap": int(not row["completed"]) - int(not oracle["completed"]),
                             "selection_seconds": row.get("selection_seconds"),
                             "selection_seconds_per_user": row.get("selection_seconds", 0) / row["users"] if row.get("users") else None,
                             "deploy_seconds": row["runtime_seconds"]})
        finite = [p["reset_regret"] for p in per_case if p["reset_regret"] is not None]
        latencies = [p["selection_seconds"] for p in per_case if p["selection_seconds"] is not None]
        records.append({"selector": label, "assigned_cases": len(selected), "pool": pool_name,
                        "selection_distribution": distribution, "oracle_complete_pairs": len(finite),
                        "total_reset_regret": sum(finite), "mean_reset_regret": statistics.mean(finite) if finite else None,
                        "total_failure_gap": sum(p["failure_gap"] for p in per_case),
                        "selection_total_seconds": sum(latencies),
                        "selection_mean_seconds_per_case": statistics.mean(latencies) if latencies else None,
                        "selection_median_seconds_per_case": statistics.median(latencies) if latencies else None,
                        "selection_max_seconds_per_case": max(latencies) if latencies else None,
                        "selection_seconds_per_user": sum(latencies) / sum(r.get("users", 0) for r in selected) if sum(r.get("users", 0) for r in selected) else None,
                        "deploy_total_seconds": sum(r["runtime_seconds"] for r in selected),
                        "per_case": per_case})
    return records


def final(output, static_model=None):
    if (output / "final_complete.json").exists():
        raise ValueError("final evaluation already complete; preserve this output")
    cases = frozen_cases()
    manifest = json.loads((output / "preregistration.json").read_text(encoding="utf-8"))
    if manifest["cases_sha256"] != canonical_hash(cases):
        raise ValueError("case preregistration mismatch")
    fixed = json.loads((output / "fixed_metrics.json").read_text(encoding="utf-8"))
    baseline_meta = json.loads((output / "baseline_complete.json").read_text(encoding="utf-8"))
    if baseline_meta["fixed_metrics_sha256"] != canonical_hash(fixed):
        raise ValueError("baseline results modified")
    expected = {(c["id"], m) for c in cases for m in BASE_METHODS}
    actual = [(r["case_id"], r["method"]) for r in fixed]
    if len(actual) != len(set(actual)) or set(actual) != expected:
        raise ValueError("complete duplicate-free baseline matrix required")
    # Resolve all APIs and model files before performing expensive held-out runs.
    from .predictive_selector import PredictiveSelector
    predictor = PredictiveSelector()
    make_controller("p2r_predictive", common_limits=True)
    static = None
    if static_model:
        from .contextual_policy import ContextualPolicy
        static = ContextualPolicy.load(static_model)
    freeze = {"source_hashes": source_hashes(), "static_model": static_model,
              "static_model_sha256": hashlib.sha256(Path(static_model).read_bytes()).hexdigest() if static_model else None,
              "cases_sha256": canonical_hash(cases)}
    started_path = output / "final_started.json"
    if started_path.exists():
        previous = json.loads(started_path.read_text(encoding="utf-8"))
        # IO/report fixes may resume identical frozen algorithm/model inference.
        for key in ("static_model_sha256", "cases_sha256"):
            if previous[key] != freeze[key]:
                raise ValueError(f"cannot resume changed frozen {key}")
        previous_business = {k: v for k, v in previous["source_hashes"].items() if k != Path(__file__).name}
        current_business = {k: v for k, v in freeze["source_hashes"].items() if k != Path(__file__).name}
        if previous_business != current_business:
            raise ValueError("cannot resume changed frozen algorithms")
        _json(output / "resume_provenance.json", {"first_freeze": previous, "resumed_freeze": freeze,
                                                "reason": "identical algorithm/model/case freeze; infrastructure recovery only"})
        partial = output / "final_fixed_metrics.json"
        if partial.exists():
            fixed = json.loads(partial.read_text(encoding="utf-8"))
    else:
        _json(started_path, freeze)
    known = {(r["case_id"], r["method"]) for r in fixed}
    for case in cases:
        if (case["id"], "p2r_predictive") not in known:
            fixed.append(run_fixed(case, "p2r_predictive", output))
        if case["scene_family"] == "multi_user" and (case["id"], "p2r_predictive_static_peers") not in known:
            fixed.append(run_fixed(case, "p2r_predictive_static_peers", output,
                                   controller_method="p2r_predictive", extra_options=PEER_ABLATION))
        _json(output / "final_fixed_metrics.json", fixed)
    for row in fixed:
        raw = json.loads((output / "raw" / f"{row['case_id']}__{row['method']}.json").read_text(encoding="utf-8"))
        row.update(dose_metrics(raw))
    cache = {(r["case_id"], r["method"]): r for r in fixed}
    dev = {c["id"]: c["config"] for c in cases if c["split"] == "development"}
    dev_rows = [r for r in fixed if r["split"] == "development"]
    rows, choices, models, fits = list(fixed), [], {}, {}
    def add(label, callback):
        new_rows, explanations = evaluate_policy(cases, cache, label, callback)
        rows.extend(new_rows)
        choices.extend(explanations)
    for pool_name, pool in (("matched", PRIMARY_POOL), ("stage4_pool", BASE_METHODS[:-1]), ("original_pool", BASE_METHODS), ("augmented_pool", BASE_METHODS + ("p2r_predictive",))):
        start = time.perf_counter()
        model = fit_selector(dev, dev_rows, pool)
        fits[pool_name] = time.perf_counter() - start
        models[pool_name] = model.to_dict()
        add(f"{pool_name}_fixed", lambda cfg, m=model: m.fixed_method)
        add(f"{pool_name}_stump", model.simple_select)
        add(f"{pool_name}_1nn", model.select)
        for case in cases:
            oracle = min(pool, key=lambda m: outcome(cache[case["id"], m]))
            row = dict(cache[case["id"], oracle])
            row.update(method=f"{pool_name}_oracle", selected_method=oracle, posthoc_oracle=True)
            rows.append(row)
    add("predictive_selector", predictor.explain)
    if static:
        add("expanded_static", static.explain)
        add("expanded_stump", static.simple_select)
        add("expanded_1nn", static.nearest_select)
        add("expanded_fixed", lambda cfg: static.data["fitted"]["base"]["fixed_method"])
        models["expanded_static"] = static.to_dict()
        fits["expanded_static_fit_seconds"] = static.data.get("provenance", {}).get("fitting_seconds")
        fits["expanded_static_training_simulation_seconds"] = static.data.get("provenance", {}).get("candidate_runtime_seconds")
    comparisons = [("predictive_selector", "matched_fixed"), ("predictive_selector", "matched_stump"),
                   ("predictive_selector", "matched_1nn"), ("p2r_predictive", "original_pool_fixed"),
                   ("p2r_predictive", "p2r"), ("p2r_predictive", "p2r_continuous"),
                   ("p2r_predictive", "arc"), ("p2r_predictive", "apf_s2t")]
    if static:
        comparisons += [("expanded_static", "expanded_stump"), ("expanded_static", "expanded_1nn"), ("expanded_static", "expanded_fixed")]
    pairs = [p for a, b in comparisons for p in paired_comparison(rows, a, b)]
    pairs += paired_comparison([r for r in rows if r["scene_family"] == "multi_user"],
                               "p2r_predictive", "p2r_predictive_static_peers")
    summary = summarize(rows)
    _json(output / "metrics.json", rows)
    _csv(output / "metrics.csv", rows)
    _json(output / "summary.json", summary)
    _csv(output / "summary.csv", summary)
    _json(output / "paired.json", pairs)
    _csv(output / "paired.csv", pairs)
    _json(output / "models.json", {"models": models, "fit_seconds": fits})
    _json(output / "choices.json", choices)
    _json(output / "selector_diagnostics.json", selector_diagnostics(rows, choices))
    _json(output / "family_summary.json", [{**s, "scene_family": family} for family in sorted({r["scene_family"] for r in rows}) for s in summarize([r for r in rows if r["scene_family"] == family])])
    report(output, summary, pairs, models, fits, rows)
    _json(output / "final_complete.json", {"source_hashes": source_hashes(), "rows": len(rows), "metrics_sha256": canonical_hash(rows)})


def report(output, summary, pairs, models, fits, rows):
    lines = ["# Independent evaluation 3", "", "Preregistered 24 unseen routes, six families × four distinct physical layouts. All runs share common reset and gain limits. Training for primary selectors uses only original dev6. Negative reset delta favours the new method.", "", "| Method | Complete / assigned | Errors | Complete-path reset sum | Observed virtual m | Pooled reset /100m | Mean deploy s |", "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for s in summary:
        if s["split"] != "independent_holdout":
            continue
        group = [r for r in rows if r["split"] == s["split"] and r["method"] == s["method"]]
        observed = sum(r.get("virtual_distance") or 0 for r in group)
        resets = sum(r["reset_count"] for r in group if r["completed"])
        lines.append(f"| {s['method']} | {s['completed']}/{len(group)} | {s['errors']} | {resets} | {observed:.3f} | {s['pooled_resets_per_100m']} | {s['runtime_seconds']['mean']:.5f} |")
    lines += ["", "| Method | Reference | Complete pairs / 24 | Reset delta sum | Wins / ties / losses | Worst case delta | Mean runtime ratio |", "| --- | --- | ---: | ---: | ---: | ---: | ---: |"]
    for a, b in sorted({(p["method"], p["reference"]) for p in pairs}):
        group = [p for p in pairs if p["method"] == a and p["reference"] == b]
        deltas = [p["reset_delta_method_minus_reference"] for p in group if p["both_completed"]]
        lines.append(f"| {a} | {b} | {len(deltas)}/{len(group)} | {sum(deltas)} | {sum(d < 0 for d in deltas)}/{sum(d == 0 for d in deltas)}/{sum(d > 0 for d in deltas)} | {max(deltas) if deltas else None} | {statistics.mean(p['runtime_ratio'] for p in group if p['runtime_ratio'] is not None):.3f} |")
    lines += ["", f"Strong original fixed baseline chosen on dev only: `{models['original_pool']['fixed_method']}`.", f"Fit wall seconds: `{fits}`.", "", "All noncompleted and exception runs remain in the assigned denominator. Unknown resets are null. Complete-path sums and reset deltas use completed runs/pairs, with their denominators shown. Pooled rates use all observed non-error metres and resets, including incomplete runs. Oracle choices use outcomes and are upper bounds only. No rollout decision uses these full-route outcome caches.", "", "Selection latency is real inference wall time; predictive prefix simulations are included. Reported deployment time adds one cached full route to inference; no duplicate final simulation is charged. It is a simulation timing proxy, not headset FPS or a human comfort measurement.", "", "Per-case regressions and runtime ratios: paired.csv; all statuses and gain variations: metrics.csv; per-family summaries: family_summary.json; full choice diagnostics: choices.json. Each raw run is preserved. Reproduce baseline then final using module docstring commands. Check preregistration.json, baseline_complete.json and final_complete.json for source/case/data hashes.", "", "## Failures", ""]
    failures = [r for r in rows if not r["completed"]]
    lines += [f"- {r['case_id']} / {r['method']}: {r['status']}; {r.get('error')}" for r in failures] or ["None."]
    diagnostics = json.loads((output / "selector_diagnostics.json").read_text(encoding="utf-8"))
    lines += ["", "## Selector oracle regret and actual cost", "", "| Selector | Oracle pairs | Total reset regret | Mean selection ms / case | Selection ms / user | Total deploy s | Selected methods |", "| --- | ---: | ---: | ---: | ---: | ---: | --- |"]
    for d in diagnostics:
        lines.append(f"| {d['selector']} | {d['oracle_complete_pairs']}/{d['assigned_cases']} | {d['total_reset_regret']} | {(d['selection_mean_seconds_per_case'] or 0)*1000:.4f} | {(d['selection_seconds_per_user'] or 0)*1000:.4f} | {d['deploy_total_seconds']:.4f} | {d['selection_distribution']} |")
    lines += ["", "## Family-specific regressions", "", "Each entry is method minus reference on complete pairs; wins/ties/losses always include every complete pair in that family.", "", "| Method | Reference | Family | Complete / assigned | Reset delta sum | Wins / ties / losses |", "| --- | --- | --- | ---: | ---: | ---: |"]
    for a, b in sorted({(p["method"], p["reference"]) for p in pairs}):
        for family in sorted({p["scene_family"] for p in pairs if p["method"] == a and p["reference"] == b}):
            group = [p for p in pairs if p["method"] == a and p["reference"] == b and p["scene_family"] == family]
            ds = [p["reset_delta_method_minus_reference"] for p in group if p["both_completed"]]
            lines.append(f"| {a} | {b} | {family} | {len(ds)}/{len(group)} | {sum(ds)} | {sum(d<0 for d in ds)}/{sum(d==0 for d in ds)}/{sum(d>0 for d in ds)} |")
    lines += ["", "## Distortion and smoothing proxies", "", "Applied-motion gain dose and continuous-mode total variation are engineering descriptors. They do not establish perceived comfort.", "", "| Method | Assigned / complete | Translation dose m | Rotation dose rad | Curvature dose rad | Mean curvature TV/s | Mean curvature TV/virtual m |", "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for method in ("p2r", "apf_s2t", "p2r_continuous", "p2r_predictive", "p2r_predictive_static_peers"):
        group = [r for r in rows if r["split"] == "independent_holdout" and r["method"] == method]
        tvs = [r["curvature_variation_per_second"] for r in group if r.get("curvature_variation_per_second") is not None]
        tvm = [r["curvature_variation_per_virtual_m"] for r in group if r.get("curvature_variation_per_virtual_m") is not None]
        lines.append(f"| {method} | {len(group)}/{sum(r['completed'] for r in group)} | {sum(r.get('translation_distortion_dose_m',0) for r in group):.5f} | {sum(r.get('rotation_distortion_dose_rad',0) for r in group):.5f} | {sum(r.get('curvature_distortion_dose_rad',0) for r in group):.5f} | {statistics.mean(tvs) if tvs else None} | {statistics.mean(tvm) if tvm else None} |")
    (output / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--phase", choices=("baseline", "final", "analyze"), required=True)
    parser.add_argument("--static-model")
    args = parser.parse_args()
    if args.phase == "baseline":
        baseline(args.output)
    elif args.phase == "final":
        final(args.output, args.static_model)
    else:
        # Regenerate presentation from preserved outcomes, without inference,
        # retraining, controller runs, or modifications to recorded metrics.
        rows = json.loads((args.output / "metrics.json").read_text(encoding="utf-8"))
        pairs = json.loads((args.output / "paired.json").read_text(encoding="utf-8"))
        fitted = json.loads((args.output / "models.json").read_text(encoding="utf-8"))
        report(args.output, summarize(rows), pairs, fitted["models"], fitted["fit_seconds"], rows)
        _json(args.output / "analysis_provenance.json", {"source": "preserved metrics/paired/models/selector_diagnostics; no inference or fitting",
                                                        "metrics_sha256": canonical_hash(rows)})


if __name__ == "__main__":
    main()
