"""Final, unseen evaluation of executed online control; never a tuning set.

python -m rdw_sim.online_independent --output online-independent-results --phase baseline
python -m rdw_sim.online_independent --output online-independent-results --phase final --algorithm-sha256 HASH
python -m rdw_sim.online_independent --output online-independent-results --phase analyze

Only four relevant fixed controllers are run. Existing frozen selectors reuse
those paired runs; the online controller executes its own complete trajectory.
"""
from __future__ import annotations

import argparse
from collections import Counter
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import statistics
import time

from .adaptive import SelectionModel
from .benchmark import COMMON_LIMITS, _csv, _json, result_metrics
from .benchmark_cases import _case, _user, rectangle, benchmark_cases
from .contextual_policy import ContextualPolicy
from .independent_cases import independent_cases, validate_cases
from .independent_evaluation import canonical_hash, dose_metrics, evaluate_policy
from .registry import make_controller
from .simulation import run_scenario
from .smoothing_benchmark import fresh_cases, steering_metrics

FIXED = ("p2r", "apf_s2t", "p2r_continuous", "p2r_predictive")
MODEL_PATH = Path(__file__).with_name("models") / "contextual_policy_v1.json"
ORIGINAL_MODEL = Path(__file__).with_name("models") / "original_dev6_p2r_apf_selector.json"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def cases():
    r = rectangle
    specs = [
        ("benign", r(21, 16), (6, 5), [[4, 6], [21, 11], [13, 23]], .47, {}),
        ("benign", [[2, 0], [16, 0], [21, 5], [21, 13], [15, 18], [5, 18], [0, 12], [0, 4]], (7, 8), [[7, 5], [24, 5], [16, 18], [5, 16]], -1.13, {}),
        ("benign", [[0, 0], [23, 0], [19, 15], [3, 15]], (9, 5), [[6, 6], [19, 22], [25, 9]], 2.31, {}),
        ("constrained", [[0, 0], [19, 0], [19, 4], [11, 4], [11, 10], [6, 10], [6, 4], [0, 4]], (8, 2), [[5, 5], [21, 8], [12, 18], [4, 12]], 1.01, {}),
        ("constrained", [[0, 0], [4.8, 0], [4.8, 8], [9, 8], [9, 14], [4.8, 14], [4.8, 21], [0, 21]], (2.3, 6), [[5, 4], [7, 21], [19, 16], [13, 7]], -2.44, {}),
        ("constrained", [[0, 0], [18, 0], [18, 7], [10, 7], [10, 15], [0, 15]], (5, 5), [[4, 4], [20, 15], [7, 21], [7, 9]], .88, {}),
        ("clutter", r(17, 16), (3, 4), [[4, 4], [23, 10], [11, 22]], -1.72, {"obstacles": [[[6, 3], [9, 4], [7, 8]], [[10, 10], [14, 10], [14, 13], [10, 13]]]}),
        ("clutter", [[0, 0], [20, 0], [20, 17], [0, 17]], (4, 6), [[5, 5], [23, 5], [17, 20], [5, 16]], 2.76, {"obstacles": [[[7, 2], [9, 2], [9, 7], [7, 7]], [[11, 8], [15, 8], [15, 10], [11, 10]], [[4, 11], [7, 11], [7, 14], [4, 14]]]}),
        ("clutter", [[0, 0], [18, 0], [21, 8], [17, 17], [0, 17]], (4, 4), [[4, 5], [20, 17], [8, 23], [5, 12]], -.63, {"obstacles": [[[6, 6], [10, 6], [10, 9], [6, 9]], [[13, 3], [16, 3], [16, 12], [13, 12]]]}),
        ("enclosed", r(15, 11), (5, 5), [[3, 3], [22, 3], [22, 16], [4, 16]], 1.83, {"virtual_border": r(26, 21), "virtual_obstacles": [[[8, 7], [15, 7], [15, 11], [8, 11]]]}),
        ("enclosed", [[0, 0], [18, 0], [16, 14], [2, 16], [0, 8]], (6, 5), [[4, 4], [4, 21], [21, 21], [21, 7]], -2.08, {"obstacles": [[[9, 7], [12, 7], [12, 10], [9, 10]]], "virtual_border": r(25, 25), "virtual_obstacles": [[[9, 6], [13, 6], [13, 15], [9, 15]]]}),
        ("enclosed", r(11, 18), (4, 7), [[3, 3], [21, 3], [21, 13], [12, 13], [12, 21], [3, 21]], .14, {"virtual_border": [[0, 0], [25, 0], [25, 17], [16, 17], [16, 25], [0, 25]], "virtual_obstacles": [[[6, 8], [9, 8], [9, 17], [6, 17]]]}),
        ("multi_user", r(19, 16), (0, 0), [], 0, {"users": [_user((4, 7), (4, 5), [[23, 5], [15, 18]], .63, "a"), _user((14, 8), (24, 16), [[7, 16], [7, 6]], -2.34, "b")]}),
        ("multi_user", [[0, 0], [20, 0], [22, 10], [15, 19], [0, 19]], (0, 0), [], 0, {"users": [_user((4, 9), (4, 6), [[22, 10]], -.38, "a"), _user((11, 4), (11, 4), [[11, 23]], 2.01, "b"), _user((17, 13), (24, 22), [[7, 15]], -2.7, "c")]}),
        ("multi_user", r(22, 12), (0, 0), [], 0, {"obstacles": [[[10, 4], [12, 4], [12, 8], [10, 8]]], "users": [_user((4, 3), (4, 4), [[23, 12], [12, 21]], 1.23, "a"), _user((17, 9), (25, 19), [[8, 9], [19, 4]], -1.82, "b")]}),
    ]
    result, counts = [], Counter()
    for family, border, start, route, physical_angle, extras in specs:
        counts[family] += 1
        cid = f"online_unseen_{family}_{counts[family]}"
        case = _case(cid, "online_unseen_holdout", 4701 + len(result), cid + "_layout", cid + "_path",
                     border, start, route, **extras)
        case["scene_family"] = family
        if not extras.get("users"):
            u = case["config"]["users"][0]
            u["initial_user_phys"]["angle"] = physical_angle
            a, b = route[:2]
            u["initial_user_virt"]["angle"] = math.atan2(b[1] - a[1], b[0] - a[0]) + .23 * (-1 if len(result) % 2 else 1)
        result.append(case)
    return deepcopy(result)


def geometry_key(case):
    cfg = case["config"]
    return canonical_hash({k: cfg.get(k, []) for k in ("border_phys", "obstacles_phys", "border_virt", "obstacles_virt")})


def route_key(case):
    return canonical_hash([{"start": [u["initial_user_virt"]["x"], u["initial_user_virt"]["y"]], "poi": u["poi"]} for u in case["config"]["users"]])


def validate():
    from .contextual_training import development_cases
    new = cases()
    old = benchmark_cases() + fresh_cases() + independent_cases() + development_cases()
    path = Path("contextual-development/cases.json")
    if path.exists():
        old += json.loads(path.read_text(encoding="utf-8"))
    validate_cases(new)
    require(Counter(c["scene_family"] for c in new) == dict(benign=3, constrained=3, clutter=3, enclosed=3, multi_user=3), "five balanced three-case families required")
    require(len({geometry_key(c) for c in new}) == len(new), "new layouts must be distinct")
    require(not {geometry_key(c) for c in new} & {geometry_key(c) for c in old}, "layout overlaps previous case batch")
    require(not {route_key(c) for c in new} & {route_key(c) for c in old}, "route overlaps previous case batch")
    require(not {c["id"] for c in new} & {c["id"] for c in old}, "case IDs overlap previous batch")
    for case in new:
        result = run_scenario(case["config"], lambda *args: (1, 1, 0), options={"max_steps": 0})
        require(result["status"] == "timeout", "zero-step geometry validation failed")
        require(all(u["progress"]["route_length"] > 0 for u in result["users"]), "all prescribed routes must have positive length")
    return {"new_cases": len(new), "excluded_previous_cases_including_duplicate_manifests": len(old),
            "distinct_new_layouts_and_routes": True, "all_virtual_swept_routes_and_initial_physical_discs_valid": True}


class ObservedController:
    """Measure calls without modifying commands, state, feedback or lifecycle."""
    def __init__(self, controller):
        self.controller = controller
        self.calls = 0
        self.seconds = 0.0
        self.max_seconds = 0.0

    def gains(self, state):
        start = time.perf_counter()
        try:
            return self.controller.gains(state)
        finally:
            elapsed = time.perf_counter() - start
            self.calls += 1
            self.seconds += elapsed
            self.max_seconds = max(self.max_seconds, elapsed)

    def on_reset(self, state):
        callback = getattr(self.controller, "on_reset", None)
        if callback:
            callback(state)

    def reset(self, state, reason):
        callback = getattr(self.controller, "reset", None)
        return callback(state, reason) if callback else None

    def diagnostics(self):
        leaf = self.controller
        while hasattr(leaf, "controller"):
            leaf = leaf.controller
        callback = getattr(leaf, "diagnostics", None)
        return callback() if callable(callback) else {}


def source_hashes():
    names = ("controllers.py", "apf_s2t.py", "continuous_curvature.py", "predictive_curvature.py", "online_selector.py", "online_independent.py",
             "geometry.py", "simulation.py", "control_api.py", "adaptive.py", "contextual_policy.py", "registry.py",
             "benchmark.py", "benchmark_cases.py", "independent_cases.py", "independent_evaluation.py", "smoothing_benchmark.py")
    root = Path(__file__).parent
    return {n: hashlib.sha256((root / n).read_bytes()).hexdigest() for n in names if (root / n).exists()}


def run(case, method, output):
    row = {"case_id": case["id"], "split": case["split"], "scene_family": case["scene_family"], "method": method, "error": None}
    start = time.perf_counter()
    observed = None
    try:
        observed = ObservedController(make_controller(method, common_limits=True))
        raw = run_scenario(case["config"], observed, options=COMMON_LIMITS, native_reset=False, record_trace=True)
        elapsed = time.perf_counter() - start
        row.update(result_metrics(raw))
        row.update(dose_metrics(raw))
        row.update(steering_metrics(raw))
        row["diagnostics"] = observed.diagnostics()
    except Exception as exc:
        elapsed = time.perf_counter() - start
        raw = {"error": f"{type(exc).__name__}: {exc}"}
        row.update(status="error", completed=False, reset_count=None, virtual_distance=None, reset_reasons={}, error=raw["error"])
    row.update(runtime_seconds=elapsed, controller_call_seconds=observed.seconds if observed else None,
               controller_calls=observed.calls if observed else None,
               controller_mean_call_seconds=observed.seconds / observed.calls if observed and observed.calls else None,
               controller_max_call_seconds=observed.max_seconds if observed else None)
    _json(output / "raw" / f"{case['id']}__{method}.json", raw)
    print(f"{case['id']} {method}: {row['status']} resets={row['reset_count']} runtime={elapsed:.3f}s", flush=True)
    return row


def load_models():
    original = json.loads(ORIGINAL_MODEL.read_text(encoding="utf-8"))
    model = SelectionModel.from_dict(original)
    static = ContextualPolicy.load(MODEL_PATH)
    return model, static, {"original_dev6_selector_sha256": canonical_hash(original),
                           "expanded_static_model_sha256": hashlib.sha256(MODEL_PATH.read_bytes()).hexdigest()}


def baseline(output):
    output.mkdir(parents=True, exist_ok=True)
    validation = validate()
    old, static, models = load_models()
    frozen = cases()
    manifest = {"cases": frozen, "cases_sha256": canonical_hash(frozen), "geometry_validation": validation,
                "primary_objective": ["failed_runs", "total_resets_on_equal_completed_routes"],
                "primary_comparisons": ["adaptive_online vs fixed APF-S2T", "adaptive_online vs original frozen dev6 threshold"],
                "secondary_comparisons": ["P2R", "p2r_continuous", "p2r_predictive", "expanded static"],
                "secondary_metrics": ["actual end-to-end deployment seconds", "timed controller-call seconds and count",
                                      "per-candidate selections/calls, switches and score diagnostics", "per-case and family win/tie/loss",
                                      "common-reset gain variation, steering integral and distortion dose"],
                "models": models, "model_fit_policy": "Load previously frozen original dev6 threshold/1NN and expanded static; no retraining or prefix simulation.",
                "fixed_methods": list(FIXED), "common_gain_limits": COMMON_LIMITS, "reset_protocol": "common",
                "oracle_policy": "minimum of four fixed whole-route outcomes is a retrospective static whole-route comparator, not a dynamic oracle or guaranteed online bound because physical trajectories differ",
                "failure_policy": "Every assigned run remains in denominator; unknown resets null; paired reset deltas only when both complete.",
                "source_hashes_at_registration": source_hashes()}
    path = output / "preregistration.json"
    if path.exists():
        existing = json.loads(path.read_text(encoding="utf-8"))
        require(existing["cases_sha256"] == manifest["cases_sha256"], "registered cases changed")
        require(existing["models"] == models, "registered frozen models changed")
    else:
        _json(path, manifest)
    cache_path = output / "baseline_metrics.json"
    rows = json.loads(cache_path.read_text(encoding="utf-8")) if cache_path.exists() else []
    done = {(r["case_id"], r["method"]) for r in rows}
    for case in frozen:
        for method in FIXED:
            if (case["id"], method) not in done:
                rows.append(run(case, method, output))
                _json(cache_path, rows)
    _json(output / "baseline_complete.json", {"metrics_sha256": canonical_hash(rows), "runs": len(rows), "source_hashes": source_hashes()})


def final(output, expected_hash):
    if (output / "final_complete.json").exists():
        raise ValueError("final evaluation already complete")
    frozen = cases()
    manifest = json.loads((output / "preregistration.json").read_text(encoding="utf-8"))
    require(canonical_hash(frozen) == manifest["cases_sha256"], "registered cases changed")
    old, static, model_hashes = load_models()
    require(model_hashes == manifest["models"], "registered models changed")
    hashes = source_hashes()
    expected_hash = expected_hash.strip().casefold() if isinstance(expected_hash, str) else None
    if not expected_hash or hashes.get("online_selector.py") != expected_hash:
        raise ValueError("require matching developer-declared online_selector.py SHA256")
    original = json.loads((output / "baseline_metrics.json").read_text(encoding="utf-8"))
    complete = json.loads((output / "baseline_complete.json").read_text(encoding="utf-8"))
    require(canonical_hash(original) == complete["metrics_sha256"], "baseline data changed")
    require({(r["case_id"], r["method"]) for r in original} == {(c["id"], m) for c in frozen for m in FIXED}, "complete paired baseline required")
    require(len(original) == len(frozen) * len(FIXED), "duplicate baseline records")
    for name in ("controllers.py", "apf_s2t.py", "continuous_curvature.py", "predictive_curvature.py", "simulation.py", "geometry.py"):
        require(hashes[name] == complete["source_hashes"][name], f"baseline source changed: {name}")
    make_controller("adaptive_online", common_limits=True)
    lock = {"source_hashes": hashes, "algorithm_sha256": expected_hash, "models": model_hashes, "cases_sha256": canonical_hash(frozen)}
    lock_path = output / "final_started.json"
    if lock_path.exists():
        require(json.loads(lock_path.read_text(encoding="utf-8")) == lock, "frozen algorithm changed after held-out execution")
    else:
        _json(lock_path, lock)
    online_path = output / "online_metrics.json"
    online = json.loads(online_path.read_text(encoding="utf-8")) if online_path.exists() else []
    done = {r["case_id"] for r in online}
    for case in frozen:
        if case["id"] not in done:
            online.append(run(case, "adaptive_online", output))
            _json(online_path, online)
    fixed_cache = {(r["case_id"], r["method"]): r for r in original}
    rows, choices = original + online, []
    for label, choose in (("old_threshold", old.simple_select), ("old_1nn", old.select),
                          ("expanded_static", static.explain), ("expanded_threshold", static.simple_select)):
        selected, explanation = evaluate_policy(frozen, fixed_cache, label, choose)
        rows += selected
        choices += explanation
    for case in frozen:
        winner = min(FIXED, key=lambda m: (not fixed_cache[case["id"], m]["completed"],
                     fixed_cache[case["id"], m]["reset_count"] if fixed_cache[case["id"], m]["reset_count"] is not None else math.inf))
        row = dict(fixed_cache[case["id"], winner], method="static_whole_route_best", selected_method=winner,
                   retrospective_static_comparator=True, dynamic_oracle=False)
        rows.append(row)
    _json(output / "metrics.json", rows)
    _csv(output / "metrics.csv", rows)
    _json(output / "choices.json", choices)
    analyze(output)
    require(source_hashes() == hashes, "algorithm source changed during final")
    _json(output / "final_complete.json", {"source_hashes": hashes, "metrics_sha256": canonical_hash(rows),
                                           "physical_simulations": len(original) + len(online), "recorded_rows": len(rows)})


def analyze(output):
    rows = json.loads((output / "metrics.json").read_text(encoding="utf-8"))
    summaries = []
    for method in sorted({r["method"] for r in rows}):
        group = [r for r in rows if r["method"] == method]
        valid = [r for r in group if r["status"] != "error"]
        metres = sum(r["virtual_distance"] for r in valid)
        resets = sum(r["reset_count"] for r in valid)
        summaries.append({"method": method, "assigned": len(group), "completed": sum(r["completed"] for r in group),
                          "failed_runs": sum(not r["completed"] for r in group), "errors": sum(r["status"] == "error" for r in group),
                          "observed_resets": resets, "observed_virtual_metres": metres,
                          "pooled_resets_per_100m": resets * 100 / metres if metres else None,
                          "total_deploy_seconds": sum(r["runtime_seconds"] for r in group),
                          "mean_deploy_seconds": statistics.mean(r["runtime_seconds"] for r in group),
                          "total_controller_seconds": sum(r.get("controller_call_seconds") or 0 for r in group),
                          "controller_calls": sum(r.get("controller_calls") or 0 for r in group),
                          "curvature_variation_per_virtual_m": sum(r.get("curvature_total_variation") or 0 for r in valid) / metres if metres else None,
                          "steering_integral_rad": sum(r.get("steering_integral_rad") or 0 for r in valid)})
    cache = {(r["case_id"], r["method"]): r for r in rows}
    pairs = []
    for case in cases():
        a = cache[case["id"], "adaptive_online"]
        for reference in FIXED + ("old_threshold", "old_1nn", "expanded_static", "expanded_threshold", "static_whole_route_best"):
            b = cache[case["id"], reference]
            both = a["completed"] and b["completed"]
            pairs.append({"case_id": case["id"], "scene_family": case["scene_family"], "method": "adaptive_online", "reference": reference,
                          "method_completed": a["completed"], "reference_completed": b["completed"],
                          "method_resets": a["reset_count"], "reference_resets": b["reset_count"], "both_completed": both,
                          "reset_delta": a["reset_count"] - b["reset_count"] if both else None,
                          "deploy_delta_seconds": a["runtime_seconds"] - b["runtime_seconds"],
                          "static_comparator_only": reference == "static_whole_route_best"})
    comparisons = []
    for reference in FIXED + ("old_threshold", "old_1nn", "expanded_static", "expanded_threshold", "static_whole_route_best"):
        for family in ("all",) + tuple(sorted({c["scene_family"] for c in cases()})):
            group = [p for p in pairs if p["reference"] == reference and (family == "all" or p["scene_family"] == family)]
            deltas = [p["reset_delta"] for p in group if p["both_completed"]]
            comparisons.append({"reference": reference, "family": family, "assigned_pairs": len(group), "complete_pairs": len(deltas),
                                "reset_delta_sum": sum(deltas), "wins": sum(d < 0 for d in deltas), "ties": sum(d == 0 for d in deltas),
                                "losses": sum(d > 0 for d in deltas), "worst_case_delta": max(deltas) if deltas else None})
    for name, value in (("summary", summaries), ("paired", pairs), ("comparisons", comparisons)):
        _json(output / (name + ".json"), value)
        _csv(output / (name + ".csv"), value)
    _json(output / "online_diagnostics.json", [{"case_id": r["case_id"], "scene_family": r["scene_family"],
          "controller_calls": r.get("controller_calls"), "controller_call_seconds": r.get("controller_call_seconds"),
          "diagnostics": r.get("diagnostics", {})} for r in rows if r["method"] == "adaptive_online"])
    executed = [r for r in rows if r["method"] == "adaptive_online"]
    aggregate = {"assigned_cases": len(executed), "completed_cases": sum(r["completed"] for r in executed),
                 "actual_controller_calls": sum(r.get("controller_calls") or 0 for r in executed),
                 "actual_controller_seconds": sum(r.get("controller_call_seconds") or 0 for r in executed),
                 "actual_deploy_seconds": sum(r["runtime_seconds"] for r in executed),
                 "selected_frames_policy": "Candidate producing each issued gains command, including proposals subsequently rejected by the simulator; not an applied-motion count.",
                 "per_case": [{"case_id": r["case_id"], **r.get("diagnostics", {})} for r in executed],
                 "interpretation": "Safety scores and rescue counts describe internal predictions; they do not establish real-world collision probability or counterfactual trajectory superiority."}
    for key in ("decisions", "switches", "reset_notifications", "predicted_samples", "rescue_decisions", "advantage_sum"):
        aggregate[key] = sum(r.get("diagnostics", {}).get(key, 0) for r in executed)
    for key in ("candidate_calls", "selected_frames"):
        aggregate[key] = {method: sum(r.get("diagnostics", {}).get(key, {}).get(method, 0) for r in executed)
                          for method in ("p2r", "apf_s2t")}
    aggregate["mean_predicted_advantage_per_decision"] = aggregate["advantage_sum"] / aggregate["decisions"] if aggregate["decisions"] else None
    aggregate["mean_controller_call_seconds"] = aggregate["actual_controller_seconds"] / aggregate["actual_controller_calls"] if aggregate["actual_controller_calls"] else None
    aggregate["missing_diagnostics_cases"] = [r["case_id"] for r in executed if not r.get("diagnostics")]
    _json(output / "online_aggregate.json", aggregate)
    lines = ["# Final unseen online-control evaluation", "", "Fifteen previously unseen cases, five families × three distinct layouts and routes; real varied initial orientations. Common reset, gains, timestep and paths. Existing models are frozen; no prefix simulations or refitting. Online control executes its own whole route.", "", "| Method | Complete / assigned | Reset sum (observed) | Virtual m | Reset /100m | Deploy total s | Controller total s | Curvature TV / virtual m |", "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for s in summaries:
        lines.append(f"| {s['method']} | {s['completed']}/{s['assigned']} | {s['observed_resets']} | {s['observed_virtual_metres']:.3f} | {s['pooled_resets_per_100m']} | {s['total_deploy_seconds']:.4f} | {s['total_controller_seconds']:.4f} | {s['curvature_variation_per_virtual_m']} |")
    lines += ["", "| Reference | Family | Complete / assigned pairs | Online minus reference resets | Wins / ties / losses | Worst regression |", "| --- | --- | ---: | ---: | ---: | ---: |"]
    for c in comparisons:
        lines.append(f"| {c['reference']} | {c['family']} | {c['complete_pairs']}/{c['assigned_pairs']} | {c['reset_delta_sum']} | {c['wins']}/{c['ties']}/{c['losses']} | {c['worst_case_delta']} |")
    lines += ["", "The primary tests compare online control with fixed APF-S2T and the previously frozen original threshold. Other fixed and frozen static policies are secondary. Every failure remains in its assigned denominator; reset deltas require both routes complete and unknown error resets remain null.", "", "The retrospective minimum of four fixed whole-route outcomes is a static comparator only. Its controllers follow different physical trajectories. It is neither a dynamic oracle nor a guaranteed lower bound for the online controller. Physical traces of the online runs are saved in raw/.", "", "Timing is measured actual simulation wall time and instrumented gains calls; timer bookkeeping is included in deployment wall time. These are single-run compute measurements, not headset FPS or human comfort. TV, steering dose and scoring diagnostics are engineering proxies. Candidate counts and switches describe actual online decisions, not hypothetical full-route candidate runs.", "", "Machine-readable evidence: preregistration.json, metrics.json/CSV, paired.json/CSV, comparisons.json/CSV, online_diagnostics.json, choices.json and raw/. Original baseline and final frozen hashes are preserved. Analyze-only regenerates tables without controller calls or tuning."]
    lines += ["", "## Executed online decisions", "", f"Decisions: {aggregate['decisions']}; switches: {aggregate['switches']}; actual gains calls: {aggregate['actual_controller_calls']}; evaluated prediction samples: {aggregate['predicted_samples']}.",
              f"Candidate calls: {aggregate['candidate_calls']}; command frames by candidate, including rejected proposals: {aggregate['selected_frames']}. Predicted rescue decisions: {aggregate['rescue_decisions']}; mean predicted advantage per decision: {aggregate['mean_predicted_advantage_per_decision']}.",
              "", "| Case | Decisions | Switches | P2R frames | APF frames | P2R calls | APF calls | Controller s |", "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in executed:
        d = r.get("diagnostics", {})
        frames, calls = d.get("selected_frames", {}), d.get("candidate_calls", {})
        lines.append(f"| {r['case_id']} | {d.get('decisions')} | {d.get('switches')} | {frames.get('p2r')} | {frames.get('apf_s2t')} | {calls.get('p2r')} | {calls.get('apf_s2t')} | {r.get('controller_call_seconds')} |")
    (output / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--phase", choices=("baseline", "final", "analyze", "validate"), required=True)
    parser.add_argument("--algorithm-sha256")
    args = parser.parse_args()
    if args.phase == "validate":
        print(json.dumps(validate()))
    elif args.phase == "baseline":
        baseline(args.output)
    elif args.phase == "final":
        final(args.output, args.algorithm_sha256)
    else:
        analyze(args.output)


if __name__ == "__main__":
    main()
