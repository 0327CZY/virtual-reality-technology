"""Small declared development-only budget for the online safety arbiter.

Three global horizon choices (2, 3, 4 seconds), original six development cases
plus 36 independently generated contextual development cases. No held-out case
imports. The choice uses completion count then pooled Reset count, then runtime.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import hashlib
import json
from pathlib import Path
import time

from .benchmark import COMMON_LIMITS, result_metrics
from .benchmark_cases import benchmark_cases
from .contextual_training import development_cases
from .online_selector import DEFAULT_SETTINGS, OnlineAdaptiveController
from .simulation import run_scenario


def _run(task):
    case, horizon = task
    if isinstance(horizon, str):
        from .registry import make_controller
        settings = None
        controller = make_controller(horizon, common_limits=True)
        method = horizon
    else:
        settings = dict(DEFAULT_SETTINGS, horizon_seconds=horizon)
        controller = OnlineAdaptiveController(settings)
        method = f"online_h{horizon:g}"
    start = time.perf_counter()
    result = run_scenario(case["config"], controller, options=COMMON_LIMITS, record_trace=False)
    return dict(case_id=case["id"], split="development", method=method,
                settings=settings, runtime_seconds=time.perf_counter()-start,
                diagnostics=controller.diagnostics() if hasattr(controller, "diagnostics") else None,
                **result_metrics(result))


def dependency_hashes():
    names = ("online_selector.py", "controllers.py", "apf_s2t.py", "geometry.py", "simulation.py",
             "control_api.py", "registry.py", "contextual_training.py", "benchmark_cases.py", "benchmark.py")
    return {name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest() for name in names}


def main():
    parser = argparse.ArgumentParser(__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--original-only", action="store_true")
    parser.add_argument("--confirm-winner", action="store_true", help="paired current APF/P2R and selected default; no further search")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cases = [c for c in benchmark_cases() if c["split"] == "development"]
    if not args.original_only:
        cases += development_cases()
    source = Path(__file__).with_name("online_selector.py").read_bytes()
    horizons = (DEFAULT_SETTINGS["horizon_seconds"], "apf_s2t", "p2r") if args.confirm_winner else (2.,3.,4.)
    labels = [h if isinstance(h, str) else f"online_h{h:g}" for h in horizons]
    started_hashes = dependency_hashes()
    manifest = dict(cases=cases, horizons_seconds=list(horizons), settings=DEFAULT_SETTINGS,
                    source_sha256=hashlib.sha256(source).hexdigest(),
                    dependency_sha256=started_hashes,
                    policy="development only; three global settings; no evaluation-scene access")
    manifest_path = args.output/"manifest.json"
    if manifest_path.exists() and json.loads(manifest_path.read_text()) != manifest:
        raise ValueError("source/settings changed: use a fresh experiment directory")
    manifest_path.write_text(json.dumps(manifest, indent=2)+"\n")
    path = args.output/"rows.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
    done = {(r["case_id"], r["method"]) for r in rows}
    tasks = [(c,h) for c in cases for h, label in zip(horizons, labels) if (c["id"], label) not in done]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futures = [pool.submit(_run, task) for task in tasks]
        for f in as_completed(futures):
            row = f.result()
            rows.append(row)
            with path.open("a") as stream:
                stream.write(json.dumps(row)+"\n")
            print(row["case_id"], row["method"], row["status"], row["reset_count"],
                  round(row["runtime_seconds"],3), "switches", row["diagnostics"]["switches"] if row["diagnostics"] else None, flush=True)
    ended_hashes = dependency_hashes()
    (args.output/"end_dependency_hashes.json").write_text(json.dumps(ended_hashes, indent=2)+"\n")
    if ended_hashes != started_hashes:
        raise ValueError("dependencies changed during development run; do not use these outcomes")
    summary = []
    for label in labels:
        group = [r for r in rows if r["method"] == label]
        summary.append(dict(method=label, cases=len(group), failed=sum(not r["completed"] for r in group),
                            resets=sum(r["reset_count"] for r in group),
                            original_resets=sum(r["reset_count"] for r in group if r["case_id"].startswith("dev_")),
                            generated_resets=sum(r["reset_count"] for r in group if r["case_id"].startswith("ctxdev_")),
                            runtime_seconds=sum(r["runtime_seconds"] for r in group),
                            switches=sum(r["diagnostics"]["switches"] for r in group if r["diagnostics"])))
    (args.output/"summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
