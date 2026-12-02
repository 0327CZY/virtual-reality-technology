"""Reproduce frozen development metrics with explicit common controller limits."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
from pathlib import Path
import time


def _verify(task):
    from .benchmark import COMMON_LIMITS, result_metrics
    from .registry import make_controller
    from .simulation import run_scenario
    case, method, old = task
    current = result_metrics(run_scenario(case["config"],make_controller(method,common_limits=True),
                                          options=dict(COMMON_LIMITS)))
    differences = {k:dict(original=old.get(k),explicit=current[k]) for k in current if current[k] != old.get(k)}
    return dict(case_id=case["id"],method=method,equal=not differences,differences=differences)


def main():
    parser = argparse.ArgumentParser(__doc__)
    parser.add_argument("--training",type=Path,default=Path(__file__).with_name("models")/"contextual_development_v1.json")
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--workers",type=int,default=2)
    args = parser.parse_args()
    data = json.loads(args.training.read_text(encoding="utf-8"))
    indexed = {(r["case_id"],r["method"]):r for r in data["metrics"]}
    tasks = [(case,method,indexed[case["id"],method]) for case in data["cases"] for method in ("p2r","apf_s2t")]
    started = time.perf_counter()
    with ProcessPoolExecutor(max_workers=args.workers) as executor:
        rows = list(executor.map(_verify,tasks))
    result = dict(training_sha256=hashlib.sha256(args.training.read_bytes()).hexdigest(),
                  original_manifest=data["cache_manifest"], compared_runs=len(rows),
                  all_deterministic_metrics_equal=all(r["equal"] for r in rows),
                  wall_seconds=time.perf_counter()-started,rows=rows,
                  explanation="Only default rotation_min differs (.67 vs .85). Both candidates use it only at returned turn gain, clamped to .85 by their common-limits wrapper; target/reset calculations do not use it.")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print(json.dumps({k:v for k,v in result.items() if k not in ("rows","original_manifest")}))
    return 0 if result["all_deterministic_metrics_equal"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
