"""Independent development generator and resumable paired training CLI.

Generator and seed fixed before observing outcomes. No benchmark-case imports.
Run: python -m rdw_sim.contextual_training --output contextual-development
"""
from __future__ import annotations
import argparse
import hashlib
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
import math
from pathlib import Path
import random
import time


def development_cases():
    rng = random.Random(730221)
    cases = []
    for layout in range(18):
        width, height = rng.uniform(6, 13), rng.uniform(6, 15)
        border = [[0, 0], [width, 0], [width, height], [0, height]]
        obstacles = []
        if layout % 3 == 1:
            obstacles = [[[width*.43, height*.30], [width*.57, height*.30],
                          [width*.57, height*.70], [width*.43, height*.70]]]
        if layout % 3 == 2:
            border = [[0, 0], [width, 0], [width, height*.48],
                      [width*.56, height*.48], [width*.56, height], [0, height]]
        for route in range(2):
            start = [width*.22, height*.23]
            virtual = [5, 5]
            heading = rng.uniform(-math.pi, math.pi)
            points, previous = [], virtual
            # Unconstrained virtual space; varied segment lengths and turns.
            for segment in range(3 + route):
                angle = heading + segment * (math.pi/2 if route else math.pi*.61)
                length = rng.uniform(7, 14)
                previous = [previous[0]+length*math.cos(angle), previous[1]+length*math.sin(angle)]
                points.append(previous)
            # Translate all route points well inside a large virtual room.
            points = [[x+45, y+45] for x, y in points]
            users = [{"id": "a", "initial_user_phys": dict(x=start[0], y=start[1], angle=heading),
                      "initial_user_virt": dict(x=50, y=50, angle=heading), "poi": points}]
            if layout % 6 == 0:
                users.append({"id": "b", "initial_user_phys": dict(x=width*.75, y=height*.73, angle=heading+math.pi),
                              "initial_user_virt": dict(x=50, y=55, angle=heading+math.pi),
                              "poi": [[100-x, 110-y] for x,y in points]})
            config = dict(border_phys=border, border_virt=[[0,0],[100,0],[100,100],[0,100]],
                          obstacles_phys=obstacles, obstacles_virt=[], users=users,
                          dt=.1, max_steps=1800, blocked_steps=100, walk_speed=1.2,
                          turn_speed=math.pi/2, user_radius=.2, reset_probe_distance=.8)
            cases.append(dict(id=f"ctxdev_{layout:02d}_{route}", split="development",
                              layout_family=f"ctx_layout_{layout:02d}", config=config))
    return cases


def _run(task):
    from .simulation import run_scenario
    from .registry import make_controller
    from .benchmark import result_metrics
    case, method = task
    start = time.perf_counter()
    try:
        result = run_scenario(case["config"], make_controller(method, common_limits=True))
        row = result_metrics(result)
    except Exception as error:
        row = dict(completed=False, status="error", reset_count=None, error=repr(error), progress_fraction=0)
    row.update(case_id=case["id"], split="development", method=method,
               runtime_seconds=time.perf_counter()-start)
    return row


def main():
    parser = argparse.ArgumentParser(__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--collect-only", action="store_true")
    parser.add_argument("--model-output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cases = development_cases()
    write = lambda name, value: (args.output/name).write_text(json.dumps(value, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    source_root = Path(__file__).parent
    sources = {name:hashlib.sha256((source_root/name).read_bytes()).hexdigest()
               for name in ("contextual_training.py", "controllers.py", "apf_s2t.py", "geometry.py",
                            "simulation.py", "control_api.py", "registry.py")}
    manifest = dict(version=1, cases_sha256=hashlib.sha256(json.dumps(cases,sort_keys=True).encode()).hexdigest(),
                    source_sha256=sources, candidate_methods=["p2r","apf_s2t"], common_limits=True)
    cache = args.output/"paired_rows.jsonl"
    manifest_path = args.output/"cache_manifest.json"
    if cache.exists() and cache.stat().st_size:
        if not manifest_path.exists() or json.loads(manifest_path.read_text(encoding="utf-8")) != manifest:
            raise ValueError("refusing stale/unbound cache: use a fresh output directory")
    write("cache_manifest.json",manifest)
    write("cases.json", cases)
    rows = [json.loads(line) for line in cache.read_text(encoding="utf-8").splitlines()] if cache.exists() else []
    done = {(r["case_id"],r["method"]) for r in rows}
    tasks = [(c,m) for c in cases for m in ("apf_s2t", "p2r") if (c["id"],m) not in done]
    started = time.perf_counter()
    with ProcessPoolExecutor(max_workers=args.workers) as executor:
        futures = [executor.submit(_run, task) for task in tasks]
        for future in as_completed(futures):
            row = future.result()
            rows.append(row)
            with cache.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(row, allow_nan=False)+"\n")
            print(row["case_id"], row["method"], row["status"], row["reset_count"], flush=True)
    if any(hashlib.sha256((source_root/name).read_bytes()).hexdigest() != digest for name,digest in sources.items()):
        raise ValueError("controller source changed during collection; cache is not frozen")
    write("metrics.json", rows)
    write("collection.json",dict(wall_seconds=time.perf_counter()-started,run_count=len(rows),
                                 summed_candidate_seconds=sum(r["runtime_seconds"] for r in rows),manifest=manifest))
    if not args.collect_only:
        from .contextual_policy import fit_contextual_policy
        model = fit_contextual_policy(cases, rows)
        write("model.json", model.to_dict())
        write("validation.json", model.to_dict()["validation"])
        if args.model_output:
            args.model_output.parent.mkdir(parents=True,exist_ok=True)
            args.model_output.write_text(json.dumps(model.to_dict(),indent=2,allow_nan=False)+"\n",encoding="utf-8")


if __name__ == "__main__":
    main()
