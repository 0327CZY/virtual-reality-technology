"""Regenerate the small set of trajectory traces used in report figures.

Only representative scenes are rerun. Every run is checked against its frozen
reset count and virtual distance before the derived trace is saved. Large raw
benchmark archives remain in their original locations and are never copied.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

METHODS = ["none", "s2c", "s2o", "p2r", "arc", "apf_s2t"]
COOP_METHODS = ["p2r", "independent", "cooperative"]


def compact_result(result):
    return {
        "status": result["status"],
        "dt": result["dt"],
        "steps": result["steps"],
        "events": result["events"],
        "users": [{
            "id": u["id"],
            "radius": u["radius"],
            "physical_trajectory": u["physical_trajectory"],
            "virtual_trajectory": u["virtual_trajectory"],
            "resets": u["resets"],
            "progress": u["progress"],
        } for u in result["users"]],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    args = parser.parse_args()
    root = args.root.resolve()
    sys.path.insert(0, str(root))
    from rdw_sim.benchmark import COMMON_LIMITS
    from rdw_sim.cooperative import CooperativeController
    from rdw_sim.registry import make_controller
    from rdw_sim.simulation import run_scenario

    report_data = root / "report" / "data"
    report_data.mkdir(parents=True, exist_ok=True)
    case_id = "ind3_obstacle_1"
    registration = json.loads((root / "independent-eval3-results" / "preregistration.json").read_text(encoding="utf-8"))
    case = next(c for c in registration["cases"] if c["id"] == case_id)
    output = {"case_id": case_id, "family": case["scene_family"], "config": case["config"], "methods": {}}
    for method in METHODS:
        result = run_scenario(case["config"], make_controller(method, common_limits=True),
                              options=COMMON_LIMITS, native_reset=False, record_trace=True)
        frozen = json.loads((root / "independent-eval3-results" / "raw" / f"{case_id}__{method}.json").read_text(encoding="utf-8"))
        assert result["status"] == frozen["status"] == "completed", method
        assert len(result["events"]) == len(frozen["events"]), (method, len(result["events"]), len(frozen["events"]))
        distance = sum(u["progress"]["virtual_distance"] for u in result["users"])
        frozen_distance = sum(u["progress"]["virtual_distance"] for u in frozen["users"])
        assert math.isclose(distance, frozen_distance, abs_tol=1e-7), method
        output["methods"][method] = compact_result(result)
        print(f"{case_id} {method}: {len(result['events'])} resets (matches frozen record)")
    (report_data / "baseline_trajectories.json").write_text(
        json.dumps(output, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")

    config = json.loads((root / "rdw_sim" / "examples" / "three_users.json").read_text(encoding="utf-8"))
    with (root / "docs" / "data" / "cooperative.csv").open(encoding="utf-8-sig", newline="") as stream:
        frozen_rows = {r["method"]: r for r in csv.DictReader(stream) if r["case"] == "radial_3_3.5"}
    coop_output = {"case_id": "radial_3_3.5", "config": config, "methods": {}}
    for method in COOP_METHODS:
        controller = (CooperativeController(joint=False) if method == "independent"
                      else make_controller(method, common_limits=True))
        result = run_scenario(config, controller, options=COMMON_LIMITS,
                              native_reset=False, record_trace=True)
        expected = int(frozen_rows[method]["resets"])
        assert result["status"] == "completed"
        assert len(result["events"]) == expected, (method, len(result["events"]), expected)
        distance = sum(u["progress"]["virtual_distance"] for u in result["users"])
        assert math.isclose(distance, float(frozen_rows[method]["virtual_m"]), abs_tol=1e-6)
        coop_output["methods"][method] = compact_result(result)
        print(f"radial_3_3.5 {method}: {len(result['events'])} resets (matches frozen record)")
    (report_data / "cooperative_trajectories.json").write_text(
        json.dumps(coop_output, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
