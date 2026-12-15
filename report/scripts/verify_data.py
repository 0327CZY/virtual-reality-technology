"""Independently recompute the report's headline metrics from frozen raw runs.

The script deliberately does not trust the existing Markdown reports. It checks
raw JSON events/gains against metric records and writes one compact derived JSON
file used by plotting and manuscript verification.
"""
from __future__ import annotations

import argparse
import collections
import csv
import hashlib
import json
import math
from pathlib import Path

MAIN_METHODS = ["none", "s2c", "s2o", "arc", "p2r", "apf_s2t",
                "p2r_smooth", "p2r_risk_smooth", "p2r_continuous", "p2r_predictive"]
ONLINE_METHODS = ["adaptive_online", "apf_s2t", "old_threshold", "old_1nn",
                  "expanded_static", "p2r", "p2r_continuous", "p2r_predictive"]
FAMILIES = ["open", "narrow", "concave", "obstacle", "enclosed", "multi_user"]


def load_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def close(a, b, tol=1e-7):
    return a is not None and b is not None and math.isclose(a, b, rel_tol=tol, abs_tol=tol)


def curvature_tv(result):
    """Recompute continuous applied-walk curvature variation from raw gains."""
    total = 0.0
    for user in result.get("users", []):
        reset_frames = {event["frame"] for event in user.get("resets", [])}
        previous = None
        for gain in user.get("gains", []):
            if not gain.get("applied", True) or gain["frame"] in reset_frames:
                previous = None
                continue
            if (previous is not None and gain["frame"] == previous["frame"] + 1
                    and gain["mode"] == previous["mode"] == "walk"):
                total += abs(gain["curvature"] - previous["curvature"])
            previous = gain
    return total


def raw_facts(result):
    return {
        "status": result["status"],
        "resets": len(result.get("events", [])),
        "virtual_m": sum(u["progress"]["virtual_distance"] for u in result.get("users", [])),
        "curvature_tv": curvature_tv(result),
    }


def summarize_group(rows):
    distance = sum(r["virtual_distance"] for r in rows)
    resets = sum(r["reset_count"] for r in rows)
    tv = sum(r.get("curvature_total_variation") or 0.0 for r in rows)
    runtimes = [r["runtime_seconds"] for r in rows if r.get("runtime_seconds") is not None]
    return {
        "cases": len(rows),
        "completed": sum(bool(r["completed"]) for r in rows),
        "resets": resets,
        "virtual_m": distance,
        "resets_per_100m": 100.0 * resets / distance,
        "curvature_tv_per_virtual_m": tv / distance,
        "mean_runtime_s": sum(runtimes) / len(runtimes) if runtimes else None,
        "total_runtime_s": sum(runtimes) if runtimes else None,
    }


def verify_independent(root):
    folder = root / "independent-eval3-results"
    metrics = load_json(folder / "metrics.json")
    index = {(r["case_id"], r["method"]): r for r in metrics}
    raw_files = sorted((folder / "raw").glob("*.json"))
    checked = 0
    for path in raw_files:
        case_id, method = path.stem.split("__", 1)
        facts = raw_facts(load_json(path))
        row = index[(case_id, method)]
        assert row["status"] == facts["status"], path
        assert row["reset_count"] == facts["resets"], path
        assert close(row["virtual_distance"], facts["virtual_m"]), path
        if row.get("curvature_total_variation") is not None:
            assert close(row["curvature_total_variation"], facts["curvature_tv"], 1e-6), path
        checked += 1
    independent = [r for r in metrics if r.get("split") == "independent_holdout"]
    assert len({r["case_id"] for r in independent}) == 24
    summaries = {}
    for method in MAIN_METHODS:
        rows = [r for r in independent if r["method"] == method]
        assert len(rows) == 24 and all(r["completed"] for r in rows), method
        summaries[method] = summarize_group(rows)
    distances = {round(v["virtual_m"], 6) for v in summaries.values()}
    assert len(distances) == 1, distances
    per_case = {}
    for case_id in sorted({r["case_id"] for r in independent}):
        rows = [r for r in independent if r["case_id"] == case_id]
        per_case[case_id] = {
            "family": rows[0]["scene_family"],
            "virtual_m": rows[0]["virtual_distance"],
            "resets": {m: next(r["reset_count"] for r in rows if r["method"] == m)
                       for m in MAIN_METHODS},
        }
    deltas = [v["resets"]["p2r_predictive"] - v["resets"]["p2r"] for v in per_case.values()]
    paired = {
        "wins": sum(d < 0 for d in deltas),
        "ties": sum(d == 0 for d in deltas),
        "losses": sum(d > 0 for d in deltas),
        "per_case_delta": deltas,
    }
    assert (paired["wins"], paired["ties"], paired["losses"]) == (6, 10, 8)
    family = {}
    for name in FAMILIES:
        family[name] = {}
        for method in MAIN_METHODS[:6]:
            rows = [r for r in independent if r["method"] == method and r["scene_family"] == name]
            assert len(rows) == 4
            family[name][method] = sum(r["reset_count"] for r in rows)
    return {"raw_runs_checked": checked, "methods": summaries,
            "per_case": per_case, "predictive_vs_p2r": paired, "family_resets": family}


def verify_smoothing(root):
    folder = root / "rdw_results" / "smoothing_final_locked"
    protocol = load_json(folder / "protocol.json")
    fresh = [c for c in protocol["cases"] if c["split"] == "fresh_holdout"]
    assert len(fresh) == 6
    methods = ["p2r", "p2r_smooth", "p2r_risk_smooth", "p2r_continuous"]
    output = {}
    for method in methods:
        resets = tv = distance = 0.0
        for case in fresh:
            path = folder / "raw" / f"{case['id']}__{method}.json"
            result = load_json(path)
            assert result["status"] == "completed", path
            resets += len(result["events"])
            tv += curvature_tv(result)
            distance += sum(u["progress"]["virtual_distance"] for u in result["users"])
        output[method] = {"cases": 6, "resets": int(resets), "virtual_m": distance,
                          "curvature_tv_per_virtual_m": tv / distance}
    assert output["p2r"]["resets"] == 29
    assert output["p2r_continuous"]["resets"] == 29
    reduction = 1 - output["p2r_continuous"]["curvature_tv_per_virtual_m"] / output["p2r"]["curvature_tv_per_virtual_m"]
    assert close(reduction, 0.2337, 1e-3)
    output["continuous_reduction_fraction"] = reduction
    return output


def verify_online(root):
    folder = root / "online-independent-results"
    metrics = load_json(folder / "metrics.json")
    index = {(r["case_id"], r["method"]): r for r in metrics}
    raw_files = sorted((folder / "raw").glob("*.json"))
    assert len(raw_files) == 75
    for path in raw_files:
        case_id, method = path.stem.split("__", 1)
        facts = raw_facts(load_json(path))
        row = index[(case_id, method)]
        assert row["status"] == facts["status"]
        assert row["reset_count"] == facts["resets"]
        assert close(row["virtual_distance"], facts["virtual_m"])
    summaries = {}
    for method in ONLINE_METHODS:
        rows = [r for r in metrics if r["method"] == method]
        assert len(rows) == 15 and all(r["completed"] for r in rows), method
        summaries[method] = summarize_group(rows)
    per_family = {}
    for family in ["benign", "constrained", "clutter", "enclosed", "multi_user"]:
        per_family[family] = {}
        for method in ["adaptive_online", "apf_s2t", "p2r", "p2r_predictive"]:
            rows = [r for r in metrics if r["method"] == method and r["scene_family"] == family]
            assert len(rows) == 3
            per_family[family][method] = sum(r["reset_count"] for r in rows)
    deltas = []
    for case_id in sorted({r["case_id"] for r in metrics}):
        online = index[(case_id, "adaptive_online")]["reset_count"]
        apf = index[(case_id, "apf_s2t")]["reset_count"]
        deltas.append(online - apf)
    paired = {"wins": sum(d < 0 for d in deltas), "ties": sum(d == 0 for d in deltas),
              "losses": sum(d > 0 for d in deltas)}
    assert paired == {"wins": 2, "ties": 13, "losses": 0}
    return {"raw_runs_checked": len(raw_files), "methods": summaries,
            "family_resets": per_family, "online_vs_apf": paired}


def verify_cooperative(root):
    path = root / "docs" / "data" / "cooperative.csv"
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 48
    for row in rows:
        for key in ["users", "resets", "user_resets", "static_resets"]:
            row[key] = int(row[key])
        row["virtual_m"] = float(row["virtual_m"])
        assert row["status"] == "completed"
    methods = ["p2r", "independent", "cooperative"]
    summaries = {}
    for method in methods:
        group = [r for r in rows if r["method"] == method]
        assert len(group) == 16
        summaries[method] = {
            "cases": 16,
            "completed": 16,
            "resets": sum(r["resets"] for r in group),
            "user_resets": sum(r["user_resets"] for r in group),
            "static_resets": sum(r["static_resets"] for r in group),
            "virtual_m": sum(r["virtual_m"] for r in group),
        }
    assert [summaries[m]["resets"] for m in methods] == [29, 31, 19]
    by_case = collections.defaultdict(dict)
    for row in rows:
        by_case[row["case"]][row["method"]] = row
    pair_stats = {}
    for a, b in [("cooperative", "independent"), ("cooperative", "p2r")]:
        deltas = [v[a]["resets"] - v[b]["resets"] for v in by_case.values()]
        pair_stats[f"{a}_vs_{b}"] = {"wins": sum(d < 0 for d in deltas),
                                     "ties": sum(d == 0 for d in deltas),
                                     "losses": sum(d > 0 for d in deltas),
                                     "reduction_fraction": 1 - summaries[a]["resets"] / summaries[b]["resets"]}
    assert pair_stats["cooperative_vs_independent"]["wins"] == 5
    assert pair_stats["cooperative_vs_independent"]["ties"] == 11
    assert pair_stats["cooperative_vs_independent"]["losses"] == 0
    return {"methods": summaries, "paired": pair_stats, "rows": rows}


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    args = parser.parse_args()
    root = args.root.resolve()
    report = root / "report"
    summary = {
        "independent24": verify_independent(root),
        "smoothing_fresh6": verify_smoothing(root),
        "online15": verify_online(root),
        "cooperative16": verify_cooperative(root),
    }
    summary["provenance_sha256"] = {
        "independent_metrics": sha256(root / "independent-eval3-results" / "metrics.json"),
        "online_metrics": sha256(root / "online-independent-results" / "metrics.json"),
        "cooperative_csv": sha256(root / "docs" / "data" / "cooperative.csv"),
        "smoothing_comparisons": sha256(root / "rdw_results" / "smoothing_final_locked" / "comparisons.json"),
    }
    output = report / "data" / "verified_summary.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"Verified {summary['independent24']['raw_runs_checked']} independent raw runs, "
          f"{summary['online15']['raw_runs_checked']} online raw runs, 80 smoothing runs and 48 cooperative rows.")
    print("Independent resets:", {m: summary["independent24"]["methods"][m]["resets"] for m in MAIN_METHODS})
    print("Online resets:", {m: summary["online15"]["methods"][m]["resets"] for m in ONLINE_METHODS})
    print("Cooperative resets:", {m: v["resets"] for m, v in summary["cooperative16"]["methods"].items()})
    print("Wrote", output)


if __name__ == "__main__":
    main()
