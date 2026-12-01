"""Independent evaluation checks: sealed fixtures, mode boundaries and anti-zero guards."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import unittest

from rdw_sim.benchmark import result_metrics
from rdw_sim.benchmark_cases import benchmark_cases
from rdw_sim.simulation import run_scenario
from rdw_sim.smoothing_benchmark import (compare, fresh_cases, frozen_protocol, read_protocol,
                                          steering_metrics, write_analysis)


def _result(gains):
    return {"dt": .1, "status": "completed", "steps": len(gains), "simulated_time": len(gains) * .1,
            "users": [{"gains": gains, "resets": [], "progress": {
                "virtual_distance": 2, "physical_distance": 2, "route_length": 2, "completed": True}}]}


def _gain(frame, curvature, mode="walk", applied=True):
    return dict(frame=frame, mode=mode, applied=applied, curvature=curvature,
                physical_distance=.1 if mode == "walk" else 0,
                physical_turn=.1, translation_gain=1, rotation_gain=1)


class SmoothingBenchmarkTests(unittest.TestCase):
    def test_protocol_and_new_geometry_are_frozen_and_disjoint(self):
        protocol = frozen_protocol()
        self.assertEqual(protocol["protocol_sha256"], "5186d2a09703e1e1c36784c6e907406b0db4ff8176b1854cdf6c9f5e246bd3d5")
        self.assertEqual(read_protocol(), protocol)
        fresh = fresh_cases()
        old = benchmark_cases()
        self.assertEqual(len(fresh), 6)
        for key in ("id", "seed", "layout_family", "path_family"):
            self.assertFalse({c[key] for c in fresh} & {c[key] for c in old})
        for case in fresh:
            result = run_scenario(case["config"], lambda *args: (1, 1, 0), options={"max_steps": 0})
            self.assertEqual(result["status"], "timeout")
        protocol["cases"][0]["config"]["dt"] = 99
        self.assertEqual(frozen_protocol()["cases"][0]["config"]["dt"], .1)

    def test_all_mode_tv_exposes_mode_boundaries_rejection_and_start_stop(self):
        result = _result([_gain(1, .1), _gain(2, .1), _gain(3, 0, "turn"),
                          _gain(4, .1), _gain(5, .1, applied=False), _gain(6, .1)])
        # Three .1 plateaus, each with both its zero-to-command and command-to-zero boundary.
        metrics = steering_metrics(result)
        self.assertAlmostEqual(metrics["all_mode_command_curvature_total_variation"], .6)
        self.assertAlmostEqual(metrics["all_mode_command_curvature_variation_per_virtual_m"], .3)
        self.assertAlmostEqual(result_metrics(result)["curvature_total_variation"], 0)
        self.assertAlmostEqual(metrics["steering_integral_rad"], .04)

    def test_zero_curvature_cannot_pass_strict_even_with_perfect_tv_and_resets(self):
        rows = []
        for method, values in (("p2r", [.1, -.1, .1]), ("zero", [0, 0, 0])):
            result = _result([_gain(i + 1, value) for i, value in enumerate(values)])
            rows.append({"case_id": "case", "scene_family": "rectangle", "method": method,
                         **result_metrics(result), **steering_metrics(result)})
        comparison = compare(rows)[0]
        self.assertTrue(comparison["original_target_pass"])
        self.assertFalse(comparison["strict_target_pass"])
        self.assertEqual(comparison["steering_integral_retention"], 0)
        self.assertEqual(comparison["nonzero_walk_fraction_retention"], 0)
        failed = deepcopy(rows)
        failed[1].update(status="blocked", completed=False, reset_count=0)
        comparison = compare(failed)[0]
        self.assertFalse(comparison["original_target_pass"])
        self.assertIsNone(comparison["reset_delta"])

    def test_pooled_tv_is_ratio_of_totals_not_mean_of_case_ratios(self):
        from rdw_sim.smoothing_benchmark import pooled
        template = {"status": "completed", "completed": True, "reset_count": 0,
                    "walk_frames": 1, "nonzero_walk_frames": 1, "steering_integral_rad": .1,
                    "zero_steering": False, "all_mode_command_curvature_total_variation": 1,
                    "curvature_variation_pairs": 1}
        rows = [{**template, "virtual_distance": 1, "curvature_total_variation": 1},
                {**template, "virtual_distance": 9, "curvature_total_variation": 1}]
        self.assertAlmostEqual(pooled(rows)["curvature_variation_per_virtual_m"], .2)

    def test_errors_are_retained_as_failed_comparisons_without_null_division(self):
        result = _result([_gain(1, .1), _gain(2, -.1)])
        baseline = {"case_id": "case", "scene_family": "rectangle", "method": "p2r",
                    **result_metrics(result), **steering_metrics(result)}
        error = {"case_id": "case", "scene_family": "rectangle", "method": "broken",
                 "status": "error", "completed": False, "reset_count": None, "virtual_distance": None}
        comparison = compare([baseline, error])[0]
        self.assertIsNone(comparison["curvature_reduction"])
        self.assertIsNone(comparison["all_mode_command_curvature_reduction"])
        self.assertFalse(comparison["original_target_pass"])
        self.assertFalse(comparison["strict_target_pass"])
        self.assertEqual(comparison["candidate_pooled"]["errors"], 1)

    def test_absence_of_continuous_pairs_is_missing_data_not_zero_variation(self):
        baseline_result = _result([_gain(1, .1), _gain(2, -.1)])
        no_pairs_result = _result([_gain(1, .1), _gain(2, 0, "turn"), _gain(3, -.1)])
        rows = [{"case_id": "case", "scene_family": "rectangle", "method": method,
                 **result_metrics(result), **steering_metrics(result)}
                for method, result in (("p2r", baseline_result), ("no_pairs", no_pairs_result))]
        comparison = compare(rows)[0]
        self.assertIsNone(comparison["curvature_reduction"])
        self.assertFalse(comparison["original_target_pass"])
        self.assertFalse(comparison["strict_target_pass"])
        self.assertEqual(comparison["candidate_pooled"]["curvature_comparable_cases"], 0)
        self.assertEqual(comparison["candidate_pooled"]["curvature_comparable_pairs"], 0)
        self.assertEqual(comparison["candidate_pooled"]["curvature_missing_cases"], ["case"])
        # A complete second case cannot hide one missing case in a pooled result.
        rows += [{**row, "case_id": "second"} for row in (rows[0], {**rows[0], "method": "no_pairs"})]
        comparison = compare(rows)[0]
        self.assertFalse(comparison["candidate_pooled"]["primary_metric_complete"])
        self.assertIsNone(comparison["candidate_pooled"]["curvature_variation_per_virtual_m"])
        self.assertFalse(comparison["original_target_pass"])

    def test_declared_thresholds_are_used_by_analysis(self):
        rows = []
        for method, values in (("p2r", [.1, -.1, .1]), ("half", [.05, -.05, .05])):
            result = _result([_gain(i + 1, value) for i, value in enumerate(values)])
            rows.append({"case_id": "case", "scene_family": "rectangle", "method": method,
                         **result_metrics(result), **steering_metrics(result)})
        protocol = frozen_protocol()
        self.assertTrue(compare(rows, protocol=protocol)[0]["strict_target_pass"])
        protocol["strict_targets"]["curvature_reduction_ge"] = .75
        self.assertFalse(compare(rows, protocol=protocol)[0]["strict_target_pass"])

    def test_interrupted_or_partial_run_cannot_pass_protocol_population(self):
        protocol = frozen_protocol()
        case_id = next(c["id"] for c in protocol["cases"] if c["split"] == "development")
        rows = []
        for method, values in (("p2r", [.1, -.1, .1]), ("half", [.05, -.05, .05])):
            result = _result([_gain(i + 1, value) for i, value in enumerate(values)])
            rows.append({"case_id": case_id, "scene_family": "rectangle", "method": method,
                         "split": "development", **result_metrics(result), **steering_metrics(result)})
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            (output / "run_manifest.json").write_text(json.dumps({
                "group": "all", "methods": ["p2r", "half", "never_started"]}), encoding="utf-8")
            data = write_analysis(output, protocol, rows)
            self.assertEqual(len(data["comparisons"]), 8)
            self.assertTrue(all(not c["original_target_pass"] and not c["strict_target_pass"]
                                and not c["coverage_complete"] for c in data["comparisons"]))
            dev = next(c for c in data["comparisons"] if c["group"] == "development" and c["method"] == "half")
            self.assertEqual(dev["expected_cases"], 6)
            self.assertEqual(len(dev["missing_candidate_case_ids"]), 5)
            absent = next(c for c in data["comparisons"] if c["group"] == "fresh_holdout" and c["method"] == "never_started")
            self.assertEqual(len(absent["missing_candidate_case_ids"]), 6)
        # Duplicating one of the six expected cases must also fail coverage.
        full_rows = [{**row, "case_id": case["id"], "scene_family": case["scene_family"]}
                     for case in protocol["cases"] if case["split"] == "development" for row in rows]
        self.assertTrue(compare(full_rows, group="development")[0]["strict_target_pass"])
        self.assertFalse(compare(full_rows + [full_rows[1]], group="development")[0]["strict_target_pass"])


if __name__ == "__main__":
    unittest.main()
