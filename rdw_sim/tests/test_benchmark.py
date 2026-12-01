"""Regression tests for experimental leakage, pairing and physical-unit metrics."""
import math
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from rdw_sim.benchmark import (gain_variation, paired_differences, regenerate_analysis, result_metrics,
                               run_benchmark, selector_evaluation, summarize)
from rdw_sim.benchmark_cases import benchmark_cases
from rdw_sim.simulation import run_scenario


def _gain(frame, value, mode="walk", applied=True):
    return dict(frame=frame, mode=mode, applied=applied, translation_gain=value,
                rotation_gain=value, curvature=value / 10, physical_distance=.2,
                physical_turn=.1)


def _result(gains=(), resets=(), distance=2, completed=True):
    return {"dt": .1, "status": "completed" if completed else "timeout", "steps": 10,
            "simulated_time": 1, "users": [{"gains": list(gains), "resets": list(resets),
                "progress": {"virtual_distance": distance, "physical_distance": distance,
                             "route_length": 2, "completed": completed}}]}


def _row(case_id, method, split="development", completed=True):
    return dict(case_id=case_id, method=method, split=split, completed=completed,
                status="completed" if completed else "timeout", reset_count=2,
                reset_reasons={"border": 2}, resets_per_100m=100,
                virtual_distance=2, route_length=2, runtime_seconds=.1)


class BenchmarkTests(unittest.TestCase):
    def test_manifest_disjoint_actual_layout_and_route_families(self):
        cases = benchmark_cases()
        development = [c for c in cases if c["split"] == "development"]
        holdout = [c for c in cases if c["split"] == "holdout"]
        self.assertGreaterEqual(len(development), 6)
        self.assertGreaterEqual(len(holdout), 8)
        for key in ("id", "seed", "layout_family", "path_family"):
            self.assertFalse({c[key] for c in development} & {c[key] for c in holdout})
        self.assertNotEqual({str(c["config"]["border_phys"]) for c in development},
                            {str(c["config"]["border_phys"]) for c in holdout})
        self.assertEqual(cases, benchmark_cases())
        cases[0]["config"]["dt"] = 4
        self.assertEqual(benchmark_cases()[0]["config"]["dt"], .1)

    def test_every_frozen_route_is_valid_before_simulating(self):
        # max_steps=0 validates polygons, user clearance and every virtual segment.
        for case in benchmark_cases():
            with self.subTest(case=case["id"]):
                result = run_scenario(case["config"], lambda *args: (1, 1, 0), options={"max_steps": 0})
                self.assertEqual(result["status"], "timeout")
                self.assertTrue(all(u["progress"]["route_length"] > 0 for u in result["users"]))

    def test_zero_distance_is_null_and_incomplete_resets_are_not_complete_path(self):
        metrics = result_metrics(_result(resets=[{"frame": 1, "reason": "border"}], distance=0, completed=False))
        self.assertIsNone(metrics["resets_per_100m"])
        self.assertIsNone(metrics["resets_per_complete_path"])
        self.assertEqual(metrics["reset_count"], 1)
        self.assertFalse(metrics["completed"])

    def test_gain_units_and_mode_specific_physical_denominators(self):
        gains = [_gain(1, 1), _gain(2, 1.2), _gain(3, .9, "turn"), _gain(4, 1.1, "turn")]
        metrics = gain_variation(_result(gains))
        self.assertAlmostEqual(metrics["translation_variation_per_second"], 2)
        self.assertAlmostEqual(metrics["translation_variation_per_physical_unit"], 1)
        self.assertAlmostEqual(metrics["rotation_variation_per_second"], 2)
        self.assertAlmostEqual(metrics["rotation_variation_per_physical_unit"], 2)
        self.assertAlmostEqual(metrics["curvature_variation_per_second"], .2)
        self.assertAlmostEqual(metrics["curvature_variation_per_physical_unit"], .1)
        self.assertEqual(metrics["translation_variation_pairs"], 1)
        self.assertEqual(metrics["rotation_variation_pairs"], 1)

    def test_resets_rejected_proposals_and_frame_gaps_break_gain_continuity(self):
        gains = [_gain(1, 1), _gain(2, 30, applied=False), _gain(3, 5),
                 _gain(4, 20), _gain(5, 6), _gain(7, 100), _gain(8, 100.1)]
        metrics = gain_variation(_result(gains, [{"frame": 4, "reason": "border"}]))
        self.assertEqual(metrics["translation_variation_pairs"], 1)
        self.assertAlmostEqual(metrics["translation_variation_per_second"], 1)
        self.assertIsNone(metrics["rotation_variation_per_second"])

    def test_pairing_retains_failure_and_avoids_raw_reset_win_for_incomplete(self):
        rows = [_row("a", "one"), _row("a", "two", completed=False)]
        rows[1]["reset_count"] = 0
        pair = paired_differences(rows)[0]
        self.assertFalse(pair["both_completed"])
        self.assertIsNone(pair["reset_b_minus_a"])
        self.assertEqual(pair["completion_b_minus_a"], -1)
        summary = summarize(rows)
        self.assertEqual(summary[1]["completion_rate"], 0)
        self.assertIsNone(summary[1]["resets_per_complete_path"]["mean"])
        self.assertIsNone(summary[0]["reset_count"]["stdev"])

    def test_selector_fitting_cannot_receive_holdout_rows_or_configs(self):
        cases = [{"id": "train", "split": "development", "config": {"label": "train"}},
                 {"id": "secret", "split": "holdout", "config": {"label": "secret"}}]
        rows = [_row(c["id"], method, c["split"]) for c in cases for method in ("one", "two")]
        def fit(configs, training, methods):
            self.assertEqual(set(configs), {"train"})
            self.assertEqual({r["case_id"] for r in training}, {"train"})
            self.assertTrue(all(r["split"] == "development" for r in training))
            return SimpleNamespace(fixed_method="one", select=lambda config: "two",
                                   simple_select=lambda config: "one", to_dict=lambda: {"trained": ["train"]})
        with patch("rdw_sim.adaptive.fit_selector", side_effect=fit):
            evaluated, metadata = selector_evaluation(cases, rows, ["one", "two"])
        self.assertEqual(len(evaluated), 6)
        self.assertEqual(metadata["training_case_ids"], ["train"])
        self.assertTrue(all(r["reused_fixed_run"] for r in evaluated))
        self.assertTrue(all(r["selected_method"] == "two" for r in evaluated if r["method"] == "adaptive_selector"))

    def test_runner_pairs_same_options_records_errors_and_saves_reviewable_outputs(self):
        seen = []
        def simulate(config, controller, **kwargs):
            seen.append((config, kwargs))
            if controller == "s2c":
                raise ValueError("known failure")
            return _result()
        cases = [{"id": "dev", "split": "development", "seed": 1,
                  "layout_family": "d", "path_family": "d", "config": {"dt": .1}},
                 {"id": "test", "split": "holdout", "seed": 2,
                  "layout_family": "h", "path_family": "h", "config": {"dt": .1}}]
        with tempfile.TemporaryDirectory() as output:
            with patch("rdw_sim.benchmark.benchmark_cases", return_value=cases), \
                 patch("rdw_sim.benchmark.run_scenario", side_effect=simulate), \
                 patch("rdw_sim.benchmark.selector_evaluation", side_effect=ValueError("model fitting failed")), \
                 patch("rdw_sim.registry.make_controller", side_effect=lambda name, **kwargs: name) as factory:
                data = run_benchmark(output, methods=["none", "s2c"])
            from pathlib import Path
            self.assertTrue((Path(output) / "REPORT.md").is_file())
            self.assertTrue((Path(output) / "manifest.json").is_file())
            self.assertTrue((Path(output) / "selector_error.json").is_file())
            self.assertTrue((Path(output) / "summary.json").is_file())
            self.assertEqual(len(data["rows"]), 4)
            errors = [r for r in data["rows"] if r["status"] == "error"]
            self.assertEqual(len(errors), 2)
            self.assertTrue(all(r["reset_count"] is None for r in errors))
            self.assertTrue(all(call.kwargs["common_limits"] for call in factory.call_args_list))
            self.assertEqual(seen[0], seen[1])
            self.assertFalse(seen[0][1]["native_reset"])
            with patch("rdw_sim.benchmark.run_scenario", side_effect=AssertionError("must not simulate")), \
                 patch("rdw_sim.benchmark.selector_evaluation", side_effect=AssertionError("must not fit")):
                regenerated = regenerate_analysis(output)
            self.assertEqual(regenerated["rows"], data["rows"])
            self.assertEqual(regenerated["summary"], data["summary"])
            self.assertTrue((Path(output) / "analysis_provenance.json").is_file())

    def test_existing_output_is_rejected_without_touching_user_files(self):
        from pathlib import Path
        with tempfile.TemporaryDirectory() as output:
            sentinel = Path(output) / "user_file.txt"
            sentinel.write_text("keep", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "must be empty"):
                run_benchmark(output, methods=["none"], selectors=False)
            self.assertEqual(sentinel.read_text(encoding="utf-8"), "keep")


if __name__ == "__main__":
    unittest.main()
