"""Independent protocol integrity, geometry, denominators and timing accounting."""
from collections import Counter
from copy import deepcopy
import unittest

from rdw_sim.benchmark_cases import benchmark_cases
from rdw_sim.independent_cases import independent_cases, validate_cases
from rdw_sim.independent_evaluation import (canonical_hash, dose_metrics, evaluate_policy,
                                         outcome, paired_comparison, selector_diagnostics)
from rdw_sim.simulation import run_scenario


class IndependentEvaluationTests(unittest.TestCase):
    def test_new_geometry_routes_and_layout_disjointness(self):
        cases = independent_cases()
        self.assertEqual(Counter(c["scene_family"] for c in cases),
                         dict(open=4, narrow=4, concave=4, obstacle=4, enclosed=4, multi_user=4))
        self.assertTrue(validate_cases(cases))
        old = benchmark_cases()
        for key in ("id", "seed", "layout_family", "path_family"):
            self.assertEqual(len({c[key] for c in cases}), 24)
            self.assertFalse({c[key] for c in cases} & {c[key] for c in old})
        for family in {c["scene_family"] for c in cases}:
            layouts = [canonical_hash({k: c["config"][k] for k in ("border_phys", "obstacles_phys")})
                       for c in cases if c["scene_family"] == family]
            self.assertEqual(len(set(layouts)), 4)
        original_hash = canonical_hash(cases)
        cases[0]["config"]["dt"] = 10
        self.assertEqual(canonical_hash(independent_cases()), original_hash)

    def test_simulator_accepts_every_case_before_any_controller_measurement(self):
        for case in independent_cases():
            with self.subTest(case=case["id"]):
                result = run_scenario(case["config"], lambda *args: (1, 1, 0), options={"max_steps": 0})
                self.assertEqual(result["status"], "timeout")
                self.assertTrue(all(u["progress"]["route_length"] > 0 for u in result["users"]))

    def test_error_never_has_zero_cost_and_failure_beats_resets(self):
        self.assertGreater(outcome(dict(completed=False, reset_count=None)), outcome(dict(completed=True, reset_count=1000)))
        self.assertGreater(outcome(dict(completed=False, reset_count=None)), outcome(dict(completed=False, reset_count=5)))

    def test_cache_deploy_includes_actual_inference_and_failure_retains_denominator(self):
        cases = independent_cases()[:2]
        cache = {(c["id"], "p2r"): dict(case_id=c["id"], split=c["split"], scene_family=c["scene_family"],
                     completed=True, status="completed", reset_count=2, users=1, runtime_seconds=3) for c in cases}
        calls = []
        def select(cfg):
            calls.append(cfg)
            if len(calls) == 2:
                raise ValueError("intentional test error")
            return {"method": "p2r", "bounded_prefix_seconds": .1}
        rows, choices = evaluate_policy(cases, cache, "new", select)
        self.assertEqual(len(rows), 2)
        self.assertEqual(len(choices), 2)
        self.assertGreaterEqual(rows[0]["runtime_seconds"], 3)
        self.assertEqual(rows[0]["runtime_seconds"], 3 + rows[0]["selection_seconds"])
        self.assertFalse(rows[1]["completed"])
        self.assertIsNone(rows[1]["reset_count"])

    def test_regret_denominator_and_per_user_timing(self):
        base = dict(case_id="a", split="independent_holdout", scene_family="multi_user", completed=True,
                    status="completed", reset_count=5, users=2, runtime_seconds=4)
        chosen = dict(base, method="new", selected_method="p2r", selection_seconds=.5)
        oracle = dict(base, method="matched_oracle", selected_method="apf_s2t", reset_count=2)
        diag = selector_diagnostics([chosen, oracle], [dict(selector="new")])[0]
        self.assertEqual(diag["total_reset_regret"], 3)
        self.assertEqual(diag["oracle_complete_pairs"], 1)
        self.assertEqual(diag["selection_seconds_per_user"], .25)
        failure = dict(chosen, completed=False, reset_count=None)
        diag = selector_diagnostics([failure, oracle], [dict(selector="new")])[0]
        self.assertEqual(diag["oracle_complete_pairs"], 0)
        self.assertEqual(diag["total_failure_gap"], 1)
        pairs = paired_comparison([failure, oracle], "new", "matched_oracle")
        self.assertIsNone(pairs[0]["reset_delta_method_minus_reference"])

    def test_motion_dose_excludes_rejects_and_respects_mode(self):
        walk = dict(mode="walk", applied=True, translation_gain=1.2, rotation_gain=3,
                    curvature=.1, physical_distance=2, physical_turn=.2)
        turn = dict(mode="turn", applied=True, translation_gain=4, rotation_gain=.8,
                    curvature=.8, physical_distance=0, physical_turn=.5)
        rejected = dict(walk, applied=False, physical_distance=100)
        metrics = dose_metrics({"users": [{"gains": [walk, turn, rejected]}]})
        self.assertAlmostEqual(metrics["translation_distortion_dose_m"], .4)
        self.assertAlmostEqual(metrics["rotation_distortion_dose_rad"], .1)
        self.assertAlmostEqual(metrics["curvature_distortion_dose_rad"], .2)


if __name__ == "__main__":
    unittest.main()
