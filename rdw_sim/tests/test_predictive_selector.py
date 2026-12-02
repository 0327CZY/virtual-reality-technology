"""Budget and protocol tests: these synthetic cases do not tune the selector."""
import copy
import math
import unittest
from unittest.mock import patch

from rdw_sim.predictive_selector import (COMMON_OPTIONS, DEFAULT_SETTINGS,
                                         PredictiveSelector, _RadiusCachedAPF, prefix_scenario)
from rdw_sim.registry import make_controller
from rdw_sim.simulation import run_scenario


def scenario():
    return {
        "border_phys": [[0, 0], [12, 0], [12, 12], [0, 12]],
        "border_virt": [[0, 0], [40, 0], [40, 40], [0, 40]],
        "initial_user_phys": {"x": 5, "y": 5, "angle": 0},
        "initial_user_virt": {"x": 5, "y": 5, "angle": 0},
        "poi": [[15, 5], [15, 15]], "dt": .1, "max_steps": 500,
        "controller_options": {"apf_sample_spacing": .5, "apf_ray_count": 12},
    }


class PredictiveSelectorTests(unittest.TestCase):
    def test_prefix_is_strict_even_for_short_routes(self):
        for length in (.01, .2, 2, 20, 1000):
            config = scenario()
            config["poi"] = [[5 + length, 5]]
            probe, budgets = prefix_scenario(config, DEFAULT_SETTINGS)
            budget = budgets[0]["probe_metres"]
            self.assertLess(budget, length)
            self.assertLessEqual(budget, 12)
            self.assertAlmostEqual(probe["poi"][-1][0] - 5, budget)
            self.assertEqual(probe["max_steps"], 160)

    def test_truncation_keeps_turns_and_does_not_mutate(self):
        config = scenario()
        config["poi"] = [[6, 5], [6, 15]]
        before = copy.deepcopy(config)
        probe, budgets = prefix_scenario(config, DEFAULT_SETTINGS)
        self.assertEqual(config, before)
        self.assertEqual(probe["poi"][0], [6, 5])
        self.assertAlmostEqual(probe["poi"][1][1], 7.3)
        self.assertAlmostEqual(budgets[0]["probe_metres"], 3.3)

    def test_each_user_receives_own_budget_and_radius(self):
        config = scenario()
        config["users"] = [
            {"id": "slow", "initial_user_phys": {"x": 5, "y": 5},
             "initial_user_virt": {"x": 5, "y": 5}, "poi": [[7, 5]],
             "user_radius": .35, "walk_speed": .5},
            {"id": "fast", "initial_user_phys": {"x": 5, "y": 10},
             "initial_user_virt": {"x": 5, "y": 10}, "poi": [[25, 10]],
             "user_radius": .1, "walk_speed": 2.0},
        ]
        probe, budgets = prefix_scenario(config, DEFAULT_SETTINGS)
        self.assertAlmostEqual(budgets[0]["probe_metres"], .6)
        self.assertAlmostEqual(budgets[1]["probe_metres"], 6)
        self.assertEqual([u["user_radius"] for u in probe["users"]], [.35, .1])
        result = PredictiveSelector().explain(config)
        for metrics in result["candidate_scores"].values():
            self.assertAlmostEqual(metrics["virtual_distance_metres"], 6.6)
            self.assertEqual(metrics["reset_count"], 0)
            self.assertLessEqual(metrics["steps"], 160)

    def test_zero_route_and_exact_ties_use_fallback(self):
        config = scenario()
        config["poi"] = []
        result = PredictiveSelector().explain(config)
        self.assertEqual(result["method"], "p2r")
        self.assertEqual(result["total_probe_steps"], 0)
        self.assertEqual(result["total_probe_controller_calls"], 0)

    def test_per_radius_apf_cache_preserves_exact_gains_and_resets(self):
        config = scenario()
        config["users"] = [
            {"id": "a", "initial_user_phys": {"x": 5, "y": 4},
             "initial_user_virt": {"x": 5, "y": 4}, "poi": [[15, 4]], "user_radius": .15},
            {"id": "b", "initial_user_phys": {"x": 5, "y": 8},
             "initial_user_virt": {"x": 5, "y": 8}, "poi": [[15, 8]], "user_radius": .3},
        ]
        config["max_steps"] = 5
        direct = run_scenario(config, make_controller("apf_s2t", common_limits=True),
                              options=COMMON_OPTIONS, native_reset=True)
        cached_controller = _RadiusCachedAPF()
        cached = run_scenario(config, cached_controller, options=COMMON_OPTIONS, native_reset=True)
        self.assertEqual(direct, cached)
        self.assertEqual(len(cached_controller.controllers), 2)

    def test_candidates_are_fresh_and_use_common_options(self):
        config = scenario()
        before = copy.deepcopy(config)
        calls = []

        def record(config, controller, **kwargs):
            calls.append((config, controller, kwargs))
            return run_scenario(config, controller, **kwargs)

        with patch("rdw_sim.predictive_selector.run_scenario", side_effect=record):
            result = PredictiveSelector().explain(config, native_reset=True)
        self.assertEqual(config, before)
        self.assertEqual(len(calls), 2)
        self.assertIsNot(calls[0][1], calls[1][1])
        for probe, _, options in calls:
            self.assertLess(len(probe["poi"]), len(config["poi"]))
            self.assertEqual(options["options"], COMMON_OPTIONS)
            self.assertTrue(options["native_reset"])
        self.assertEqual(result["requested_reset_policy"], "native")

    def test_timeout_is_bounded_not_a_failed_full_run(self):
        config = scenario()
        config["walk_speed"] = 0
        settings = copy.deepcopy(DEFAULT_SETTINGS)
        settings["max_probe_steps"] = 3
        result = PredictiveSelector(settings).explain(config)
        self.assertEqual(result["total_probe_steps"], 6)
        self.assertEqual(result["total_probe_controller_calls"], 6)
        for metrics in result["candidate_scores"].values():
            self.assertFalse(metrics["blocked"])
            self.assertEqual(metrics["progress_fraction"], 0)
        self.assertFalse(result["uses_full_candidate_outcomes"])

    def test_reset_events_and_clearance_include_other_discs(self):
        config = scenario()
        config.pop("controller_options")
        config["border_phys"] = [[0, 0], [12, 0], [12, 12], [0, 12]]
        config["users"] = [
            {"id": "a", "initial_user_phys": {"x": 3, "y": 6, "angle": 0},
             "initial_user_virt": {"x": 3, "y": 6, "angle": 0}, "poi": [[18, 6]]},
            {"id": "b", "initial_user_phys": {"x": 9, "y": 6, "angle": math.pi},
             "initial_user_virt": {"x": 18, "y": 10, "angle": math.pi}, "poi": [[3, 10]]},
        ]
        result = PredictiveSelector().explain(config)
        self.assertEqual(result["method"], "p2r")
        self.assertEqual(result["candidate_scores"]["p2r"]["reset_count"], 0)
        self.assertEqual(result["candidate_scores"]["apf_s2t"]["reset_count"], 2)
        self.assertLess(result["candidate_scores"]["p2r"]["minimum_clearance_metres"], .75)

    def test_settings_roundtrip_and_invalid_budgets(self):
        selector = PredictiveSelector()
        settings = selector.to_dict()
        settings["max_prefix_metres"] = 1
        self.assertEqual(selector.settings["max_prefix_metres"], 12)
        self.assertEqual(PredictiveSelector.from_dict(selector.to_dict()).to_dict(), DEFAULT_SETTINGS)
        for key, value in (("max_route_fraction", 1), ("max_route_fraction", 0),
                           ("max_probe_steps", True), ("max_prefix_metres", math.inf),
                           ("safety_margin_metres", 0)):
            settings = copy.deepcopy(DEFAULT_SETTINGS)
            settings[key] = value
            with self.assertRaises(ValueError):
                PredictiveSelector(settings)


if __name__ == "__main__":
    unittest.main()
