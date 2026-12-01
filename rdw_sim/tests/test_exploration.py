"""Independent behavior checks for context fitting and the gain-filter ablation."""
import copy
import json
import math
import unittest

from rdw_sim.adaptive import SelectionModel, context_features, fit_selector
from rdw_sim.controllers import calculate_gains
from rdw_sim.smoothing import SmoothedP2RController, risk_diagnostics


ROOM = ((-5., -5.), (5., -5.), (5., 5.), (-5., 5.))


def state(**changes):
    value = dict(physical_position=(4., 0.), physical_heading=math.pi / 2,
                 physical_border=ROOM, physical_obstacles=(), others=(),
                 virtual_turn=0., virtual_distance=.02, user_id=0, radius=.2,
                 dt=.02, options={})
    value.update(changes)
    return value


def scenario(width=10):
    return {"border_phys": [(0, 0), (width, 0), (width, 10), (0, 10)],
            "obstacles_phys": [], "users": [{
                "initial_user_phys": {"x": 2, "y": 2, "angle": 0},
                "initial_user_virt": {"x": 0, "y": 0, "angle": 0},
                "poi": [{"x": 10, "y": 0}, {"x": 10, "y": 5}]}]}


class SmoothingTests(unittest.TestCase):
    def test_ema_reduces_alternating_curvature_and_preserves_units(self):
        smoother = SmoothedP2RController()
        raw_values, smooth_values = [], []
        for index in range(20):
            heading = math.pi / 2 if index % 2 == 0 else -math.pi / 2
            sample = state(physical_heading=heading)
            raw_values.append(calculate_gains("p2r", (4, 0), heading, ROOM, (), 0)[2])
            output = smoother.gains(sample)
            smooth_values.append(output[2])
            self.assertEqual(output[:2], (1., 1.))
            self.assertLessEqual(abs(output[2]), 1 / 7.5)
        variation = lambda xs: sum(abs(b - a) for a, b in zip(xs, xs[1:]))
        self.assertLess(variation(smooth_values), variation(raw_values) / 2)

    def test_risk_gate_removes_lag_for_close_crossing_user(self):
        ordinary, risk = SmoothedP2RController(), SmoothedP2RController(True)
        for _ in range(30):
            ordinary.gains(state())
            risk.gains(state())
        close = state(physical_position=(0., 0.), physical_heading=0., others=((0., .65, .2),))
        raw = calculate_gains("p2r", (0, 0), 0, ROOM, (), 0, close["others"])
        self.assertGreater(ordinary.gains(close)[2], 0)  # stale previous sign
        self.assertEqual(risk.gains(close), raw)
        self.assertEqual(risk.last_diagnostics["alpha"], 1.)
        self.assertAlmostEqual(risk_diagnostics(state(physical_position=(4.6, 0.), physical_heading=0))["forward_clearance"], .2)
        self.assertAlmostEqual(risk_diagnostics(state(physical_position=(4.6, 0.), physical_heading=math.pi / 4))["forward_clearance"], .2 * math.sqrt(2))

    def test_user_reset_and_mode_changes_do_not_share_curvature(self):
        smoother = SmoothedP2RController()
        first = smoother.gains(state())
        for _ in range(5):
            smoother.gains(state())
        self.assertEqual(smoother.gains(state(user_id=1)), first)
        turn = smoother.gains(state(virtual_turn=.1))
        self.assertEqual((turn[0], turn[2]), (1., 0.))
        self.assertEqual(smoother.gains(state()), first)
        smoother.gains(state())
        smoother.on_reset(state())
        self.assertEqual(smoother.gains(state()), first)


class AdaptiveTests(unittest.TestCase):
    def fit(self):
        cases = {"small": scenario(10), "large": scenario(20)}
        rows = [{"case_id": cid, "split": "development", "method": method,
                 "completed": True, "reset_count": resets}
                for cid, values in (("small", (0, 4)), ("large", (3, 0)))
                for method, resets in zip(("s2c", "p2r"), values)]
        return cases, rows, fit_selector(cases, rows, ["s2c", "p2r"])

    def test_context_winners_stump_and_json_roundtrip(self):
        cases, _, model = self.fit()
        self.assertEqual(model.fixed_method, "s2c")
        for cid, expected in (("small", "s2c"), ("large", "p2r")):
            self.assertEqual(model.select(cases[cid]), expected)
            self.assertEqual(model.simple_select(cases[cid]), expected)
        loaded = SelectionModel.from_dict(json.loads(json.dumps(model.to_dict(), allow_nan=False)))
        self.assertEqual(loaded.explain(scenario(18)), model.explain(scenario(18)))
        self.assertEqual(model.to_dict()["fit_budget"]["paired_runs"], 4)

    def test_fit_rejects_holdout_and_incomplete_results(self):
        cases, rows, _ = self.fit()
        bad = copy.deepcopy(rows)
        bad[0]["split"] = "holdout"
        with self.assertRaises(ValueError):
            fit_selector(cases, bad, ["s2c", "p2r"])
        with self.assertRaises(ValueError):
            fit_selector(cases, rows[:-1], ["s2c", "p2r"])

    def test_error_rows_count_as_failure_without_inventing_resets(self):
        cases, rows, _ = self.fit()
        rows[0].update(completed=False, reset_count=None, status="error")
        model = fit_selector(cases, rows, ["s2c", "p2r"])
        self.assertEqual(model.fixed_method, "p2r")
        self.assertEqual(model.select(cases["small"]), "p2r")
        json.dumps(model.to_dict(), allow_nan=False)

    def test_context_matches_simulator_poi_inheritance(self):
        local = scenario()
        shared = copy.deepcopy(local)
        shared["poi"] = shared["users"][0].pop("poi")
        self.assertEqual(context_features(local), context_features(shared))

    def test_outcome_metadata_cannot_change_context_or_prediction(self):
        cases, _, model = self.fit()
        modified = copy.deepcopy(cases["small"])
        modified.update(reset_count=999, completed=False, seed=999, case_id="unseen")
        self.assertEqual(context_features(modified), context_features(cases["small"]))
        self.assertEqual(model.select(modified), model.select(cases["small"]))


if __name__ == "__main__":
    unittest.main()
