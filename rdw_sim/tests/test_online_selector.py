"""Synthetic online arbitration contract tests; no evaluation-case imports."""
import copy
import math
import unittest
from unittest.mock import patch

from rdw_sim.control_api import ControlState
from rdw_sim.online_selector import DEFAULT_SETTINGS, OnlineAdaptiveController, predict_safety
from rdw_sim.registry import METHODS, make_controller


def state(**changes):
    values = dict(physical_position=(0., 0.), physical_heading=0.,
                  physical_border=((-10., -1.), (10., -1.), (10., 10.), (-10., 10.)),
                  physical_obstacles=(), virtual_position=(0., 0.), virtual_heading=0.,
                  virtual_border=((-20., -20.), (20., -20.), (20., 20.), (-20., 20.)),
                  virtual_obstacles=(), virtual_turn=0., virtual_distance=.12,
                  others=(), user_id="a", radius=.2, dt=.1, options={})
    values.update(changes)
    return ControlState(**values)


class ScriptedController(OnlineAdaptiveController):
    def _gains(self, method, observation):
        self._stats["candidate_calls"][method] += 1
        return (1., 1., -1/7.5 if method == "apf_s2t" else 1/7.5)


class OnlineSelectorTests(unittest.TestCase):
    def test_registers_fresh_run_local_controller(self):
        self.assertIn("adaptive_online", METHODS)
        a, b = make_controller("adaptive_online"), make_controller("adaptive_online")
        self.assertIsNot(a, b)
        self.assertEqual(a.diagnostics()["decisions"], 0)

    def test_safe_p2r_rescue_and_real_candidate_call_budget(self):
        controller = ScriptedController()
        for _ in range(7):
            gains = controller.gains(state())
            self.assertGreater(gains[2], 0)
        diagnostic = controller.diagnostics()
        self.assertEqual(diagnostic["decisions"], 3)
        self.assertEqual(diagnostic["switches"], 1)
        self.assertEqual(diagnostic["candidate_calls"], {"apf_s2t": 3, "p2r": 7})
        self.assertEqual(diagnostic["selected_frames"]["p2r"], 7)
        self.assertGreater(diagnostic["advantage_sum"], 0)

    def test_ties_and_safe_states_prefer_apf_deterministically(self):
        controller = ScriptedController()
        safe = state(physical_border=((-20., -20.), (20., -20.), (20., 20.), (-20., 20.)))
        for _ in range(7):
            self.assertLess(controller.gains(safe)[2], 0)
        self.assertEqual(controller.diagnostics()["candidate_calls"], {"apf_s2t": 7, "p2r": 3})
        self.assertEqual(controller.diagnostics()["switches"], 0)

    def test_hysteresis_does_not_switch_for_small_predicted_improvement(self):
        controller = ScriptedController()
        predictions = [dict(utility=1., minimum_clearance_metres=.1, first_contact_fraction=1., evaluated_samples=12),
                       dict(utility=1.1, minimum_clearance_metres=.2, first_contact_fraction=1., evaluated_samples=12)]
        with patch("rdw_sim.online_selector.predict_safety", side_effect=predictions):
            self.assertLess(controller.gains(state())[2], 0)
        self.assertEqual(controller.diagnostics()["switches"], 0)

    def test_swept_prediction_detects_thin_wall_between_sample_endpoints(self):
        observation = state(physical_obstacles=(((.4, -.5), (.41, -.5), (.41, .5), (.4, .5)),))
        settings = dict(DEFAULT_SETTINGS, prediction_samples=2)
        result = predict_safety(observation, (1., 1., 0.), [], settings)
        self.assertEqual(result["first_contact_fraction"], 0)

    def test_peer_motion_and_disc_radius_are_in_prediction(self):
        observation = state(others=((1.8, 1., .2),))
        static = predict_safety(observation, (1., 1., 0.), [(0., 0.)], DEFAULT_SETTINGS)
        moving = predict_safety(observation, (1., 1., 0.), [(0., -2/3)], DEFAULT_SETTINGS)
        self.assertEqual(static["first_contact_fraction"], 1)
        self.assertLess(moving["first_contact_fraction"], 1)

    def test_turn_reset_and_user_isolation(self):
        controller = ScriptedController()
        controller.gains(state())
        controller.gains(state(user_id="b", virtual_turn=.1))
        self.assertEqual(controller._users["a"]["selected"], "p2r")
        self.assertEqual(controller._users["b"]["selected"], "apf_s2t")
        controller.on_reset(state())
        self.assertTrue(math.isinf(controller._users["a"]["elapsed"]))
        self.assertEqual(controller.diagnostics()["reset_notifications"], 1)
        self.assertIsNone(controller.reset(state(), "boundary"))

    def test_diagnostics_copy_and_settings_validation(self):
        controller = ScriptedController()
        diagnostic = controller.diagnostics()
        diagnostic["selected_frames"]["p2r"] = 900
        self.assertEqual(controller.diagnostics()["selected_frames"]["p2r"], 0)
        for key, value in (("horizon_seconds", 0), ("prediction_samples", 0),
                           ("prediction_samples", True), ("switch_tolerance", -1)):
            with self.assertRaises(ValueError):
                OnlineAdaptiveController(dict(DEFAULT_SETTINGS, **{key: value}))


if __name__ == "__main__":
    unittest.main()
