"""Contract, geometry and history tests, independent of evaluation scenarios."""
import math
import unittest

from rdw_sim.controllers import calculate_gains
from rdw_sim.continuous_curvature import ContinuousCurvatureP2RController
from rdw_sim.predictive_curvature import (PredictiveCurvatureController,
                                         DEFAULT_PREDICTIVE_OPTIONS, _config,
                                         slew_curvature)
from rdw_sim.registry import METHODS, make_controller


ROOM = ((-10., -10.), (10., -10.), (10., 10.), (-10., 10.))
REMOTE_OBSTACLE = (((8., 8.), (9., 8.), (9., 9.), (8., 9.)),)


def observation(**changes):
    result = dict(physical_position=(0., 0.), physical_heading=0.,
                  physical_border=ROOM, physical_obstacles=(), virtual_turn=0.,
                  virtual_distance=.12, others=(), user_id="a", radius=.2,
                  dt=.1, options={})
    result.update(changes)
    return result


class PredictiveCurvatureTests(unittest.TestCase):
    def test_registry_makes_fresh_controllers(self):
        self.assertIn("p2r_predictive", METHODS)
        one, two = make_controller("p2r_predictive"), make_controller("p2r_predictive")
        self.assertIsNot(one, two)
        self.assertEqual(one.gains(observation()), two.gains(observation()))

    def test_slew_uses_time_and_actual_physical_distance_and_zero_distance(self):
        controller = PredictiveCurvatureController()
        previous = controller.gains(observation())[2]
        for i in range(50):
            state = observation(physical_obstacles=REMOTE_OBSTACLE,
                                physical_position=(8., 0.), physical_heading=(1 if i % 2 else -1),
                                dt=.002 if i % 3 else .1,
                                virtual_distance=.001 if i % 2 else .12)
            gains = controller.gains(state)
            ds = state["virtual_distance"] / gains[0]
            self.assertLessEqual(abs(gains[2] - previous), .4 * state["dt"] + 1e-14)
            self.assertLessEqual(abs(gains[2] - previous), .4 * ds + 1e-14)
            self.assertLessEqual(abs(gains[2]), 1 / 7.5)
            previous = gains[2]
        self.assertEqual(controller.gains(observation(physical_obstacles=REMOTE_OBSTACLE, virtual_distance=0.))[2], previous)

    def test_empty_room_fallback_is_exact_continuous_controller(self):
        predictive, continuous = PredictiveCurvatureController(), ContinuousCurvatureP2RController()
        for i in range(50):
            state = observation(physical_position=(8., 0.), physical_heading=(1 if i % 2 else -1))
            self.assertEqual(predictive.gains(state), continuous.gains(state))
            self.assertFalse(predictive.last_diagnostics["predictive_active"])
        predictive.on_reset(observation())
        continuous.on_reset(observation())
        self.assertEqual(predictive.gains(observation()), continuous.gains(observation()))

    def test_peer_appearance_and_disappearance_preserve_slew(self):
        controller = PredictiveCurvatureController()
        previous = controller.gains(observation())[2]
        for i in range(30):
            state = observation(others=((0., 5., .2),) if i % 2 else ())
            gains = controller.gains(state)
            self.assertLessEqual(abs(gains[2] - previous), .4 * state["dt"] + 1e-14)
            previous = gains[2]

    def test_translation_and_rotation_are_original_p2r(self):
        controller = PredictiveCurvatureController()
        for turn in (0., .1, -.1):
            state = observation(physical_position=(8., 0.), virtual_turn=turn)
            gains = controller.gains(state)
            expected = calculate_gains("p2r", state["physical_position"], 0., ROOM, (), turn)
            self.assertEqual(gains[:2], expected[:2])
            if turn:
                self.assertEqual(gains[2], 0.)

    def test_swept_prediction_detects_thin_obstacle_between_samples(self):
        # Coarse endpoints x=0.6,1.2 straddle a 1cm-thick obstacle.
        state = observation(physical_obstacles=(((.9, -.3), (.91, -.3), (.91, .3), (.9, .3)),))
        config = _config({})
        score, contact, gap = PredictiveCurvatureController._score(state, 0., 0., 1.2, [], config, 1 / 7.5)
        self.assertLess(contact, 1.)
        self.assertGreater(score, 10.)
        free_score, free_contact, _ = PredictiveCurvatureController._score(observation(), 0., 0., 1.2, [], config, 1 / 7.5)
        self.assertEqual(free_contact, 6.)
        self.assertLess(free_score, score)

    def test_relative_sweep_detects_peer_crossing_between_samples(self):
        # Peer crosses the walking centre line within the first coarse interval.
        state = observation()
        config = _config({})
        _, contact, _ = PredictiveCurvatureController._score(state, 0., 0., 1.2,
                              [(.3, -1., .2, 0., 4.)], config, 1 / 7.5)
        self.assertLessEqual(contact, .3)

    def test_wall_prediction_prefers_curving_into_room(self):
        state = observation(physical_position=(0., -9.), physical_heading=0.)
        controller = PredictiveCurvatureController()
        controller.gains(state)
        self.assertGreater(controller.last_diagnostics["target_curvature"], 0.)

    def test_peer_estimates_use_only_previous_observation_and_are_per_user(self):
        controller = PredictiveCurvatureController()
        config = _config({})
        first = controller._peers("a", ((1., 0., .2),), .1, config)
        self.assertEqual(first[0][3:], (0., 0.))
        second = controller._peers("a", ((1.1, 0., .2),), .1, config)
        self.assertAlmostEqual(second[0][3], 1.)
        self.assertEqual(controller._peers("b", ((1.2, 0., .2),), .1, config)[0][3:], (0., 0.))
        # An implausible jump resets the estimate rather than inventing speed.
        self.assertEqual(controller._peers("a", ((9., 0., .2),), .1, config)[0][3:], (0., 0.))

    def test_stationary_peer_ablation_is_single_option_and_keeps_collision_cost(self):
        state = observation()
        moving = [(.6, 1., .2, 0., -1.)]
        full = _config({})
        ablated = _config({"predictive_peer_prediction_time": 0.})
        self.assertEqual([k for k in full if full[k] != ablated[k]], ["predictive_peer_prediction_time"])
        _, full_contact, _ = PredictiveCurvatureController._score(state, 0., 0., 1.2, moving, full, 1 / 7.5)
        _, ablated_contact, _ = PredictiveCurvatureController._score(state, 0., 0., 1.2, moving, ablated, 1 / 7.5)
        self.assertLess(full_contact, ablated_contact)
        _, static_contact, _ = PredictiveCurvatureController._score(state, 0., 0., 1.2,
                                    [(.6, 0., .2, 0., 0.)], ablated, 1 / 7.5)
        self.assertLess(static_contact, ablated_contact)

    def test_replanning_interval_and_reset_lifecycle(self):
        controller = PredictiveCurvatureController()
        active = lambda **kw: observation(physical_obstacles=REMOTE_OBSTACLE, **kw)
        controller.gains(active())
        self.assertTrue(controller.last_diagnostics["replanned"])
        controller.gains(active())
        self.assertFalse(controller.last_diagnostics["replanned"])
        controller.gains(active(user_id="b"))
        controller.on_reset(active())
        self.assertIn("b", controller._history)
        self.assertNotIn("a", controller._history)
        controller.gains(active())
        self.assertTrue(controller.last_diagnostics["segment_start"])
        controller.gains(active(virtual_turn=.1, virtual_distance=0.))
        self.assertNotIn("a", controller._history)

    def test_future_virtual_route_cannot_affect_action(self):
        # These fields are not read by the predictive controller.
        state_a = observation(physical_obstacles=REMOTE_OBSTACLE, virtual_position=(0., 0.), virtual_heading=0., poi=((100., 0.),))
        state_b = observation(physical_obstacles=REMOTE_OBSTACLE, virtual_position=(100., 100.), virtual_heading=2., poi=((0., 100.),))
        self.assertEqual(PredictiveCurvatureController().gains(state_a),
                         PredictiveCurvatureController().gains(state_b))

    def test_invalid_options_and_observations_fail(self):
        invalid = ({"dt": 0.}, {"virtual_distance": -1.}, {"dt": math.nan},
                   {"options": {"predictive_steps": 2.5}},
                   {"options": {"predictive_horizon": math.inf}},
                   {"options": {"predictive_distance_rate": 0.}},
                   {"options": {"predictive_switch_weight": -1.}})
        for changes in invalid:
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                PredictiveCurvatureController().gains(observation(**changes))


if __name__ == "__main__":
    unittest.main()
