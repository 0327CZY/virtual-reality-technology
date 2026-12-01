"""Behavioral checks for bounded continuous curvature, independent of holdout."""
import math
import unittest
from unittest.mock import patch

from rdw_sim.continuous_curvature import ContinuousCurvatureP2RController, curvature_target
from rdw_sim.controllers import calculate_gains, negative_gradient, p2r_gains_and_direction
from rdw_sim.registry import METHODS, make_controller


ROOM = ((-5., -5.), (5., -5.), (5., 5.), (-5., 5.))


def state(**changes):
    result = dict(physical_position=(4., 0.), physical_heading=math.pi / 2,
                  physical_border=ROOM, physical_obstacles=(), virtual_turn=0.,
                  virtual_distance=.12, others=(), user_id="a", radius=.2,
                  dt=.1, options={})
    result.update(changes)
    return result


class ContinuousCurvatureTests(unittest.TestCase):
    def test_target_is_bounded_periodic_and_reaches_full_lateral_authority(self):
        maximum = 1 / 7.5
        for index in range(-720, 721):
            heading = math.radians(index)
            target = curvature_target((1., 0.), heading)
            self.assertLessEqual(abs(target), maximum + 1e-15)
            self.assertAlmostEqual(target, curvature_target((1., 0.), heading + 2 * math.pi))
        self.assertGreater(curvature_target((0., 1.), 0.), .99 * maximum)
        self.assertLess(curvature_target((0., -1.), 0.), -.99 * maximum)
        self.assertEqual(curvature_target((0., 0.), 0.), 0.)

    def test_target_holds_side_across_front_and_back_and_releases_outside_band(self):
        for side in (-1., 1.):
            for center in (0., math.pi, -math.pi):
                low = curvature_target((1., 0.), center - 1e-7, preferred_side=side)
                high = curvature_target((1., 0.), center + 1e-7, preferred_side=side)
                self.assertAlmostEqual(low, high)
                self.assertGreater(low * side, .99 / 7.5)
        self.assertLess(curvature_target((1., 0.), math.pi / 2, preferred_side=1.), 0.)
        self.assertEqual(curvature_target((1., 0.), 0.), 0.)

    def test_slew_respects_time_and_actual_physical_distance(self):
        controller = ContinuousCurvatureP2RController()
        previous = controller.gains(state(physical_heading=math.pi))[2]
        for index in range(80):
            observation = state(physical_heading=math.pi / 2 if index < 40 else -math.pi / 2,
                                virtual_distance=.001 if index % 2 else .12,
                                dt=.002 if index % 3 else .1)
            gain = controller.gains(observation)
            ds = observation["virtual_distance"] / gain[0]
            self.assertLessEqual(abs(gain[2] - previous), .4 * observation["dt"] + 1e-15)
            self.assertLessEqual(abs(gain[2] - previous), .4 * ds + 1e-15)
            self.assertLessEqual(abs(gain[2]), 1 / 7.5)
            previous = gain[2]

    def test_p2r_translation_and_rotation_are_preserved(self):
        controller = ContinuousCurvatureP2RController()
        for observation in (state(), state(physical_heading=0.), state(virtual_turn=.1),
                            state(virtual_turn=-.1)):
            raw = calculate_gains("p2r", observation["physical_position"], observation["physical_heading"],
                                  ROOM, (), observation["virtual_turn"])
            result = controller.gains(observation)
            self.assertEqual(result[:2], raw[:2])
            if observation["virtual_turn"]:
                self.assertEqual(result[2], 0.)

    def test_sustained_signal_reaches_full_curvature_and_reverses(self):
        controller = ContinuousCurvatureP2RController()
        for _ in range(100):
            gain = controller.gains(state())
        self.assertGreater(gain[2], .99 / 7.5)
        for _ in range(100):
            gain = controller.gains(state(physical_heading=-math.pi / 2))
        self.assertLess(gain[2], -.99 / 7.5)

    def test_total_variation_rejects_small_alternating_alignment_errors(self):
        controller = ContinuousCurvatureP2RController()
        filtered, raw = [], []
        for index in range(100):
            observation = state(physical_heading=math.pi + (.01 if index % 2 else -.01))
            filtered.append(controller.gains(observation)[2])
            raw.append(calculate_gains("p2r", observation["physical_position"],
                                       observation["physical_heading"], ROOM, (), 0.)[2])
        variation = lambda values: sum(abs(a-b) for a, b in zip(values, values[1:]))
        self.assertLess(variation(filtered), .1 * variation(raw))

    def test_one_gradient_per_frame_and_original_p2r_commands(self):
        with patch("rdw_sim.controllers.negative_gradient", wraps=negative_gradient) as gradient:
            result = ContinuousCurvatureP2RController().gains(state())
            self.assertEqual(gradient.call_count, 1)
            self.assertEqual(result, (1., 1., 1 / 7.5))
        for turn, expected in ((0., (1.26, 1., 1 / 7.5)),
                               (.1, (1., .67, 0.)), (-.1, (1., .67, 0.))):
            gains, direction = p2r_gains_and_direction((4., 0.), 0., ROOM, (), turn)
            self.assertEqual(gains, expected)
            self.assertLess(direction[0], 0.)

    def test_zero_motion_does_not_advance_curvature(self):
        controller = ContinuousCurvatureP2RController()
        previous = controller.gains(state())[2]
        for _ in range(10):
            self.assertEqual(controller.gains(state(virtual_distance=0., physical_heading=-math.pi / 2))[2], previous)

    def test_reset_and_in_place_turn_clear_only_chosen_user(self):
        controller = ContinuousCurvatureP2RController()
        first = controller.gains(state())[2]
        for _ in range(10):
            controller.gains(state(user_id="b"))
        controller.on_reset(state())
        self.assertEqual(controller.gains(state())[2], first)
        self.assertGreater(controller.gains(state(user_id="b", physical_heading=-math.pi / 2))[2], 0.)
        controller.gains(state(virtual_turn=.1, virtual_distance=0.))
        self.assertAlmostEqual(controller.gains(state(physical_heading=-math.pi / 2))[2], -first)

    def test_exponential_uses_distance_and_time_without_frame_count_dependence(self):
        # High slew limits isolate the first-order part of the filter.
        options = {"continuous_time_rate": 10., "continuous_distance_rate": 10.}
        results = []
        for dt in (.1, .05):
            controller = ContinuousCurvatureP2RController()
            controller.gains(state(physical_heading=math.pi, options=options))
            for _ in range(round(1 / dt)):
                gain = controller.gains(state(dt=dt, virtual_distance=.6 * dt, options=options))
            results.append(gain[2])
        self.assertAlmostEqual(*results)

    def test_invalid_parameters_are_rejected(self):
        for changes in ({"dt": 0.}, {"dt": float("nan")}, {"virtual_distance": -1.},
                        {"virtual_distance": float("inf")},
                        {"options": {"continuous_time_constant": 0.}},
                        {"options": {"continuous_distance_rate": float("nan")}},
                        {"options": {"continuous_transition_angle": math.pi}}):
            with self.assertRaises(ValueError):
                ContinuousCurvatureP2RController().gains(state(**changes))

    def test_registered_controller_is_fresh_and_optional(self):
        self.assertIn("p2r_continuous", METHODS)
        one, two = make_controller("p2r_continuous"), make_controller("p2r_continuous")
        first = one.gains(state())
        one.gains(state())
        self.assertEqual(two.gains(state()), first)
        self.assertEqual(one.last_diagnostics["mode"], "walk")


if __name__ == "__main__":
    unittest.main()
