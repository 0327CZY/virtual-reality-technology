"""ARC paper behavior, gain direction and native reset selection checks."""

import math
from types import SimpleNamespace
import unittest

from rdw_sim.arc import ArcController, alignment, proximity, ray_distance


ROOM = ((-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0))
RECTANGLE = ((-5.0, -3.0), (5.0, -3.0), (5.0, 3.0), (-5.0, 3.0))


def state(**changes):
    values = dict(physical_position=(0.0, 0.0), physical_heading=0.0,
                  physical_border=ROOM, physical_obstacles=(),
                  virtual_position=(0.0, 0.0), virtual_heading=0.0,
                  virtual_border=ROOM, virtual_obstacles=(),
                  virtual_turn=0.0, virtual_distance=0.02, others=(),
                  user_id="walker", radius=0.2, dt=0.02, options={})
    values.update(changes)
    return SimpleNamespace(**values)


class ArcTests(unittest.TestCase):
    def test_identical_nonsymmetric_scene_and_pose_are_neutral(self):
        obstacle = ((1.0, 1.0), (2.0, 1.0), (2.0, 2.0), (1.0, 2.0))
        s = state(physical_position=(-1.0, -0.5), virtual_position=(-1.0, -0.5),
                  physical_heading=0.37, virtual_heading=0.37,
                  physical_obstacles=(obstacle,), virtual_obstacles=(obstacle,))
        controller = ArcController()
        self.assertEqual(alignment(s), 0.0)
        self.assertEqual(controller.gains(s), (1.0, 1.0, 0.0))
        s.virtual_turn = 0.1
        s.virtual_distance = 0.0
        self.assertEqual(controller.gains(s), (1.0, 1.0, 0.0))

    def test_three_rays_use_local_heading_and_nearest_geometry(self):
        obstacle = ((1.0, -0.5), (2.0, -0.5), (2.0, 0.5), (1.0, 0.5))
        s = state(physical_position=(0.0, -1.0), physical_heading=math.pi / 2,
                  physical_obstacles=(obstacle,))
        for actual, expected in zip(proximity(s), (6.0, 5.0, 5.0)):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(ray_distance((0, 0), 0, ROOM, (obstacle,)), 1.0)
        self.assertAlmostEqual(ray_distance((0, 0), 0, ROOM, (obstacle,), ((0.7, 0, 0.1),)), 0.6)
        self.assertAlmostEqual(ray_distance((0, 0), 0, ROOM, (), ((2, 1, 1),)), 2.0)
        self.assertEqual(ray_distance((0, 0), 0, ROOM, (), ((0, 0, 1),)), 0.0)

    def test_ray_endpoint_collinear_and_invalid_unbounded_scene(self):
        self.assertAlmostEqual(ray_distance((0, 0), math.pi / 4, ROOM), math.sqrt(50))
        self.assertEqual(ray_distance((0, -5), 0, ROOM), 0.0)
        with self.assertRaises(ValueError):
            ray_distance((0, 0), 0, ())

    def test_l1_error_does_not_cancel_opposite_side_mismatches(self):
        s = state(physical_position=(0, 0.75))
        self.assertAlmostEqual(alignment(s), 1.5)
        self.assertLess(ArcController().gains(s)[2], 0.0)

    def test_forward_gain_inverse_makes_physical_walking_faster_in_larger_space(self):
        large = tuple((x * 2, y * 2) for x, y in ROOM)
        faster = ArcController().gains(state(physical_border=large))[0]
        slower = ArcController().gains(state(virtual_border=large))[0]
        self.assertAlmostEqual(faster, 1 / 1.26)
        self.assertAlmostEqual(slower, 1 / 0.86)
        self.assertGreater(0.1 / faster, 0.1)
        self.assertLess(0.1 / slower, 0.1)
        mild = ArcController().gains(state(physical_position=(-0.5, 0)))[0]
        self.assertAlmostEqual(mild, 1 / 1.1)

    def test_side_difference_sets_ccw_sign_and_fractional_curvature(self):
        for y, expected in ((-1.0, 1 / 7.5), (1.0, -1 / 7.5), (-0.25, 0.25 / 7.5)):
            with self.subTest(y=y):
                gains = ArcController().gains(state(physical_position=(0, y)))
                self.assertAlmostEqual(gains[2], expected)
        # Author code uses abs(selected mismatch), even when both are negative.
        small = tuple((x * 0.8, y * 0.8) for x, y in ROOM)
        gains = ArcController().gains(state(physical_border=small, physical_position=(0, -0.5)))
        self.assertAlmostEqual(gains[2], 0.5 / 7.5)

    def test_rotation_trend_uses_real_ray_error_and_author_domain_smoothing(self):
        controller = ArcController()
        s = state(physical_border=RECTANGLE, virtual_border=RECTANGLE,
                  physical_heading=0.6, virtual_turn=0.1, virtual_distance=0.0)
        self.assertEqual(controller.gains(s), (1.0, 1.0, 0.0))
        old_error = alignment(s)
        s.physical_heading, s.virtual_heading = 0.7, 0.1
        self.assertGreater(alignment(s), old_error)
        worse = controller.gains(s)
        smoothed = 0.125 * 1.0 + 0.875 * 0.67
        self.assertEqual((worse[0], worse[2]), (1.0, 0.0))
        self.assertAlmostEqual(worse[1], 1 / smoothed)
        self.assertLess(0.1 / worse[1], 0.1)
        # Repeated worsening must remember the previously applied author gain.
        s.physical_heading, s.virtual_heading = 0.8, 0.2
        self.assertGreater(alignment(s), old_error)
        self.assertAlmostEqual(controller.gains(s)[1], 1 / (0.125 * smoothed + 0.875 * 0.67))

        improving = ArcController()
        s.physical_heading, s.virtual_heading = 0.6, 0.0
        improving.gains(s)
        old_error = alignment(s)
        s.physical_heading, s.virtual_heading, s.virtual_turn = 0.5, -0.1, -0.1
        self.assertLess(alignment(s), old_error)
        better = improving.gains(s)
        self.assertAlmostEqual(better[1], 1 / (0.125 + 0.875 * 1.24))
        self.assertGreater(abs(-0.1 / better[1]), 0.1)

    def test_equal_error_first_turn_and_separate_users_have_no_artificial_trend(self):
        controller = ArcController()
        s = state(physical_heading=0.4, virtual_turn=0.1, virtual_distance=0)
        self.assertEqual(controller.gains(s), (1, 1, 0))
        self.assertEqual(controller.gains(s), (1, 1, 0))
        s.user_id = "other"
        s.physical_heading = 0.8
        self.assertEqual(controller.gains(s), (1, 1, 0))

    def test_idle_is_neutral_and_turn_precedes_translation(self):
        controller = ArcController()
        s = state(physical_position=(0, -2), virtual_distance=0)
        self.assertEqual(controller.gains(s), (1, 1, 0))
        s.virtual_turn, s.virtual_distance = 0.1, 0.1
        gain = controller.gains(s)
        self.assertEqual((gain[0], gain[2]), (1, 0))

    def test_public_gain_bounds_and_curvature_radius_are_configurable(self):
        options = dict(translation_min=0.9, translation_max=1.1,
                       rotation_min=0.9, rotation_max=1.1, curvature_radius=10)
        large = tuple((x * 2, y * 2) for x, y in ROOM)
        self.assertAlmostEqual(ArcController().gains(state(physical_border=large, options=options))[0], 0.9)
        self.assertAlmostEqual(ArcController().gains(state(virtual_border=large, options=options))[0], 1.1)
        self.assertAlmostEqual(ArcController().gains(state(physical_position=(0, -2), options=options))[2], 0.1)
        for changes in ({"curvature_radius": 0}, {"rotation_min": 2}, {"translation_max": float("nan")}):
            with self.assertRaises(ValueError):
                ArcController().gains(state(options=changes))

    def test_native_reset_prefers_sufficient_forward_space_over_nearer_undershoot(self):
        # At east wall, 108 degrees gives 5.257 m (closest but insufficient).
        # Eq. (14) + sufficient-space preference instead select 126 degrees.
        large = tuple((x * 2, y * 2) for x, y in ROOM)
        s = state(physical_position=(4.6, 0), virtual_border=large,
                  virtual_position=(4.5, 0))
        controller = ArcController()
        heading = controller.reset(s, "boundary")
        self.assertAlmostEqual(heading, 7 * math.pi / 10)
        self.assertLess(math.cos(heading), 0.0)
        self.assertGreaterEqual(ray_distance(s.physical_position, heading, ROOM), 5.5)
        s.physical_border = tuple(reversed(ROOM))
        self.assertAlmostEqual(controller.reset(s, "boundary"), heading)

    def test_native_reset_relaxes_distance_constraint_when_unachievable(self):
        huge = tuple((x * 30, y * 30) for x, y in ROOM)
        s = state(physical_position=(4.6, 0), virtual_border=huge)
        heading = ArcController().reset(s, "boundary")
        self.assertAlmostEqual(heading, 9 * math.pi / 10)
        self.assertLess(math.cos(heading), 0)

    def test_obstacle_normal_and_safe_fallback_for_no_usable_heading(self):
        obstacle = ((1, -1), (2, -1), (2, 1), (1, 1))
        s = state(physical_position=(0.7, 0), physical_obstacles=(obstacle,))
        heading = ArcController().reset(s, "obstacle")
        self.assertIsNotNone(heading)
        self.assertLess(math.cos(heading), 0)
        # Touching already violates swept-disc clearance; no native direction
        # can certify this step, so shared fallback must decide what to do.
        s.physical_position = (0.8, 0)
        self.assertIsNone(ArcController().reset(s, "obstacle"))
        self.assertIsNone(ArcController().reset(s, "user"))

    def test_on_reset_clears_only_its_user_for_shared_and_native_policy(self):
        controller = ArcController()
        s = state(physical_border=RECTANGLE, virtual_border=RECTANGLE,
                  physical_heading=0.6, virtual_turn=0.1, virtual_distance=0)
        controller.gains(s)
        other = state(**{**vars(s), "user_id": "other"})
        controller.gains(other)
        s.physical_heading, s.virtual_heading = 0.7, 0.1
        self.assertNotEqual(controller.gains(s)[1], 1.0)
        # Native proposal is pure; notification happens after reset decisions.
        self.assertIsNone(controller.reset(s, "user"))
        self.assertNotEqual(controller.gains(s)[1], 1.0)
        controller.on_reset(s)
        self.assertEqual(controller.gains(s), (1, 1, 0))
        other.physical_heading, other.virtual_heading = 0.7, 0.1
        self.assertNotEqual(controller.gains(other)[1], 1.0)


if __name__ == "__main__":
    unittest.main()
