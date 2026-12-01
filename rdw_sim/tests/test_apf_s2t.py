"""Equation, geometric reachability, and cache checks for Chen et al. (2024)."""
import math
import unittest

from rdw_sim.apf_s2t import ApfS2TController, ray_potential
from rdw_sim.controllers import negative_gradient
from rdw_sim.geometry import segment_collision


ROOM = ((0., 0.), (10., 0.), (10., 10.), (0., 10.))


def state(**changes):
    result = dict(physical_position=(5., 5.), physical_heading=0.,
                  physical_border=ROOM, physical_obstacles=(),
                  virtual_position=(5., 5.), virtual_heading=0.,
                  virtual_border=ROOM, virtual_obstacles=(),
                  virtual_turn=0., virtual_distance=.1, radius=.2,
                  others=(), dt=.1, user_id=0,
                  options={"apf_sample_spacing": .5, "apf_ray_count": 16})
    result.update(changes)
    return result


class FixedTarget(ApfS2TController):
    """Separate tests of published gain equations from target selection."""
    target = (8., 5.)

    def _target(self, *args, **kwargs):
        return self.target


class ApfS2TTests(unittest.TestCase):
    def test_equation_1_uses_first_ray_hit_not_all_wall_distances(self):
        # Four rays from square centre all first hit at 5m.
        self.assertAlmostEqual(ray_potential((5., 5.), ROOM, ray_count=4), .8)
        obstacle = ((6., 4.), (7., 4.), (7., 6.), (6., 6.))
        # East ray replaces 1/5 with 1/1; its far surface is not added.
        self.assertAlmostEqual(ray_potential((5., 5.), ROOM, (obstacle,), 4), 1.6)

    def test_symmetric_zero_gradient_still_selects_a_forward_target(self):
        self.assertEqual(negative_gradient((5., 5.), ROOM, ()), (0., 0.))
        controller = ApfS2TController()
        controller.gains(state())
        self.assertIsNotNone(controller.last_target)
        self.assertGreater(controller.last_target[0], 5.)
        # Eq.2's distance term avoids simply staying at the potential minimum.
        self.assertGreater(math.dist(controller.last_target, (5., 5.)), 1.)

    def test_virtual_obstacle_changes_target_and_blocks_occluded_samples(self):
        controller = ApfS2TController()
        s = state(physical_position=(2., 5.), virtual_position=(2., 5.))
        controller.gains(s)
        open_target = controller.last_target
        virtual_wall = ((4., 0.), (4.1, 0.), (4.1, 10.), (4., 10.))
        s["virtual_obstacles"] = (virtual_wall,)
        controller.gains(s)
        self.assertNotEqual(open_target, controller.last_target)
        self.assertLess(controller.last_target[0], 4. - s["radius"])
        self.assertIsNone(segment_collision(s["virtual_position"], controller.last_target,
                          s["radius"], ROOM, (virtual_wall,)))
        self.assertEqual(controller.cache_builds, 1)  # virtual changes need no physical APF rebuild

    def test_virtual_cell_embedding_uses_pose_rotation(self):
        # A narrow east-west VE corridor becomes north-south after embedding.
        virtual = ((0., 4.), (10., 4.), (10., 6.), (0., 6.))
        controller = ApfS2TController()
        s = state(physical_position=(5., 2.), physical_heading=math.pi / 2,
                  virtual_border=virtual, virtual_position=(2., 5.), virtual_heading=0.)
        controller.gains(s)
        x, y = controller.last_target
        mapped = (2. + y - 2., 5. - (x - 5.))
        self.assertIsNone(segment_collision((2., 5.), mapped, .2, virtual, ()))
        self.assertGreater(y, 2.)
        self.assertLess(abs(x - 5.), .8)

    def test_complete_swept_segment_rejects_thin_physical_wall(self):
        wall = ((4., 0.), (4.01, 0.), (4.01, 10.), (4., 10.))
        controller = ApfS2TController()
        s = state(physical_position=(2., 5.), physical_obstacles=(wall,))
        controller.gains(s)
        self.assertIsNotNone(controller.last_target)
        self.assertLess(controller.last_target[0], 3.8)
        self.assertIsNone(segment_collision((2., 5.), controller.last_target, .2, ROOM, (wall,)))

    def test_other_user_is_swept_disc_exclusion(self):
        controller = ApfS2TController()
        s = state(physical_position=(2., 5.), others=((4., 5., .9),))
        controller.gains(s)
        from rdw_sim.geometry import point_segment_distance
        self.assertGreater(point_segment_distance((4., 5.), (2., 5.), controller.last_target), 1.1)

    def test_equations_3_and_5_saturate_when_target_cannot_be_reached_in_frame(self):
        controller = FixedTarget()
        controller.target = (5., 8.)
        self.assertEqual(controller.gains(state()), (1.26, 1., 1 / 7.5))
        controller.target = (5., 2.)
        self.assertEqual(controller.gains(state()), (1.26, 1., -1 / 7.5))

    def test_equation_3_partial_gain_reaches_small_error_without_overshoot(self):
        controller = FixedTarget()
        controller.target = (8., 5. + 3. * math.tan(.001))
        translation, _, curvature = controller.gains(state())
        self.assertAlmostEqual(translation, 1.)
        self.assertAlmostEqual(curvature * (.1 / translation), .001)
        self.assertLess(curvature, 1 / 7.5)

    def test_equation_4_favors_turning_toward_target(self):
        controller = FixedTarget()
        controller.target = (5., 8.)
        self.assertEqual(controller.gains(state(virtual_turn=.1)), (1., .67, 0.))
        self.assertEqual(controller.gains(state(virtual_turn=-.1)), (1., 1.24, 0.))

    def test_equation_5_uses_virtual_physical_first_hit_ratio_when_aligned(self):
        controller = FixedTarget()
        enlarged = ((0., 0.), (20., 0.), (20., 20.), (0., 20.))
        self.assertEqual(controller.gains(state(virtual_border=enlarged)), (1.26, 1., 0.))
        near = ((0., 0.), (7., 0.), (7., 10.), (0., 10.))
        self.assertEqual(controller.gains(state(virtual_border=near)), (.86, 1., 0.))

    def test_reset_faces_free_side_of_nearest_surface(self):
        controller = ApfS2TController()
        s = state(physical_position=(9.6, 5.))
        heading = controller.reset(s, "boundary")
        self.assertIsNotNone(heading)
        self.assertLess(math.cos(heading), 0.)
        self.assertLess(controller.last_target[0], 9.6)

    def test_empty_candidate_set_is_explicitly_neutral(self):
        tiny = ((0., 0.), (.3, 0.), (.3, .3), (0., .3))
        controller = ApfS2TController()
        s = state(physical_border=tiny, physical_position=(.15, .15))
        self.assertEqual(controller.gains(s), (1., 1., 0.))
        self.assertIsNone(controller.reset(s, "boundary"))

    def test_static_cache_reused_and_invalidated_by_geometry_or_resolution(self):
        controller = ApfS2TController()
        s = state()
        controller.gains(s)
        samples = controller._samples
        s["physical_position"] = (4., 5.)
        controller.gains(s)
        self.assertIs(controller._samples, samples)
        s["options"] = {"apf_sample_spacing": 1., "apf_ray_count": 16}
        controller.gains(s)
        self.assertEqual(controller.cache_builds, 2)
        self.assertLess(controller.sample_count, len(samples))

    def test_resource_budget_fails_explicitly_without_coarsening_grid(self):
        with self.assertRaisesRegex(ValueError, "budget"):
            ApfS2TController().gains(state(options={"apf_max_samples": 10}))

    def test_invalid_sampling_options_are_rejected(self):
        for options in ({"apf_sample_spacing": 0}, {"apf_ray_count": 3},
                        {"apf_ray_count": 72.5}, {"curvature_radius": math.inf}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                ApfS2TController().gains(state(options=options))


if __name__ == "__main__":
    unittest.main()
