"""Behavioral tests for paper-derived, deterministic RDW controllers."""
import math
import unittest

from rdw_sim.controllers import calculate_gains, negative_gradient, potential


ROOM = ((-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0))


class ControllerTests(unittest.TestCase):
    def gains(self, method, position=(0.0, 0.0), heading=0.0,
              virtual_turn=0.0, obstacles=(), others=(), options=None):
        return calculate_gains(method, position, heading, ROOM, obstacles,
                               virtual_turn, others, options or {})

    def test_none_is_neutral_even_at_obstacle(self):
        self.assertEqual(self.gains("none", position=(5.0, 5.0)), (1.0, 1.0, 0.0))

    def test_potential_counts_each_wall_and_nearest_point_per_obstacle(self):
        obstacle = ((1.0, -1.0), (2.0, -1.0), (2.0, 1.0), (1.0, 1.0))
        self.assertAlmostEqual(potential((0.0, 0.0), ROOM, (obstacle,)), 1.8)

    def test_single_near_wall_repels_inward(self):
        gx, gy = negative_gradient((4.5, 0.0), ROOM, ())
        self.assertLess(gx, 0.0)
        self.assertAlmostEqual(gy, 0.0)

    def test_corner_repels_diagonally(self):
        gx, gy = negative_gradient((4.5, 4.5), ROOM, ())
        self.assertLess(gx, 0.0)
        self.assertAlmostEqual(gx, gy, places=6)

    def test_interior_obstacle_repels_away(self):
        obstacle = ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0))
        gx, gy = negative_gradient((1.5, 0.0), ROOM, (obstacle,))
        self.assertGreater(gx, 0.0)
        self.assertAlmostEqual(gy, 0.0)

    def test_symmetric_zero_field_is_neutral(self):
        self.assertEqual(negative_gradient((0.0, 0.0), ROOM, ()), (0.0, 0.0))
        self.assertEqual(self.gains("p2r"), (1.0, 1.0, 0.0))

    def test_touching_boundary_and_obstacle_stays_finite(self):
        for position in ((5.0, 0.0), (5.0, 5.0)):
            self.assertTrue(math.isfinite(potential(position, ROOM, ())))
            self.assertTrue(all(math.isfinite(v) for v in self.gains("p2r", position)))

    def test_p2r_physical_curvature_turns_toward_force(self):
        self.assertGreater(self.gains("p2r", (4.0, 0.0), math.pi / 2)[2], 0.0)
        self.assertLess(self.gains("p2r", (4.0, 0.0), -math.pi / 2)[2], 0.0)
        self.assertAlmostEqual(abs(self.gains("p2r", (4.0, 0.0), math.pi / 2)[2]), 1 / 7.5)

    def test_p2r_rotation_rules_and_no_walking_gains_during_turn(self):
        toward = self.gains("p2r", (4.0, 0.0), math.pi / 2, 0.1)
        away = self.gains("p2r", (4.0, 0.0), math.pi / 2, -0.1)
        self.assertEqual(toward, (1.0, 0.67, 0.0))
        self.assertEqual(away, (1.0, 1.24, 0.0))
        self.assertGreater(0.1 / toward[1], 0.1)
        self.assertLess(abs(-0.1 / away[1]), 0.1)

    def test_p2r_translation_reduces_physical_distance_when_facing_against_field(self):
        away_gain = self.gains("p2r", (4.0, 0.0), 0.0)[0]
        self.assertEqual(away_gain, 1.26)
        self.assertLess(0.1 / away_gain, 0.1)
        self.assertEqual(self.gains("p2r", (4.0, 0.0), math.pi)[0], 1.0)

    def test_p2r_other_user_is_explicit_disk_obstacle_extension(self):
        gx, gy = negative_gradient((0.0, 0.0), ROOM, (), ((1.0, 0.0, 0.2),))
        self.assertLess(gx, 0.0)
        self.assertAlmostEqual(gy, 0.0)

    def test_options_change_bounds_and_reject_invalid_parameters(self):
        self.assertAlmostEqual(self.gains("p2r", (4.0, 0.0), math.pi / 2,
                                         options={"curvature_radius": 10.0})[2], 0.1)
        for options in ({"curvature_radius": 0}, {"gradient_step": 0},
                        {"translation_min": 0}, {"rotation_max": float("nan")},
                        {"translation_min": 2, "translation_max": 1}):
            with self.assertRaises(ValueError):
                self.gains("p2r", options=options)

    def test_s2c_steers_to_center_with_alignment_and_distance_damping(self):
        full = self.gains("s2c", (4.0, 0.0), math.pi / 2)
        self.assertAlmostEqual(full[2], 1 / 7.5)
        small_error = self.gains("s2c", (4.0, 0.0), math.pi - math.pi / 8)
        self.assertAlmostEqual(small_error[2], math.sin(math.pi / 4) / 7.5)
        near = self.gains("s2c", (0.625, 0.0), math.pi / 2)
        self.assertAlmostEqual(near[2], 0.5 / 7.5)
        self.assertEqual(self.gains("s2c"), (1.0, 1.0, 0.0))

    def test_s2c_rotation_band_and_optional_center_translation(self):
        self.assertEqual(self.gains("s2c", (4.0, 0.0), math.pi / 2, 0.1)[1], 0.85)
        self.assertEqual(self.gains("s2c", (4.0, 0.0), math.pi / 2, -0.1)[1], 1.3)
        self.assertEqual(self.gains("s2c", (4.0, 0.0), 0.0)[0], 1.0)
        self.assertEqual(self.gains("s2c", (4.0, 0.0), 0.0,
                                    options={"center_translation": True})[0], 1.26)

    def test_s2c_directly_behind_target_has_deterministic_left_turn(self):
        self.assertGreater(self.gains("s2c", (4.0, 0.0), 0.0)[2], 0.0)

    def test_s2o_outside_uses_nearer_tangent_target(self):
        self.assertGreater(self.gains("s2o", (4.0, 0.0), math.pi / 2,
                                      options={"orbit_radius": 2.0})[2], 0.0)
        self.assertLess(self.gains("s2o", (4.0, 0.0), -math.pi / 2,
                                   options={"orbit_radius": 2.0})[2], 0.0)

    def test_s2o_inside_uses_sixty_degree_candidates(self):
        # Radius 2, position (1,0): targets (1,+/-sqrt(3)); north is exact alignment.
        self.assertAlmostEqual(self.gains("s2o", (1.0, 0.0), math.pi / 2,
                                          options={"orbit_radius": 2.0})[2], 0.0)

    def test_s2o_center_and_exact_orbit_are_finite_and_aligned(self):
        self.assertEqual(self.gains("s2o"), (1.0, 1.0, 0.0))
        self.assertAlmostEqual(self.gains("s2o", (2.0, 0.0), math.pi / 2,
                                          options={"orbit_radius": 2.0})[2], 0.0)
        with self.assertRaises(ValueError):
            self.gains("s2o", options={"orbit_radius": 0.0})


if __name__ == "__main__":
    unittest.main()
