import math
import unittest

from rdw_sim.geometry import point_segment_distance
from rdw_sim.simulation import _reset_heading, run_scenario


def identity(*args):
    return 1.0, 1.0, 0.0


def square(size):
    return [{"x": -size, "y": -size}, {"x": size, "y": -size},
            {"x": size, "y": size}, {"x": -size, "y": size}]


def scenario():
    return {"border_phys": square(2), "border_virt": square(20),
            "initial_user_phys": {"x": 0, "y": 0, "angle": 0},
            "initial_user_virt": {"x": 0, "y": 0, "angle": 0},
            "poi": [{"x": 6, "y": 0}], "walk_speed": 1,
            "turn_speed": math.pi, "dt": .1, "max_steps": 500}


class SimulationTests(unittest.TestCase):
    def test_wall_reset_preserves_virtual_path_and_finishes(self):
        result = run_scenario(scenario(), identity)
        self.assertEqual(result["status"], "completed")
        user = result["users"][0]
        self.assertGreater(len(user["resets"]), 0)
        self.assertTrue(all(abs(p["x"]) <= 1.800001 and abs(p["y"]) <= 1.800001
                            for p in user["physical_trajectory"]))
        self.assertAlmostEqual(user["virtual_trajectory"][-1]["x"], 6)
        self.assertAlmostEqual(user["progress"]["virtual_distance"], 6)

    def test_high_speed_cannot_tunnel_through_obstacle(self):
        config = scenario()
        config.update(walk_speed=20, dt=.5, poi=[{"x": 10, "y": 0}], max_steps=50, blocked_steps=8)
        config["obstacles_phys"] = [
            [{"x": .7, "y": -1}, {"x": .8, "y": -1},
             {"x": .8, "y": 1}, {"x": .7, "y": 1}]]
        result = run_scenario(config, identity)
        self.assertTrue(any(e["reason"] == "obstacle" for e in result["events"]))
        self.assertEqual(result["users"][0]["progress"]["virtual_distance"], 0)
        self.assertEqual(result["status"], "blocked")

    def test_synchronous_crossing_never_swaps_through_other_user(self):
        config = scenario()
        config["border_phys"] = square(4)
        config["users"] = [
            {"id": "a", "initial_user_phys": {"x": -1, "y": 0, "angle": 0},
             "initial_user_virt": {"x": -1, "y": 0, "angle": 0}, "poi": [{"x": 2, "y": 0}]},
            {"id": "b", "initial_user_phys": {"x": 1, "y": 0, "angle": math.pi},
             "initial_user_virt": {"x": 1, "y": 0, "angle": math.pi}, "poi": [{"x": -2, "y": 0}]}]
        config.update(walk_speed=4, dt=.5, max_steps=100)
        result = run_scenario(config, identity)
        self.assertEqual(result["status"], "completed")
        self.assertTrue(any(e["reason"] == "user" for e in result["events"]))
        a, b = result["users"]
        for pa, pb in zip(a["physical_trajectory"], b["physical_trajectory"]):
            self.assertGreaterEqual(math.hypot(pa["x"] - pb["x"], pa["y"] - pb["y"]), .4 - 1e-8)

    def test_turn_gain_and_translation_gain_conventions(self):
        config = scenario()
        config.update(border_phys=square(20), poi=[{"x": 0, "y": 1}], dt=.1)
        result = run_scenario(config, lambda *args: (2, 2, 0))
        user = result["users"][0]
        self.assertEqual(result["status"], "completed")
        self.assertAlmostEqual(user["physical_trajectory"][-1]["angle"], math.pi / 4)
        self.assertAlmostEqual(user["progress"]["physical_distance"], .5)

    def test_duplicates_stationary_timeout_and_invalid_virtual_route(self):
        config = scenario()
        config["poi"] = [{"x": 0, "y": 0}, {"x": 0, "y": 0}]
        self.assertEqual(run_scenario(config, identity)["status"], "completed")
        config["poi"] = [{"x": 1, "y": 0}]
        config.update(walk_speed=0, max_steps=3)
        result = run_scenario(config, identity)
        self.assertEqual(result["status"], "timeout")
        self.assertEqual(result["steps"], 3)
        config["obstacles_virt"] = [
            [{"x": .4, "y": -.1}, {"x": .6, "y": -.1},
             {"x": .6, "y": .1}, {"x": .4, "y": .1}]]
        with self.assertRaisesRegex(ValueError, "virtual.*route"):
            run_scenario(config, identity)

    def test_invalid_gain_is_explicit(self):
        with self.assertRaisesRegex(ValueError, "gain"):
            run_scenario(scenario(), lambda *args: (float("nan"), 1, 0))

    def test_curved_sweep_detects_obstacle_missed_by_endpoint_chord(self):
        config = scenario()
        config.update(border_phys=square(10), walk_speed=math.pi, dt=1,
                      poi=[{"x": math.pi, "y": 0}], user_radius=.01, max_steps=1)
        config["obstacles_phys"] = [[{"x": .95, "y": .95}, {"x": 1.05, "y": .95},
                                      {"x": 1.05, "y": 1.05}, {"x": .95, "y": 1.05}]]
        result = run_scenario(config, lambda *args: (1, 1, 1))
        self.assertEqual(result["events"][0]["reason"], "obstacle")
        self.assertEqual(result["progress"]["virtual_distance"], 0)

    def test_concave_border_sweep_rejects_exit_and_reentry(self):
        config = scenario()
        config["border_phys"] = [{"x": 0, "y": 0}, {"x": 3, "y": 0},
                                 {"x": 3, "y": 1}, {"x": 1, "y": 1},
                                 {"x": 1, "y": 3}, {"x": 0, "y": 3}]
        config.update(initial_user_phys={"x": .5, "y": 2.5, "angle": -math.pi / 4},
                      initial_user_virt={"x": .5, "y": 2.5, "angle": -math.pi / 4},
                      poi=[{"x": 2.5, "y": .5}], walk_speed=math.sqrt(8), dt=1,
                      max_steps=1, user_radius=.05)
        result = run_scenario(config, identity)
        self.assertEqual(result["events"][0]["reason"], "boundary")
        self.assertEqual(result["progress"]["virtual_distance"], 0)

    def test_initial_overlap_and_nonfinite_configuration_are_explicit(self):
        config = scenario()
        config["users"] = [dict(config), dict(config)]
        with self.assertRaisesRegex(ValueError, "overlap"):
            run_scenario(config, identity)
        config = scenario()
        config["dt"] = float("inf")
        with self.assertRaisesRegex(ValueError, "dt"):
            run_scenario(config, identity)

    def test_three_person_collision_batch_is_independent_of_user_order(self):
        config = scenario()
        config.update(border_phys=square(5), user_radius=.1, dt=1, walk_speed=2, max_steps=1)
        positions = [("a", -1, 0, 0), ("b", 0, -1, math.pi / 2), ("c", 1.5, .5, math.pi)]
        users = [{"id": name, "initial_user_phys": {"x": x, "y": y, "angle": angle},
                  "initial_user_virt": {"x": x, "y": y, "angle": angle},
                  "poi": [{"x": x + 2 * math.cos(angle), "y": y + 2 * math.sin(angle)}]}
                 for name, x, y, angle in positions]
        outcomes = []
        for order in (users, list(reversed(users))):
            config["users"] = order
            result = run_scenario(config, identity)
            outcomes.append({user["id"]: (user["physical_trajectory"][-1], user["progress"], user["resets"])
                             for user in result["users"]})
            self.assertEqual({e["user"] for e in result["events"]}, {"a", "b", "c"})
            self.assertTrue(all(u["progress"]["virtual_distance"] == 0 for u in result["users"]))
        self.assertEqual(outcomes[0], outcomes[1])

    def test_invalid_obstacle_arrays_produce_readable_errors(self):
        for field in ("obstacles_phys", "obstacles_virt"):
            for value in (None, 42, "not polygons", {}):
                with self.subTest(field=field, value=value):
                    config = scenario()
                    config[field] = value
                    with self.assertRaisesRegex(ValueError, field):
                        run_scenario(config, identity)

    def test_reset_probe_sweeps_between_samples_against_small_static_user(self):
        user = {"pp": (0, 0), "pa": math.pi, "radius": .0001}
        other = {"pp": (.0125, 0), "pa": 0, "radius": .0001}
        border = tuple((p["x"], p["y"]) for p in square(2))
        angle, can_move = _reset_heading(user, [user, other], border, (), .5)
        self.assertTrue(can_move)
        endpoint = .5 * math.cos(angle), .5 * math.sin(angle)
        self.assertGreater(point_segment_distance(other["pp"], user["pp"], endpoint), .0002)


if __name__ == "__main__":
    unittest.main()
