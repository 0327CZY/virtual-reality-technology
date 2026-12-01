import dataclasses
import math
import unittest

from rdw_sim.control_api import ControlState
from rdw_sim.simulation import run_scenario


def square(size):
    return [(-size, -size), (size, -size), (size, size), (-size, size)]


def scenario():
    return {"border_phys": square(2), "border_virt": square(20),
            "initial_user_phys": {"x": 0, "y": 0, "angle": 0},
            "initial_user_virt": {"x": 0, "y": 0, "angle": 0},
            "poi": [(3, 0)], "walk_speed": 1, "turn_speed": math.pi,
            "dt": .1, "max_steps": 100}


class Identity:
    def __init__(self):
        self.states = []

    def gains(self, state):
        self.states.append(state)
        return 1, 1, 0


class ControlApiTests(unittest.TestCase):
    def test_object_controller_preserves_legacy_result(self):
        self.assertEqual(run_scenario(scenario(), Identity()),
                         run_scenario(scenario(), lambda *args: (1, 1, 0)))

    def test_state_contains_requested_motion_and_both_spaces(self):
        config = scenario()
        config.update(poi=[(.05, 0)], controller_options={"seed": 4})
        controller = Identity()
        run_scenario(config, controller, options={"extra": 7})
        state, = controller.states
        self.assertIsInstance(state, ControlState)
        self.assertEqual(state.physical_position, (0, 0))
        self.assertEqual(state.physical_heading, 0)
        self.assertEqual(state.physical_border, tuple(square(2)))
        self.assertEqual(state.physical_obstacles, ())
        self.assertEqual(state.virtual_position, (0, 0))
        self.assertEqual(state.virtual_heading, 0)
        self.assertEqual(state.virtual_border, tuple(square(20)))
        self.assertEqual(state.virtual_obstacles, ())
        self.assertEqual(state.virtual_turn, 0)
        self.assertAlmostEqual(state.virtual_distance, .05)
        self.assertEqual(state.others, ())
        self.assertEqual((state.user_id, state.radius, state.dt), ("0", .2, .1))
        self.assertEqual(state.options, {"seed": 4, "extra": 7})
        with self.assertRaises(dataclasses.FrozenInstanceError):
            state.physical_heading = 9

    def test_turn_state_has_no_requested_distance(self):
        config = scenario()
        config.update(poi=[(0, 1)], max_steps=1)
        controller = Identity()
        result = run_scenario(config, controller)
        self.assertAlmostEqual(controller.states[0].virtual_turn, math.pi * .1)
        self.assertEqual(controller.states[0].virtual_distance, 0)
        self.assertEqual(result["gains"][0]["mode"], "turn")

    def test_state_options_are_isolated_between_calls(self):
        class Mutating(Identity):
            def gains(self, state):
                self.assert_clean = "mutated" not in state.options
                state.options["mutated"] = True
                return super().gains(state)
        controller = Mutating()
        run_scenario(scenario(), controller)
        self.assertTrue(controller.assert_clean)

    def test_native_reset_requires_opt_in_and_notifies_common_reset(self):
        class Native(Identity):
            def __init__(self):
                super().__init__()
                self.requests, self.notifications = [], []

            def reset(self, state, reason):
                self.requests.append((state, reason))
                return math.pi / 2

            def on_reset(self, state):
                self.notifications.append(state)
        controller = Native()
        result = run_scenario(scenario(), controller)
        self.assertFalse(controller.requests)
        self.assertTrue(controller.notifications)
        self.assertTrue(all(not e["native_reset"] for e in result["events"]))
        controller = Native()
        result = run_scenario(scenario(), controller, native_reset=True)
        self.assertTrue(controller.requests)
        self.assertTrue(result["events"][0]["native_reset"])
        self.assertAlmostEqual(result["events"][0]["angle_after"], math.pi / 2)
        self.assertAlmostEqual(controller.notifications[0].physical_heading, math.pi / 2)
        self.assertEqual(controller.requests[0][1], "boundary")

    def test_missing_none_invalid_or_unsafe_native_reset_falls_back(self):
        baseline = run_scenario(scenario(), Identity())
        for heading in (None, float("nan"), float("inf"), True, "bad", 0):
            class Native(Identity):
                def reset(self, state, reason):
                    return heading
            with self.subTest(heading=heading):
                self.assertEqual(run_scenario(scenario(), Native(), native_reset=True), baseline)
        self.assertEqual(run_scenario(scenario(), Identity(), native_reset=True), baseline)

    def test_native_reset_probe_sweeps_against_tiny_static_user(self):
        config = scenario()
        config.update(user_radius=.0001, max_steps=1)
        config["users"] = [
            {"id": "moving", "initial_user_phys": {"x": 1.99, "y": 0},
             "initial_user_virt": {"x": 0, "y": 0}, "poi": [(1, 0)]},
            {"id": "static", "initial_user_phys": {"x": 1.9775, "y": 0},
             "initial_user_virt": {"x": 0, "y": 0}, "poi": []}]
        class Native(Identity):
            def reset(self, state, reason):
                return math.pi
        result = run_scenario(config, Native(), native_reset=True)
        self.assertFalse(result["events"][0]["native_reset"])

    def test_native_reset_probe_sweeps_against_thin_obstacle(self):
        config = scenario()
        config.update(user_radius=.0001, max_steps=1,
                      initial_user_phys={"x": 1.99, "y": 0})
        config["obstacles_phys"] = [[(1.977, -.001), (1.978, -.001),
                                      (1.978, .001), (1.977, .001)]]
        class Native(Identity):
            def reset(self, state, reason):
                return math.pi
        result = run_scenario(config, Native(), native_reset=True)
        self.assertFalse(result["events"][0]["native_reset"])

    def test_native_heading_rejects_obstacle_beyond_short_probe_but_within_step(self):
        config = scenario()
        config.update(dt=1, max_steps=10, blocked_steps=3,
                      initial_user_phys={"x": 1.7, "y": 0},
                      obstacles_phys=[[(1.5, .8), (1.9, .8), (1.9, 1), (1.5, 1)]])

        class Native(Identity):
            def reset(self, state, reason):
                return math.pi / 2

        result = run_scenario(config, Native(), native_reset=True)
        self.assertEqual(result["status"], "completed")
        self.assertFalse(result["events"][0]["native_reset"])

    def test_all_reset_choices_precede_notifications_and_use_same_snapshot(self):
        config = scenario()
        config.update(border_phys=square(5), dt=1, walk_speed=2, max_steps=1)
        users = [
            {"id": "a", "initial_user_phys": {"x": -1, "y": 0},
             "initial_user_virt": {"x": 0, "y": 0}, "poi": [(2, 0)]},
            {"id": "b", "initial_user_phys": {"x": 1, "y": 0, "angle": math.pi},
             "initial_user_virt": {"x": 0, "y": 0, "angle": math.pi}, "poi": [(-2, 0)]}]
        class Native(Identity):
            def __init__(self):
                super().__init__()
                self.calls = []

            def reset(self, state, reason):
                self.calls.append(("reset", state))
                return math.pi if state.user_id == "a" else 0

            def on_reset(self, state):
                self.calls.append(("notify", state))
        outcomes = []
        for ordered in (users, list(reversed(users))):
            config["users"] = ordered
            controller = Native()
            result = run_scenario(config, controller, native_reset=True)
            self.assertEqual([kind for kind, _ in controller.calls],
                             ["reset", "reset", "notify", "notify"])
            for kind, state in controller.calls[:2]:
                self.assertEqual(state.others, ((1, 0, .2),) if state.user_id == "a" else ((-1, 0, .2),))
            outcomes.append({u["id"]: (u["physical_trajectory"], u["resets"])
                             for u in result["users"]})
        self.assertEqual(*outcomes)

    def test_disabling_trace_preserves_gains_events_and_progress(self):
        recorded = run_scenario(scenario(), Identity())
        compact = run_scenario(scenario(), Identity(), record_trace=False)
        self.assertEqual(compact["physical_trajectory"], [])
        self.assertEqual(compact["virtual_trajectory"], [])
        for key in ("gains", "events", "progress", "status", "steps"):
            self.assertEqual(compact[key], recorded[key])
        self.assertTrue(all("mode" in g and "applied" in g for g in compact["gains"]))


if __name__ == "__main__":
    unittest.main()
