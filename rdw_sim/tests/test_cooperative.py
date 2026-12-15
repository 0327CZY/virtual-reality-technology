import unittest

from rdw_sim.benchmark import COMMON_LIMITS
from rdw_sim.cooperative import CooperativeController, Plan, pair_cost, joint_choice
from rdw_sim.cooperative_eval import cases
from rdw_sim.registry import make_controller
from rdw_sim.simulation import run_scenario


def scene():
    return next(c["config"] for c in cases() if c["id"] == "radial_3_3.5")


class CooperativeTests(unittest.TestCase):
    def test_swept_joint_cost(self):
        a = Plan((), ((-1, 0), (1, 0)), .2, 0.)
        b = Plan((), ((0, -1), (0, 1)), .2, 0.)
        c = Plan((), ((0, -1), (0, -.8)), .2, .3)
        self.assertGreater(pair_cost(a, b), 90)
        self.assertEqual(joint_choice([[a], [b, c]]), (0, 1))

    def test_same_routes_with_and_without_coordination(self):
        off = run_scenario(scene(), CooperativeController(joint=False), options=COMMON_LIMITS)
        ctrl = CooperativeController()
        on = run_scenario(scene(), ctrl, options=COMMON_LIMITS)
        self.assertEqual(on["status"], "completed")
        self.assertEqual(off["status"], "completed")
        self.assertTrue(any(e["reason"] == "user" for e in off["events"]))
        self.assertFalse(on["events"])
        self.assertGreater(ctrl.diagnostics()["joint_changes"], 0)
        for u, v in zip(on["users"], off["users"]):
            self.assertAlmostEqual(u["progress"]["virtual_distance"], v["progress"]["virtual_distance"])
            for g in u["gains"]:
                self.assertTrue(.86 <= g["translation_gain"] <= 1.26)
                self.assertLessEqual(abs(g["curvature"]), 1/7.5)

    def test_permutation_and_wrapper(self):
        config = scene()
        def run(bounded):
            result = run_scenario(config, make_controller("cooperative", common_limits=bounded),
                                  options=COMMON_LIMITS)
            return {u["id"]: u["physical_trajectory"] for u in result["users"]}
        reference = run(False)
        config["users"].reverse()
        self.assertEqual(reference, run(True))

    def test_stationary_finished_user(self):
        config = scene()
        config["users"] = config["users"][:2]
        parked = config["users"][1]
        parked["poi"] = []
        parked["initial_user_phys"].update(x=9, y=9)
        result = run_scenario(config, CooperativeController(), options=COMMON_LIMITS)
        self.assertEqual(result["status"], "completed")
        self.assertFalse(result["events"])
        self.assertFalse(result["users"][1]["gains"])

    def test_single_matches_bounded_p2r(self):
        config = scene()
        config["users"] = config["users"][:1]
        def run(name):
            return run_scenario(config, make_controller(name, common_limits=True), options=COMMON_LIMITS)
        self.assertEqual(run("p2r"), run("cooperative"))

    def test_reset_forces_new_plan(self):
        ctrl = CooperativeController()
        config = scene()
        config["users"] = config["users"][:2]
        config["users"][0]["initial_user_phys"].update(x=17.79, y=9)
        config["max_steps"] = 2
        result = run_scenario(config, ctrl, options=COMMON_LIMITS)
        self.assertTrue(result["events"])
        self.assertEqual(ctrl.diagnostics()["planning_rounds"], 2)
