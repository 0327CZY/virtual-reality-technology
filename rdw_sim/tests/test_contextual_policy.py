"""Cost sensitivity, layout isolation and frozen static inference contracts."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from rdw_sim.adaptive import fit_selector
from rdw_sim.contextual_policy import (ContextualPolicy, _local_explain,
                                       fit_contextual_policy)
from rdw_sim.contextual_training import development_cases
from rdw_sim.simulation import run_scenario


def fixture():
    cases = development_cases()[:8]
    rows = [dict(case_id=c["id"],split="development",method=m,completed=True,
                 reset_count=(i+1 if m=="p2r" else 8-i))
            for i,c in enumerate(cases) for m in ("p2r","apf_s2t")]
    return cases,rows


class ContextualPolicyTests(unittest.TestCase):
    def test_generator_geometry_is_valid_and_independent_layout_groups_are_explicit(self):
        cases = development_cases()
        self.assertEqual(len(cases),36)
        self.assertEqual(len({c["layout_family"] for c in cases}),18)
        self.assertEqual(cases,development_cases())
        for case in cases:
            with self.subTest(case=case["id"]):
                result = run_scenario(case["config"],lambda *a:(1,1,0),options={"max_steps":0})
                self.assertEqual(result["status"],"timeout")

    def test_model_uses_cost_magnitude_instead_of_only_winner_labels(self):
        config = development_cases()[0]["config"]
        from rdw_sim.adaptive import context_features
        features = context_features(config)
        fitted = dict(base=dict(feature_scales=[1]*7,fixed_method="p2r"),
                      prior_means=[[0,0],[0,0]],prior_strength=0,neighbours=2,
                      samples=[dict(case_id="a",features=features,costs=[[0,0],[0,1]]),
                               dict(case_id="b",features=features,costs=[[0,10],[0,0]])])
        self.assertEqual(_local_explain(config,fitted)["method"],"apf_s2t")
        fitted["samples"][1]["costs"][0][1] = .1
        self.assertEqual(_local_explain(config,fitted)["method"],"p2r")

    def test_leakage_missing_pairs_duplicates_and_missing_groups_are_rejected(self):
        cases,rows = fixture()
        for mutate in (lambda cs,rs:rs[0].update(split="holdout"),
                       lambda cs,rs:cs[0].update(split="holdout"),
                       lambda cs,rs:cs[0].pop("layout_family"),
                       lambda cs,rs:rs.pop(),
                       lambda cs,rs:rs.append(copy.deepcopy(rs[0]))):
            cs,rs = copy.deepcopy(cases),copy.deepcopy(rows)
            mutate(cs,rs)
            with self.assertRaises(ValueError):
                fit_contextual_policy(cs,rs)

    def test_grouped_cv_matched_baselines_and_serialization(self):
        cases,rows = fixture()
        fitted = fit_contextual_policy(cases,rows)
        data = fitted.to_dict()
        assignments = data["validation"]["assignments"]
        for prediction in data["validation"]["predictions"]:
            self.assertEqual(prediction["fold"],assignments[prediction["layout_family"]])
        self.assertEqual(len(data["validation"]["predictions"]),len(cases))
        matched = fit_selector({c["id"]:c["config"] for c in cases},rows,("p2r","apf_s2t"))
        restored = ContextualPolicy.from_dict(data)
        with patch("rdw_sim.simulation.run_scenario",side_effect=AssertionError("inference must be static")):
            for case in cases:
                config = case["config"]
                self.assertEqual(restored.select(config),fitted.select(config))
                self.assertEqual(restored.simple_select(config),matched.simple_select(config))
                self.assertEqual(restored.nearest_select(config),matched.select(config))
        data["selected_family"] = "invalid"
        self.assertEqual(restored.to_dict()["candidate_methods"],["p2r","apf_s2t"])
        with self.assertRaises(ValueError):
            ContextualPolicy.from_dict(data)

    def test_cv_uses_threshold_on_ties(self):
        cases,rows = fixture()
        for row in rows:
            row["reset_count"] = 1
        self.assertEqual(fit_contextual_policy(cases,rows).to_dict()["selected_family"],"matched_threshold")

    def test_training_refuses_unbound_cache_before_overwriting_cases(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            (output/"paired_rows.jsonl").write_text(json.dumps({"case_id":"stale"})+"\n",encoding="utf-8")
            (output/"cases.json").write_text("preserve old provenance",encoding="utf-8")
            result = subprocess.run([sys.executable,"-m","rdw_sim.contextual_training",
                                     "--output",directory,"--collect-only"],capture_output=True,text=True)
            self.assertNotEqual(result.returncode,0)
            self.assertIn("refusing stale/unbound cache",result.stderr)
            self.assertEqual((output/"cases.json").read_text(encoding="utf-8"),"preserve old provenance")

    def test_invalid_nested_model_data_raises_value_error(self):
        cases,rows = fixture()
        data = fit_contextual_policy(cases,rows).to_dict()
        for mutate in (lambda d:d.pop("fitted"),
                       lambda d:d["fitted"]["base"].update(feature_scales=[0]*7),
                       lambda d:d["fitted"]["base"]["samples"][0].update(features=[1]),
                       lambda d:d["fitted"]["base"]["simple_rule"].update(feature=99),
                       lambda d:d["fitted"].update(neighbours=True),
                       lambda d:d["fitted"].update(prior_means=[[0,1],[0,float("nan")]]),
                       lambda d:d["fitted"]["samples"][0].update(costs=[])):
            malformed = copy.deepcopy(data)
            mutate(malformed)
            with self.assertRaises(ValueError):
                ContextualPolicy.from_dict(malformed)

    def test_cli_reports_invalid_model_as_usage_error(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            scenario,model = root/"scenario.json",root/"model.json"
            scenario.write_text(json.dumps(development_cases()[0]["config"]),encoding="utf-8")
            model.write_text(json.dumps(dict(version=1,candidate_methods=["p2r","apf_s2t"],
                                              selected_family="shrunken_local_cost",fitted=[])),encoding="utf-8")
            result = subprocess.run([sys.executable,"-m","rdw_sim",str(scenario),"--controller","adaptive_context",
                                     "--selector-model",str(model)],capture_output=True,text=True)
            self.assertEqual(result.returncode,2)
            self.assertIn("fitted data and baseline must be objects",result.stderr)
            self.assertNotIn("Traceback",result.stderr)


if __name__ == "__main__":
    unittest.main()
