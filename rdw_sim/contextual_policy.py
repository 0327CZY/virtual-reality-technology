"""Cost-sensitive static context policy, fitted on independent development only.

This project-specific experiment uses shrinkage of local paired outcome costs.
It is not SRC/COPPER, and makes no novelty or user-comfort claim. Inference
reads only seven pre-run context features and frozen fitted data; no simulation.
Grouped development CV chooses the local policy only if it improves the same
training-data threshold baseline; otherwise the primary policy is that baseline.
"""
from __future__ import annotations
import copy
import hashlib
import json
import math
from pathlib import Path
import random
import time

from .adaptive import FEATURE_NAMES, context_features, fit_selector, SelectionModel

CANDIDATES = ("p2r", "apf_s2t")
NEIGHBOURS = 8
PRIOR_STRENGTH = 6.0
DEFAULT_MODEL_PATH = Path(__file__).with_name("models") / "contextual_policy_v1.json"


def _fit_local(cases, rows):
    base = fit_selector({c["id"]:c["config"] for c in cases}, rows, CANDIDATES).to_dict()
    indexed = {(r["case_id"],r["method"]):r for r in rows}
    samples = []
    for case in sorted(cases, key=lambda c:c["id"]):
        costs = []
        for method in CANDIDATES:
            row = indexed[case["id"],method]
            # Unknown resets after error cannot become an apparent zero-cost win.
            costs.append([float(not row["completed"]), float(row["reset_count"])
                          if row.get("reset_count") is not None else 10000.0])
        samples.append(dict(case_id=case["id"], features=context_features(case["config"]), costs=costs))
    means = [[sum(s["costs"][m][j] for s in samples)/len(samples) for j in range(2)] for m in range(2)]
    return dict(base=base, samples=samples, prior_means=means,
                neighbours=NEIGHBOURS, prior_strength=PRIOR_STRENGTH)


def _local_explain(config, fitted):
    features = context_features(config)
    scales = fitted["base"]["feature_scales"]
    def distance(sample):
        return sum(((x-y)/scale)**2 for x,y,scale in zip(features,sample["features"],scales))
    neighbours = sorted(fitted["samples"], key=lambda sample:(distance(sample),sample["case_id"]))[:fitted["neighbours"]]
    # A bounded kernel avoids a single nearly identical development scene
    # dominating costs. Six global pseudo-observations shrink the eight locals.
    weighted = [(s,1/(1+distance(s))) for s in neighbours]
    total = fitted["prior_strength"] + sum(w for _,w in weighted)
    costs = {}
    for index,method in enumerate(CANDIDATES):
        costs[method] = [(fitted["prior_strength"]*fitted["prior_means"][index][j]
                         +sum(w*s["costs"][index][j] for s,w in weighted))/total for j in range(2)]
    fixed = fitted["base"]["fixed_method"]
    ordered = (fixed,) + tuple(m for m in CANDIDATES if m != fixed)
    method = min(ordered, key=lambda m:costs[m])
    return dict(method=method, predicted_costs=costs,
                neighbours=[s["case_id"] for s in neighbours], features=dict(zip(FEATURE_NAMES,features)))


class ContextualPolicy:
    def __init__(self, data):
        if not isinstance(data,dict) or type(data.get("version")) is not int or data.get("version") != 1:
            raise ValueError("unsupported contextual policy version")
        if data.get("candidate_methods") != list(CANDIDATES):
            raise ValueError("contextual policy requires the frozen two-candidate pool")
        if data.get("selected_family") not in ("shrunken_local_cost", "matched_threshold"):
            raise ValueError("invalid selected family")
        self._validate_fitted(data.get("fitted"))
        self.data = copy.deepcopy(data)
        self._baseline = SelectionModel.from_dict(self.data["fitted"]["base"])

    @staticmethod
    def _validate_fitted(fitted):
        def number(value, positive=False):
            return (isinstance(value,(int,float)) and not isinstance(value,bool)
                    and math.isfinite(value) and (value>0 if positive else value>=0))
        def vector(values, length, nonnegative=False):
            return (isinstance(values,list) and len(values)==length
                    and all(number(v) if nonnegative else isinstance(v,(int,float))
                            and not isinstance(v,bool) and math.isfinite(v) for v in values))
        try:
            if not isinstance(fitted,dict) or not isinstance(fitted.get("base"),dict):
                raise ValueError("fitted data and baseline must be objects")
            base = fitted["base"]
            if (type(base.get("version")) is not int or base.get("version")!=1 or base.get("candidate_methods")!=list(CANDIDATES)
                    or base.get("feature_names")!=list(FEATURE_NAMES)
                    or base.get("fixed_method") not in CANDIDATES):
                raise ValueError("invalid frozen baseline metadata")
            scales = base.get("feature_scales")
            if not isinstance(scales,list) or len(scales)!=len(FEATURE_NAMES) or not all(number(v,True) for v in scales):
                raise ValueError("feature scales must contain seven positive finite numbers")
            for key in ("samples",):
                samples = base.get(key)
                if not isinstance(samples,list) or not samples:
                    raise ValueError("baseline samples must be a nonempty list")
                for sample in samples:
                    if (not isinstance(sample,dict) or not isinstance(sample.get("case_id"),str)
                            or not vector(sample.get("features"),len(FEATURE_NAMES))
                            or sample.get("method") not in CANDIDATES):
                        raise ValueError("invalid baseline sample")
            rule = base.get("simple_rule")
            if not isinstance(rule,dict) or any(rule.get(k) not in CANDIDATES for k in ("left_method","right_method")):
                raise ValueError("invalid threshold methods")
            feature = rule.get("feature")
            if feature is not None and (isinstance(feature,bool) or not isinstance(feature,int)
                                        or not 0<=feature<len(FEATURE_NAMES)
                                        or not vector([rule.get("threshold")],1)):
                raise ValueError("invalid threshold feature or value")
            neighbours = fitted.get("neighbours")
            if isinstance(neighbours,bool) or not isinstance(neighbours,int) or neighbours<1:
                raise ValueError("neighbours must be a positive integer")
            if not number(fitted.get("prior_strength"),True):
                raise ValueError("prior strength must be finite and positive")
            costs = lambda values: isinstance(values,list) and len(values)==2 and all(vector(v,2,True) for v in values)
            if not costs(fitted.get("prior_means")):
                raise ValueError("invalid prior cost matrix")
            samples = fitted.get("samples")
            if not isinstance(samples,list) or not samples:
                raise ValueError("local samples must be a nonempty list")
            for sample in samples:
                if (not isinstance(sample,dict) or not isinstance(sample.get("case_id"),str)
                        or not vector(sample.get("features"),len(FEATURE_NAMES)) or not costs(sample.get("costs"))):
                    raise ValueError("invalid local sample")
        except (KeyError,TypeError,IndexError,OverflowError) as error:
            raise ValueError("malformed contextual policy fitted data") from error

    @classmethod
    def from_dict(cls, data):
        return cls(data)

    @classmethod
    def load(cls, path=DEFAULT_MODEL_PATH):
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))

    def to_dict(self):
        return copy.deepcopy(self.data)

    def explain(self, config):
        result = _local_explain(config,self.data["fitted"])
        result.update(algorithm="group-validated-static-cost-policy-v1", family=self.data["selected_family"],
                      uses_full_candidate_outcomes=False, selection_stage="before_full_run")
        result["local_method"] = result["method"]
        if self.data["selected_family"] == "matched_threshold":
            result["method"] = self.simple_select(config)
        return result

    def select(self, config):
        return self.explain(config)["method"]

    def simple_select(self, config):
        return self._baseline.simple_select(config)

    def nearest_select(self, config):
        return self._baseline.select(config)


def fit_contextual_policy(cases, rows):
    """Fit 36 paired cases, using layout groups for six out-of-fold comparisons.

    Hyperparameters/fold seed are fixed constants, not a search over test data.
    Rows are complete paired development outcomes under identical common bounds.
    """
    cases, rows = list(cases), list(rows)
    started = time.perf_counter()
    if not cases or any(c.get("split") not in ("development","dev") for c in cases):
        raise ValueError("development cases only")
    if len({c["id"] for c in cases}) != len(cases):
        raise ValueError("duplicate development case")
    if any(not c.get("layout_family") for c in cases):
        raise ValueError("layout groups required")
    ids = {c["id"] for c in cases}
    if any(r.get("split") not in ("development","dev") or r.get("case_id") not in ids
           or r.get("method") not in CANDIDATES for r in rows):
        raise ValueError("paired development rows from the frozen candidate pool only")
    fitted = _fit_local(cases, rows)  # common validation checks matrix completeness
    groups = sorted({c["layout_family"] for c in cases})
    if len(groups) < 3:
        raise ValueError("at least three layout groups required")
    random.Random(730222).shuffle(groups)
    folds = min(6,len(groups))
    assignments = {group:index%folds for index,group in enumerate(groups)}
    metrics = {name:dict(failed_runs=0,total_resets=0,selected_counts={m:0 for m in CANDIDATES})
               for name in ("shrunken_local_cost","matched_threshold","matched_1nn","matched_fixed")}
    indexed = {(r["case_id"],r["method"]):r for r in rows}
    predictions = []
    for fold in range(folds):
        train = [c for c in cases if assignments[c["layout_family"]] != fold]
        train_ids = {c["id"] for c in train}
        local = _fit_local(train,[r for r in rows if r["case_id"] in train_ids])
        baseline = SelectionModel.from_dict(local["base"])
        for case in cases:
            if assignments[case["layout_family"]] != fold:
                continue
            decisions = dict(shrunken_local_cost=_local_explain(case["config"],local)["method"],
                             matched_threshold=baseline.simple_select(case["config"]),
                             matched_1nn=baseline.select(case["config"]), matched_fixed=baseline.fixed_method)
            predictions.append(dict(case_id=case["id"],layout_family=case["layout_family"],fold=fold,methods=decisions))
            for family,method in decisions.items():
                row = indexed[case["id"],method]
                metrics[family]["failed_runs"] += int(not row["completed"])
                metrics[family]["total_resets"] += row["reset_count"] if row.get("reset_count") is not None else 10000
                metrics[family]["selected_counts"][method] += 1
    score = lambda family: (metrics[family]["failed_runs"],metrics[family]["total_resets"])
    selected = "shrunken_local_cost" if score("shrunken_local_cost") < score("matched_threshold") else "matched_threshold"
    digest = hashlib.sha256(json.dumps(dict(cases=cases,rows=rows),sort_keys=True,separators=(",",":")).encode()).hexdigest()
    return ContextualPolicy(dict(version=1, algorithm="group-validated-static-cost-policy-v1",
        candidate_methods=list(CANDIDATES), selected_family=selected, fitted=fitted,
        training_digest_sha256=digest, training_case_ids=sorted(ids),
        validation=dict(group_key="layout_family",fold_count=folds,fold_seed=730222,
                        hyperparameters=dict(neighbours=NEIGHBOURS,prior_strength=PRIOR_STRENGTH),
                        objective=["failed_runs","total_resets"],metrics=metrics,
                        selected_family=selected, tie_policy="matched_threshold",
                        assignments=assignments,predictions=predictions),
        provenance=dict(training_only=True,observed_test_outcomes=False,
                        candidate_runs=len(rows),context_features=list(FEATURE_NAMES),
                        candidate_runtime_seconds=sum(r.get("runtime_seconds",0) for r in rows),
                        fitting_seconds=time.perf_counter()-started,
                        unseen_context_policy="same seven features, bounded local kernel and global shrinkage; no test recalibration",
                        missing_outcome_policy="reject missing pairs; error is failure plus 10000 ranking-only reset cost",
                        unavailable_context_policy="missing required geometry/initial pose raises; routes may be empty")))
