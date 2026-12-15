"""Paired multi-user evaluation, including matched no-joint-cost ablation."""
import argparse
import csv
import math
from pathlib import Path

from .benchmark import COMMON_LIMITS
from .benchmark_cases import _case, _user, benchmark_cases, rectangle
from .cooperative import CooperativeController
from .independent_cases import independent_cases
from .registry import make_controller
from .simulation import run_scenario


def cases():
    for case in benchmark_cases() + independent_cases():
        if len(case["config"]["users"]) > 1:
            yield case
    # Evenly spaced starts. Every straight route crosses the shared centre.
    for n in (2, 3, 4):
        for radius in (2.5, 3.5, 4.5):
            users = []
            for i in range(n):
                angle = 2*math.pi*i/n
                dx, dy = radius*math.cos(angle), radius*math.sin(angle)
                start = (9-dx, 9-dy)
                users.append(_user(start, start, [[9+dx, 9+dy]], angle, str(i)))
            yield _case(f"radial_{n}_{radius}", "stress", 0, "square", "radial",
                        rectangle(18, 18), (0, 0), [], users=users)


def evaluate():
    for case in cases():
        for name in ("p2r", "independent", "cooperative"):
            controller = (CooperativeController(joint=False) if name == "independent"
                          else make_controller(name, common_limits=True))
            result = run_scenario(case["config"], controller, options=COMMON_LIMITS)
            events = result["events"]
            peer = sum(e["reason"] == "user" for e in events)
            yield dict(case=case["id"], split=case["split"], users=len(result["users"]),
                       method=name, status=result["status"], resets=len(events),
                       user_resets=peer, static_resets=len(events)-peer,
                       virtual_m=round(sum(u["progress"]["virtual_distance"]
                                           for u in result["users"]), 4))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    rows = list(evaluate())
    with args.output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    for name in dict.fromkeys(r["method"] for r in rows):
        group = [r for r in rows if r["method"] == name]
        print(name, len(group), "cases, resets", sum(r["resets"] for r in group),
              "user resets", sum(r["user_resets"] for r in group))
    if any(r["status"] != "completed" for r in rows):
        raise SystemExit("Incomplete runs. Inspect the CSV.")
