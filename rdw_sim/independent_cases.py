"""Preregistered independent evaluation instances. Do not use for development.

Twenty-four scenarios, four genuinely different layouts in each of six families.
Declared without inspecting any controller results; original six development
instances remain the only fitting data in the primary experiment.
"""
from copy import deepcopy
import math

from .benchmark_cases import _case, _user, rectangle
from .geometry import clearance, distance, segment_collision
from .simulation import _polygon


def independent_cases():
    r = rectangle
    specs = [
        ("open", r(13, 11), (3, 4), [[3, 4], [24, 7], [15, 22], [4, 15]], {}),
        ("open", r(17, 12), (6, 3), [[6, 3], [6, 24], [21, 24], [21, 10]], {}),
        ("open", [[0, 0], [16, 0], [18, 10], [4, 14]], (7, 5), [[7, 5], [24, 16], [10, 25], [3, 9]], {}),
        ("open", [[0, 0], [14, 0], [17, 7], [10, 15], [0, 11]], (5, 7), [[5, 7], [22, 7], [11, 18], [22, 26]], {}),
        ("narrow", r(3.6, 17), (1.8, 5), [[4, 4], [23, 4], [23, 9], [6, 9]], {}),
        ("narrow", r(23, 5.5), (6, 2.5), [[4, 4], [14, 15], [25, 4], [16, 22]], {}),
        ("narrow", [[0, 0], [5, 0], [3.4, 24], [0, 24]], (2, 7), [[5, 5], [5, 25], [11, 25], [11, 7]], {}),
        ("narrow", [[0, 0], [22, 0], [22, 3.2], [13, 4.6], [0, 3.8]], (4, 1.8), [[3, 6], [25, 6], [16, 16], [4, 20]], {}),
        ("concave", [[0, 0], [16, 0], [16, 6], [7, 6], [7, 13], [0, 13]], (3, 4), [[3, 3], [22, 3], [13, 19], [5, 12]], {}),
        ("concave", [[0, 0], [16, 0], [16, 15], [11, 15], [11, 5], [5, 5], [5, 15], [0, 15]], (3, 3), [[4, 4], [17, 14], [25, 5], [8, 23]], {}),
        ("concave", [[0, 0], [17, 0], [17, 5], [11, 5], [11, 17], [6, 17], [6, 5], [0, 5]], (8, 3), [[5, 5], [24, 5], [24, 19], [8, 19]], {}),
        ("concave", [[0, 5], [5, 5], [5, 0], [11, 0], [11, 5], [17, 5], [17, 11], [11, 11], [11, 17], [5, 17], [5, 11], [0, 11]], (8, 8), [[6, 6], [22, 20], [4, 25], [18, 7]], {}),
        ("obstacle", r(14, 14), (3, 3), [[3, 3], [23, 3], [23, 18], [7, 18]], {"obstacles": [[[6, 5], [9, 5], [9, 9], [6, 9]]]}),
        ("obstacle", r(18, 12), (3, 6), [[4, 5], [24, 15], [15, 24], [3, 16]], {"obstacles": [[[7, 2], [10, 2], [10, 6], [7, 6]], [[12, 7], [15, 7], [15, 10], [12, 10]]]}),
        ("obstacle", r(13, 17), (3, 4), [[3, 4], [3, 24], [19, 24], [19, 6]], {"obstacles": [[[5, 7], [9, 5], [10, 11], [6, 12]]]}),
        ("obstacle", [[0, 0], [19, 0], [19, 15], [0, 15]], (4, 3), [[4, 3], [24, 11], [7, 24], [7, 10]], {"obstacles": [[[4, 7], [8, 7], [8, 10], [4, 10]], [[12, 3], [15, 3], [15, 12], [12, 12]]]}),
        ("enclosed", r(12, 10), (3, 3), [[3, 3], [22, 3], [22, 18], [3, 18]], {"virtual_border": r(26, 22), "virtual_obstacles": [[[9, 8], [15, 8], [15, 13], [9, 13]]]}),
        ("enclosed", [[0, 0], [15, 0], [17, 11], [0, 13]], (5, 5), [[4, 4], [4, 22], [22, 22], [22, 5]], {"virtual_border": r(27, 27), "virtual_obstacles": [[[9, 7], [12, 7], [12, 17], [9, 17]], [[16, 9], [19, 9], [19, 16], [16, 16]]]}),
        ("enclosed", r(9, 15), (4, 4), [[3, 3], [23, 3], [23, 14], [13, 14], [13, 22], [3, 22]], {"virtual_border": [[0, 0], [27, 0], [27, 18], [17, 18], [17, 27], [0, 27]], "virtual_obstacles": [[[6, 7], [10, 7], [10, 16], [6, 16]]]}),
        ("enclosed", [[0, 0], [14, 0], [14, 14], [7, 17], [0, 12]], (4, 6), [[4, 4], [22, 4], [22, 22], [4, 22], [4, 12]], {"virtual_border": r(28, 28), "virtual_obstacles": [[[10, 10], [17, 8], [17, 17], [10, 17]]]}),
        ("multi_user", r(16, 13), (0, 0), [], {"users": [_user((3, 6), (3, 5), [[24, 5], [24, 17]], user_id="a"), _user((13, 6), (25, 15), [[4, 15], [4, 25]], math.pi, "b")]}),
        ("multi_user", r(15, 17), (0, 0), [], {"users": [_user((3, 8), (3, 7), [[24, 7], [14, 20]], user_id="a"), _user((8, 3), (8, 3), [[8, 24], [23, 24]], math.pi / 2, "b")]}),
        ("multi_user", [[0, 0], [21, 0], [21, 8], [13, 13], [0, 13]], (0, 0), [], {"users": [_user((3, 3), (3, 3), [[24, 12], [7, 24]], user_id="a"), _user((16, 7), (26, 22), [[8, 13], [24, 3]], math.pi, "b")]}),
        ("multi_user", r(18, 18), (0, 0), [], {"users": [_user((3, 9), (3, 6), [[24, 6]], user_id="a"), _user((9, 3), (9, 3), [[9, 24]], math.pi / 2, "b"), _user((15, 12), (25, 21), [[4, 21]], math.pi, "c")]}),
    ]
    counts, cases = {}, []
    for family, border, start, route, extras in specs:
        n = counts.get(family, 0) + 1
        counts[family] = n
        case = _case(f"ind3_{family}_{n}", "independent_holdout", 3600 + len(cases),
                     f"ind3_{family}_layout_{n}", f"ind3_{family}_route_{n}", border, start, route, **extras)
        case["scene_family"] = family
        cases.append(case)
    return deepcopy(cases)


def validate_cases(cases):
    """Check physical initial discs and every prescribed virtual swept segment."""
    ids = set()
    for case in cases:
        assert case["id"] not in ids
        ids.add(case["id"])
        cfg = case["config"]
        bp = _polygon(cfg["border_phys"], "physical border")
        bv = _polygon(cfg["border_virt"], "virtual border")
        op = tuple(_polygon(p, "physical obstacle") for p in cfg["obstacles_phys"])
        ov = tuple(_polygon(p, "virtual obstacle") for p in cfg["obstacles_virt"])
        positions = []
        for user in cfg["users"]:
            radius = cfg["user_radius"]
            pos = tuple(user["initial_user_phys"][k] for k in ("x", "y"))
            assert clearance(pos, bp, op) > radius, case["id"]
            assert all(distance(pos, other) > 2 * radius for other in positions), case["id"]
            positions.append(pos)
            prev = tuple(user["initial_user_virt"][k] for k in ("x", "y"))
            for target in user["poi"]:
                assert segment_collision(prev, target, radius, bv, ov) is None, (case["id"], prev, target)
                prev = target
    return True
