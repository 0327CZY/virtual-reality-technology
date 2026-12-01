"""Frozen, deterministic scenario matrix; split by actual layout and route family.

Seeds document the instances, rather than being the only train/test distinction.
No case generation depends on measured controller performance.
"""
from copy import deepcopy
import math


def rectangle(width, height):
    return [[0, 0], [width, 0], [width, height], [0, height]]


def _user(physical, virtual, route, angle=0, user_id="0"):
    return {"id": user_id,
            "initial_user_phys": dict(x=physical[0], y=physical[1], angle=angle),
            "initial_user_virt": dict(x=virtual[0], y=virtual[1], angle=angle),
            "poi": route}


def _case(case_id, split, seed, layout, path, border, start, route, *,
          obstacles=(), virtual_border=None, virtual_obstacles=(), users=None):
    config = {"border_phys": border, "border_virt": virtual_border or rectangle(40, 40),
              "obstacles_phys": list(obstacles), "obstacles_virt": list(virtual_obstacles),
              "users": users or [_user(start, route[0], route[1:])],
              "dt": .1, "max_steps": 2200, "blocked_steps": 100,
              "walk_speed": 1.2, "turn_speed": math.pi / 2, "user_radius": .2,
              "reset_probe_distance": .8}
    width = max(p[0] for p in border) - min(p[0] for p in border)
    height = max(p[1] for p in border) - min(p[1] for p in border)
    scene = ("multi_user" if users else "dual_enclosed" if virtual_obstacles else
             "concave" if len(border) > 4 else "obstacle" if obstacles else
             "narrow" if min(width, height) / max(width, height) < .4 else "rectangle")
    return {"id": case_id, "split": split, "seed": seed,
            "scene_family": scene, "layout_family": layout, "path_family": path, "config": config}


_CASES = [
    _case("dev_rectangle_straight", "development", 1101, "dev_square_10", "dev_axis_outback",
          rectangle(10, 10), (2, 5), [[2, 5], [25, 5], [5, 5]]),
    _case("dev_rectangle_corners", "development", 1102, "dev_rectangle_12x9", "dev_three_sides",
          rectangle(12, 9), (3, 3), [[3, 3], [17, 3], [17, 16], [4, 16]]),
    _case("dev_narrow_zigzag", "development", 1103, "dev_corridor_5x18", "dev_zigzag",
          rectangle(5, 18), (2.5, 3), [[3, 3], [13, 3], [13, 12], [23, 12]]),
    _case("dev_obstacle_loop", "development", 1104, "dev_central_bar", "dev_rectangle_loop",
          rectangle(12, 12), (2, 3), [[2, 3], [18, 3], [18, 18], [2, 18], [2, 3]],
          obstacles=[[[5, 3], [7, 3], [7, 9], [5, 9]]]),
    _case("dev_enclosed", "development", 1105, "dev_dual_square", "dev_inner_u",
          rectangle(10, 10), (2, 2), [[2, 2], [13, 2], [13, 13], [2, 13]],
          virtual_border=rectangle(15, 15),
          virtual_obstacles=[[[6, 6], [9, 6], [9, 9], [6, 9]]]),
    _case("dev_head_on", "development", 1106, "dev_two_square", "dev_two_headon",
          rectangle(12, 12), (0, 0), [], users=[
              _user((3, 6), (3, 6), [[18, 6]], user_id="a"),
              _user((9, 6), (18, 10), [[3, 10]], math.pi, "b")]),
    _case("test_skew_long", "holdout", 2201, "test_rectangle_14x8", "test_oblique_return",
          rectangle(14, 8), (3, 2), [[3, 3], [25, 12], [6, 20]]),
    _case("test_narrow_hairpin", "holdout", 2202, "test_corridor_4x22", "test_hairpins",
          rectangle(4, 22), (2, 4), [[3, 3], [3, 18], [6, 18], [6, 3], [9, 3]]),
    _case("test_concave_l", "holdout", 2203, "test_l_room", "test_diagonal_triangle",
          [[0, 0], [14, 0], [14, 5], [6, 5], [6, 14], [0, 14]], (3, 3),
          [[3, 3], [20, 8], [7, 22], [3, 3]]),
    _case("test_two_obstacles", "holdout", 2204, "test_staggered_blocks", "test_staircase",
          rectangle(15, 13), (2, 2), [[2, 2], [17, 2], [17, 8], [25, 8], [25, 20]],
          obstacles=[[[5, 2], [7, 2], [7, 7], [5, 7]],
                     [[9, 7], [12, 7], [12, 10], [9, 10]]]),
    _case("test_enclosed_offset", "holdout", 2205, "test_dual_offset_rect", "test_virtual_obstacle_detour",
          rectangle(11, 8), (2, 2), [[2, 2], [16, 2], [16, 11], [3, 11], [3, 5]],
          virtual_border=rectangle(18, 14),
          virtual_obstacles=[[[7, 5], [11, 5], [11, 9], [7, 9]]]),
    _case("test_crossing", "holdout", 2206, "test_crossing_14x14", "test_orthogonal_crossing",
          rectangle(14, 14), (0, 0), [], users=[
              _user((3, 7), (3, 7), [[22, 7]], user_id="a"),
              _user((7, 3), (7, 3), [[7, 22]], math.pi / 2, "b")]),
    _case("test_offset_headon", "holdout", 2207, "test_two_corridor", "test_offset_opposed",
          rectangle(18, 5), (0, 0), [], users=[
              _user((3, 2.3), (3, 5), [[25, 5], [25, 12]], user_id="a"),
              _user((15, 2.7), (27, 15), [[5, 15], [5, 22]], math.pi, "b")]),
    _case("test_large_turns", "holdout", 2208, "test_rectangle_9x16", "test_alternating_diagonals",
          rectangle(9, 16), (4, 4), [[4, 4], [19, 19], [4, 25], [25, 7]])]


def benchmark_cases(quick=False):
    """Return isolated configs; quick runs a fixed subset of complete routes.

    Quick is a frozen smaller matrix (3 development, 4 holdout), not a truncated
    timeout or a metric-dependent subset. Its results must be labelled quick.
    """
    cases = deepcopy(_CASES)
    if quick:
        ids = {"dev_rectangle_straight", "dev_obstacle_loop", "dev_head_on",
               "test_narrow_hairpin", "test_concave_l", "test_enclosed_offset", "test_crossing"}
        cases = [case for case in cases if case["id"] in ids]
    return cases
