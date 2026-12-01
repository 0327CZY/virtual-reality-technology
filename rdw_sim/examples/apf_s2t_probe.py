"""Reproducible APF-S2T geometry/timing probe (not a paper outcome replication).

Run from the repository root:
    python -m rdw_sim.examples.apf_s2t_probe --frames 60

Prints JSON to stdout. Six physical/virtual pose sequences retain the paper's
0.1m grid; no time limit, sample cropping, or target locking changes the method.
This probes computational feasibility, not closed-loop reset performance.
OPG counts use Xu et al. (2022), section 4.1: delta=.5m and 12 orientations.
The OPG pair-count probe is exact geometry/discretization only; it DOES NOT
implement or time their S-turn transfer algorithm and is not an OPG reproduction.
"""
import argparse
import json
import math
import platform
import time

from rdw_sim.apf_s2t import ApfS2TController
from rdw_sim.geometry import clearance


def rectangle(width, height):
    return ((0., 0.), (width, 0.), (width, height), (0., height))


def cases():
    room = rectangle(10., 10.)
    base = dict(physical_position=(2., 5.), physical_heading=0., physical_border=room,
                physical_obstacles=(), virtual_position=(2., 5.), virtual_heading=0.,
                virtual_border=rectangle(20., 20.), virtual_obstacles=(),
                virtual_turn=0., virtual_distance=.1, radius=.2, others=(),
                options={}, dt=.1, user_id=0)
    return {
        "open_10m": dict(base),
        "corridor": dict(base, physical_position=(2., 1.5),
                         physical_border=rectangle(12., 3.), virtual_position=(2., 3.),
                         virtual_border=rectangle(24., 6.)),
        "physical_obstacle": dict(base, physical_obstacles=(
            ((4., 3.), (6., 3.), (6., 7.), (4., 7.)),)),
        "concave_border": dict(base, physical_position=(2., 2.),
            physical_heading=math.pi / 2, physical_border=(
                (0., 0.), (12., 0.), (12., 4.), (4., 4.), (4., 12.), (0., 12.))),
        "virtual_occlusion": dict(base, virtual_border=room, virtual_obstacles=(
            ((4., 3.), (4.1, 3.), (4.1, 7.), (4., 7.)),)),
        "open_20m": dict(base, physical_position=(4., 10.), physical_border=rectangle(20., 20.),
                        virtual_position=(4., 10.), virtual_border=rectangle(40., 40.)),
    }


def opg_discretization_probe():
    """Exact counts before/after excluding boundary poses, with measured enumeration."""
    results = []
    for size in (4., 10., 20.):
        start = time.perf_counter()
        side_points = int(size / .5) + 1
        border = rectangle(size, size)
        positions = [(ix * .5, iy * .5) for ix in range(side_points) for iy in range(side_points)
                     if clearance((ix * .5, iy * .5), border, ()) > .2]
        poses = len(positions) * 12
        results.append(dict(side_m=size, spacing_m=.5, orientations=12,
                            grid_pose_count_including_boundary=side_points ** 2 * 12,
                            free_positions_radius_02=len(positions), free_pose_count=poses,
                            ordered_pose_pairs=poses * poses,
                            boolean_matrix_min_bytes=(poses * poses + 7) // 8,
                            byte_matrix_bytes=poses * poses,
                            enumeration_seconds=time.perf_counter() - start))
    return results


def run(frames=60, rays=72):
    result = dict(python=platform.python_version(), frames_per_case=frames,
                  apf_spacing_m=.1, apf_ray_count=rays,
                  opg_discretization=opg_discretization_probe(), apf_s2t_cases=[])
    for name, s in cases().items():
        s["options"] = {"apf_ray_count": rays}
        controller = ApfS2TController()
        start = time.perf_counter()
        first_gains = controller.gains(s)
        cold_seconds = time.perf_counter() - start
        targets, tests = set(), []
        origin = s["physical_position"]
        start = time.perf_counter()
        for frame in range(frames):
            offset = .002 * frame
            s["physical_position"] = (origin[0] + offset * math.cos(s["physical_heading"]),
                                       origin[1] + offset * math.sin(s["physical_heading"]))
            controller.gains(s)
            targets.add(controller.last_target)
            tests.append(controller.last_candidates_tested)
        online_seconds = time.perf_counter() - start
        result["apf_s2t_cases"].append(dict(
            case=name, samples=controller.sample_count, cold_seconds=cold_seconds,
            precompute_seconds=controller.precompute_seconds,
            online_total_seconds=online_seconds, online_ms_per_call=1000 * online_seconds / frames,
            max_ranked_candidates_tested=max(tests), distinct_targets=len(targets),
            first_gains=first_gains, last_target=controller.last_target,
            reset_heading=controller.reset(s, "boundary")))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=int, default=60)
    parser.add_argument("--rays", type=int, default=72)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error("--frames must be >= 1")
    print(json.dumps(run(args.frames, args.rays), indent=2))
