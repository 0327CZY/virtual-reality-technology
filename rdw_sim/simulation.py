"""Fixed-step, synchronous RDW simulator using metres, radians, and seconds.

The virtual walker follows straight POI segments, turning in place first. A
controller returns (virtual/physical translation gain, virtual/physical rotation
gain, signed physical curvature in rad/m). Positive turns are counterclockwise.

The shared Reset is deliberately a simulation baseline, not a perceptual Reset
technique from a paper: reject the complete colliding step, preserve virtual
progress, and instantly face a deterministic direction with free physical space.
Its instantaneous physical turn consumes one simulation frame. Discs have no
rotation footprint. There is no automatic virtual path planner.
"""

import math
from collections.abc import Mapping, Sequence
from dataclasses import replace

from .control_api import ControlState
from .geometry import (EPS, distance, edges, moving_disc_collision,
                       point_segment_distance, segment_collision, segments_intersect, wrap_angle)


def _number(value, label, *, minimum=None, positive=False):
    try:
        finite = math.isfinite(value)
    except (TypeError, OverflowError):
        finite = False
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not finite:
        raise ValueError(f"{label} must be a finite number")
    value = float(value)
    if (minimum is not None and value < minimum) or (positive and value <= 0):
        raise ValueError(f"{label} must be {'positive' if positive else 'at least ' + str(minimum)}")
    return value


def _point(value, label):
    if isinstance(value, Mapping):
        try:
            return _number(value["x"], label + ".x"), _number(value["y"], label + ".y")
        except KeyError as exc:
            raise ValueError(f"{label} requires x and y") from exc
    if isinstance(value, Sequence) and not isinstance(value, (str, bytes)) and len(value) == 2:
        return _number(value[0], label + ".x"), _number(value[1], label + ".y")
    raise ValueError(f"{label} must be an x/y point")


def _polygon(value, label):
    if not isinstance(value, (list, tuple)):
        raise ValueError(f"{label} must be a polygon")
    result = tuple(_point(p, f"{label}[{i}]") for i, p in enumerate(value))
    if len(result) > 1 and result[0] == result[-1]:
        result = result[:-1]
    if len(result) < 3 or len(set(result)) != len(result):
        raise ValueError(f"{label} requires at least three distinct vertices")
    twice_area = sum(a[0] * b[1] - b[0] * a[1] for a, b in edges(result))
    if not math.isfinite(twice_area) or abs(twice_area) <= EPS:
        raise ValueError(f"{label} has zero area")
    edge_list = list(edges(result))
    for i, (a, b) in enumerate(edge_list):
        for j in range(i + 1, len(edge_list)):
            if j == i + 1 or (i == 0 and j == len(edge_list) - 1):
                continue
            if segments_intersect(a, b, *edge_list[j]):
                raise ValueError(f"{label} must be a simple polygon")
    return result


def _obstacles(value, label):
    if not isinstance(value, (list, tuple)):
        raise ValueError(f"{label} must be an array of polygons")
    return tuple(_polygon(p, f"{label}[{i}]") for i, p in enumerate(value))


def _pose(value, label):
    if not isinstance(value, Mapping):
        raise ValueError(f"{label} requires x, y and angle")
    return _point(value, label), wrap_angle(_number(value.get("angle", 0), label + ".angle"))


def _integer(value, label, minimum=1):
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise ValueError(f"{label} must be an integer >= {minimum}")
    return value


def _snapshot(frame, pos, angle):
    return {"frame": frame, "x": pos[0], "y": pos[1], "angle": angle}


def _skip_arrived(user):
    while user["waypoint"] < len(user["poi"]) and distance(user["vp"], user["poi"][user["waypoint"]]) <= EPS:
        user["waypoint"] += 1


def _arc(position, heading, length, curvature):
    turn = length * curvature
    if not math.isfinite(length) or not math.isfinite(turn):
        raise ValueError("controller gain produces a non-finite physical motion")
    if length > 250 or abs(turn) > 250:
        raise ValueError("controller gain produces a physical motion beyond the integration limit")
    count = max(1, math.ceil(length / .025), math.ceil(abs(turn) / .025))
    path = [position]
    for i in range(1, count + 1):
        d = length * i / count
        if abs(curvature) < 1e-10:
            point = position[0] + d * math.cos(heading), position[1] + d * math.sin(heading)
        else:
            half = curvature * d / 2
            chord = d * (math.sin(half) / half if half else 1)
            point = position[0] + chord * math.cos(heading + half), position[1] + chord * math.sin(heading + half)
        path.append(point)
    # Arc-to-chord sagitta is bounded by length_segment * angle_segment / 8.
    return path, wrap_angle(heading + turn), length / count * abs(turn) / count / 8


def _control_state(user, users, border, obstacles, virtual_border, virtual_obstacles, opts, dt):
    target = user["poi"][user["waypoint"]]
    delta = target[0] - user["vp"][0], target[1] - user["vp"][1]
    error = wrap_angle(math.atan2(delta[1], delta[0]) - user["va"])
    virtual_turn = math.copysign(min(abs(error), user["turn_speed"] * dt), error) if abs(error) > EPS else 0.0
    virtual_distance = 0.0 if abs(error) > EPS else min(user["walk_speed"] * dt, distance(user["vp"], target))
    others = tuple((u["pp"][0], u["pp"][1], u["radius"]) for u in users if u is not user)
    return ControlState(user["pp"], user["pa"], border, obstacles,
                        user["vp"], user["va"], virtual_border, virtual_obstacles,
                        virtual_turn, virtual_distance, others, user["id"], user["radius"], dt, dict(opts))


def _proposal(user, controller, state, legacy_options):
    candidate = {key: user[key] for key in ("pp", "pa", "vp", "va", "waypoint", "vd", "pd")}
    target = user["poi"][user["waypoint"]]
    delta = target[0] - user["vp"][0], target[1] - user["vp"][1]
    error = wrap_angle(math.atan2(delta[1], delta[0]) - user["va"])
    virtual_turn = state.virtual_turn
    try:
        if callable(getattr(controller, "gains", None)):
            gains = controller.gains(state)
        else:
            gains = controller(user["pp"], user["pa"], state.physical_border,
                               state.physical_obstacles, virtual_turn, state.others, legacy_options)
        if not isinstance(gains, (list, tuple)) or len(gains) != 3:
            raise ValueError("controller must return three gains")
        gt = _number(gains[0], "translation gain", positive=True)
        gr = _number(gains[1], "rotation gain", positive=True)
        curvature = _number(gains[2], "curvature gain")
    except (TypeError, OverflowError) as exc:
        raise ValueError(f"invalid controller gain: {exc}") from exc
    vd = pd = 0.0
    path = [user["pp"], user["pp"]]
    sagitta = 0.0
    mode = "turn" if abs(error) > EPS else "walk"
    if mode == "turn":
        candidate["va"] = wrap_angle(user["va"] + virtual_turn)
        physical_turn = virtual_turn / gr
        if not math.isfinite(physical_turn):
            raise ValueError("rotation gain produces a non-finite physical turn")
        candidate["pa"] = wrap_angle(user["pa"] + physical_turn)
    else:
        vd = state.virtual_distance
        pd = vd / gt
        path, candidate["pa"], sagitta = _arc(user["pp"], user["pa"], pd, curvature)
        candidate["pp"] = path[-1]
        if vd + EPS >= distance(user["vp"], target):
            candidate["vp"] = target
            candidate["waypoint"] += 1
        else:
            candidate["vp"] = (user["vp"][0] + vd * math.cos(user["va"]),
                               user["vp"][1] + vd * math.sin(user["va"]))
        candidate["vd"] += vd
        candidate["pd"] += pd
        physical_turn = pd * curvature
    gain = {"mode": mode, "translation_gain": gt, "rotation_gain": gr,
            "curvature": curvature, "virtual_turn": virtual_turn,
            "physical_turn": physical_turn, "virtual_distance": vd, "physical_distance": pd}
    return candidate, path, sagitta, gain


def _reset_heading(user, users, border, obstacles, probe):
    """Maximize visible free distance; tie-break towards the previous back side.

    The back-side preference makes head-on symmetric meetings separate. Sampling
    is deterministic; reset headings are shared across all controllers.
    """
    best = None
    for index in range(72):
        angle = wrap_angle(user["pa"] + math.pi + index * math.tau / 72)
        safe_distance = 0.0
        for step in range(1, 21):
            d = probe * step / 20
            point = user["pp"][0] + d * math.cos(angle), user["pp"][1] + d * math.sin(angle)
            if segment_collision(user["pp"], point, user["radius"], border, obstacles):
                break
            if any(point_segment_distance(other["pp"], user["pp"], point) <= user["radius"] + other["radius"] + EPS
                   for other in users if other is not user):
                break
            safe_distance = d
        # A stable tie-break keeps the chosen reversal rather than chasing noise.
        score = (round(safe_distance, 9), -index)
        if best is None or score > best[0]:
            best = score, angle
    return best[1], best[0][0] > EPS


def _choose_reset(user, users, controller, state, reason, border, obstacles, probe, native_reset, gain):
    """Check the rejected step at the proposed heading before using native Reset."""
    reset = getattr(controller, "reset", None)
    if native_reset and user["streak"] == 0 and callable(reset):
        heading = reset(state, reason)
        try:
            heading = wrap_angle(_number(heading, "native reset heading"))
        except ValueError:
            heading = None
        if heading is not None:
            # Reuse the rejected step's distance and curvature as an estimate.
            # Re-evaluating gains here would mutate a stateful controller twice.
            # If the new heading produces another rejection, the next reset
            # uses the common policy rather than repeating the native choice.
            length = max(probe / 20, gain["physical_distance"])
            curvature = gain["curvature"] if gain["mode"] == "walk" else 0.0
            path, _, sagitta = _arc(user["pp"], heading, length, curvature)
            radius = user["radius"] + sagitta
            others = tuple(other for other in users if other is not user)
            if all(not segment_collision(a, b, radius, border, obstacles)
                   and all(point_segment_distance(other["pp"], a, b) > radius + other["radius"] + EPS
                           for other in others)
                   for a, b in zip(path, path[1:])):
                return heading, True, True
    heading, can_move = _reset_heading(user, users, border, obstacles, probe)
    return heading, can_move, False


def run_scenario(config: dict, controller, *, options: dict | None = None,
                 native_reset: bool = False, record_trace: bool = True) -> dict:
    """Run one scenario. Invalid inputs/routes/gains raise ``ValueError``.

    ``options`` overrides config for dt (or step), max_steps, blocked_steps,
    user_radius and reset_probe_distance, and is passed to the controller along
    with config's ``controller_options``. Results include all frames, applied
    gains, discarded proposals, reset events and per-user route progress.
    A controller may instead implement ``gains(ControlState)``. With
    ``native_reset=True``, its optional ``reset(state, reason)`` supplies an
    absolute physical heading, validated against a swept static-scene probe;
    invalid/unsafe/absent choices fall back to the unchanged common Reset.
    Reset events record whether the native choice was adopted. Optional
    ``on_reset(state)`` runs after all reset choices and frame commits, including
    common resets, with the pre-frame observation and chosen physical heading.
    ``record_trace=False`` returns empty trajectories; gains/events/progress are
    retained for benchmark metrics, including rejected proposals and modes.
    """
    if not isinstance(config, Mapping) or not (callable(controller) or callable(getattr(controller, "gains", None))):
        raise ValueError("config must be a mapping and controller must be callable or implement gains(state)")
    if options is not None and not isinstance(options, Mapping):
        raise ValueError("options must be a mapping")
    settings = dict(config)
    settings.update(options or {})
    if options and ("dt" in options or "step" in options):
        dt_value = options.get("dt", options.get("step"))
    else:
        dt_value = config.get("dt", config.get("step", .05))
    dt = _number(dt_value, "dt", positive=True)
    max_steps = _integer(settings.get("max_steps", 20000), "max_steps", 0)
    blocked_steps = _integer(settings.get("blocked_steps", 200), "blocked_steps")
    default_radius = _number(settings.get("user_radius", .2), "user_radius", positive=True)
    probe = _number(settings.get("reset_probe_distance", .5), "reset_probe_distance", positive=True)
    try:
        border = _polygon(config["border_phys"], "border_phys")
        virtual_border = _polygon(config["border_virt"], "border_virt")
    except KeyError as exc:
        raise ValueError(f"missing required field: {exc.args[0]}") from exc
    obstacles = _obstacles(config.get("obstacles_phys", []), "obstacles_phys")
    virtual_obstacles = _obstacles(config.get("obstacles_virt", []), "obstacles_virt")
    raw_users = config.get("users", [config])
    if not isinstance(raw_users, list) or not raw_users:
        raise ValueError("users must be a nonempty array")
    users = []
    for index, raw in enumerate(raw_users):
        if not isinstance(raw, Mapping):
            raise ValueError(f"users[{index}] must be a mapping")
        try:
            pp, pa = _pose(raw["initial_user_phys"], f"users[{index}].initial_user_phys")
            vp, va = _pose(raw["initial_user_virt"], f"users[{index}].initial_user_virt")
        except KeyError as exc:
            raise ValueError(f"users[{index}] missing required field: {exc.args[0]}") from exc
        radius = _number(raw.get("user_radius", default_radius), "user_radius", positive=True)
        if segment_collision(pp, pp, radius, border, obstacles):
            raise ValueError(f"users[{index}] has an invalid physical start or insufficient radius clearance")
        if segment_collision(vp, vp, 0, virtual_border, virtual_obstacles):
            raise ValueError(f"users[{index}] has an invalid virtual start")
        raw_poi = raw.get("poi", config.get("poi", []))
        if not isinstance(raw_poi, list):
            raise ValueError(f"users[{index}].poi must be an array")
        poi = [_point(p, f"users[{index}].poi[{j}]") for j, p in enumerate(raw_poi)]
        previous, route_length = vp, 0.0
        for waypoint in poi:
            if segment_collision(previous, waypoint, 0, virtual_border, virtual_obstacles):
                raise ValueError(f"users[{index}] virtual route crosses a boundary or obstacle; supply traversable POI segments")
            route_length += distance(previous, waypoint)
            if not math.isfinite(route_length):
                raise ValueError(f"users[{index}] virtual route length must be finite")
            previous = waypoint
        user_id = raw.get("id", str(index))
        if not isinstance(user_id, (str, int)) or isinstance(user_id, bool):
            raise ValueError("user id must be a string or integer")
        if any(u["id"] == user_id for u in users):
            raise ValueError("user ids must be unique")
        user = {"id": user_id, "pp": pp, "pa": pa, "vp": vp, "va": va,
                "poi": poi, "radius": radius, "waypoint": 0, "vd": 0.0, "pd": 0.0,
                "walk_speed": _number(raw.get("walk_speed", config.get("walk_speed", 1.2)), "walk_speed", minimum=0),
                "turn_speed": _number(raw.get("turn_speed", config.get("turn_speed", math.pi / 2)), "turn_speed", minimum=0),
                "physical_trajectory": [_snapshot(0, pp, pa)] if record_trace else [],
                "virtual_trajectory": [_snapshot(0, vp, va)] if record_trace else [], "gains": [], "resets": [],
                "streak": 0, "latched": False, "release_distance": 0.0,
                "route_length": route_length}
        _skip_arrived(user)
        users.append(user)
    for i, user in enumerate(users):
        for other in users[i + 1:]:
            if distance(user["pp"], other["pp"]) <= user["radius"] + other["radius"] + EPS:
                raise ValueError("physical user starts overlap or touch")
    controller_options = config.get("controller_options", {})
    if not isinstance(controller_options, Mapping):
        raise ValueError("controller_options must be a mapping")
    controller_options = dict(controller_options)
    controller_options.update(options or {})
    events, steps, status = [], 0, "timeout"
    for frame in range(1, max_steps + 1):
        if all(u["waypoint"] == len(u["poi"]) for u in users):
            status = "completed"
            break
        proposals, reasons = [], {}
        states = {
            i: _control_state(u, users, border, obstacles, virtual_border,
                              virtual_obstacles, controller_options, dt)
            for i, u in enumerate(users) if u["waypoint"] < len(u["poi"])
        }
        # A joint controller observes everyone before any motion is committed.
        prepare = getattr(controller, "prepare_frame", None)
        if callable(prepare):
            parked = tuple((*u["pp"], u["radius"]) for i, u in enumerate(users) if i not in states)
            prepare(tuple(states.values()), parked)
        for i, user in enumerate(users):
            if user["waypoint"] == len(user["poi"]):
                proposals.append((None, [user["pp"], user["pp"]], 0, None))
                continue
            state = states[i]
            proposal = _proposal(user, controller, state, controller_options)
            proposals.append(proposal)
            _, path, sagitta, _ = proposal
            for a, b in zip(path, path[1:]):
                reason = segment_collision(a, b, user["radius"] + sagitta, border, obstacles)
                if reason:
                    reasons[i] = (reason, None)
                    break
        # This baseline conservatively rejects a whole frame, not individual
        # time-of-impact intervals. Freeze the rejected set for each pass, find
        # every conflict, then roll back the batch. A newly stationary person
        # can block another person in the next pass. The set only grows, so this
        # terminates and does not depend on the iteration order of users.
        changed = True
        while changed:
            rejected = frozenset(reasons)
            new_reasons = {}
            for i, user in enumerate(users):
                for j in range(i + 1, len(users)):
                    other = users[j]
                    path_a = [user["pp"], user["pp"]] if i in rejected else proposals[i][1]
                    path_b = [other["pp"], other["pp"]] if j in rejected else proposals[j][1]
                    tolerance_a = 0 if i in rejected else proposals[i][2]
                    tolerance_b = 0 if j in rejected else proposals[j][2]
                    if moving_disc_collision(path_a, path_b, user["radius"] + other["radius"] + tolerance_a + tolerance_b):
                        for k, blocker in ((i, j), (j, i)):
                            if proposals[k][0] is not None and k not in rejected:
                                blocker_id = users[blocker]["id"]
                                previous = new_reasons.get(k)
                                if previous is None or repr(blocker_id) < repr(previous[1]):
                                    new_reasons[k] = ("user", blocker_id)
            reasons.update(new_reasons)
            changed = bool(new_reasons)
        # Decide every reset from the same pre-frame snapshot, then commit.
        reset_headings = {i: _choose_reset(users[i], users, controller, states[i], reasons[i][0],
                                          border, obstacles, probe, native_reset, proposals[i][3])
                          for i in reasons}
        for i, user in enumerate(users):
            candidate, _, _, gain = proposals[i]
            if gain is not None:
                gain = dict(gain, frame=frame, user=user["id"], applied=i not in reasons)
                user["gains"].append(gain)
            if i in reasons:
                user["streak"] += 1
                reason, blocker = reasons[i]
                new_heading, can_move, used_native = reset_headings[i]
                if not user["latched"]:
                    event = {"tag": "reset", "reason": reason, "frame": frame, "user": user["id"],
                             "x": user["pp"][0], "y": user["pp"][1],
                             "angle_before": user["pa"], "angle_after": new_heading,
                             "native_reset": used_native}
                    if blocker is not None:
                        event["other_user"] = blocker
                    user["resets"].append(event)
                    events.append(event)
                user["pa"] = new_heading
                user["latched"] = True
                user["release_distance"] = 0.0
                if not can_move or user["streak"] >= blocked_steps:
                    status = "blocked"
            elif candidate is not None:
                user.update(candidate)
                _skip_arrived(user)
                if gain["physical_distance"] > EPS:
                    user["streak"] = 0
                    user["release_distance"] += gain["physical_distance"]
                    if user["release_distance"] >= max(.05, user["radius"]):
                        user["latched"] = False
            if record_trace:
                user["physical_trajectory"].append(_snapshot(frame, user["pp"], user["pa"]))
                user["virtual_trajectory"].append(_snapshot(frame, user["vp"], user["va"]))
        on_reset = getattr(controller, "on_reset", None)
        if callable(on_reset):
            for i in reasons:
                on_reset(replace(states[i], physical_heading=reset_headings[i][0]))
        steps = frame
        if status == "blocked":
            break
    if all(u["waypoint"] == len(u["poi"]) for u in users):
        status = "completed"
    result_users = []
    for user in users:
        result_users.append({"id": user["id"], "radius": user["radius"],
                             "physical_trajectory": user["physical_trajectory"],
                             "virtual_trajectory": user["virtual_trajectory"],
                             "gains": user["gains"], "resets": user["resets"],
                             "progress": {"completed_waypoints": user["waypoint"],
                                          "total_waypoints": len(user["poi"]),
                                          "virtual_distance": user["vd"], "physical_distance": user["pd"],
                                          "route_length": user["route_length"],
                                          "fraction": (1.0 if user["waypoint"] == len(user["poi"]) else
                                                       min(1, user["vd"] / user["route_length"]) if user["route_length"] else 1.0),
                                          "completed": user["waypoint"] == len(user["poi"])}})
    result = {"status": status, "steps": steps, "dt": dt, "simulated_time": steps * dt,
              "users": result_users, "events": events,
              "assumptions": ["instantaneous common Reset; rejected motion consumes one frame",
                              "physical disc sweep; synchronous users; virtual point follows supplied POI segments"]}
    if len(result_users) == 1:
        for key in ("physical_trajectory", "virtual_trajectory", "gains", "resets", "progress"):
            result[key] = result_users[0][key]
    return result
