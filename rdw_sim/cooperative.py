"""Centralized receding-horizon RDW. All distances in metres, times in seconds.

Project extension of the existing P2R and short-arc predictors. The joint
cost compares simultaneous motions, including between sampled endpoints.
"""
from dataclasses import dataclass

from .controllers import calculate_gains
from .geometry import point_segment_distance, segment_collision
from .online_selector import _bounded, _point_on_arc

HORIZON = 3.0
SAMPLES = 8
BEAM = 32
K = 1 / 7.5


@dataclass(frozen=True)
class Plan:
    gains: tuple
    points: tuple
    radius: float
    cost: float


def pair_cost(a, b):
    """Synchronous relative segment versus the combined disc at the origin."""
    last = None
    penalty = 0.
    for i, (p, q) in enumerate(zip(a.points, b.points)):
        relative = (p[0]-q[0], p[1]-q[1])
        if last is not None:
            gap = point_segment_distance((0., 0.), last, relative) - a.radius - b.radius
            if gap <= 0:
                return 100 + 10 * (SAMPLES-i)
            penalty = max(penalty, 4 * max(0., .45-gap)**2)
        last = relative
    return penalty


def candidates(state, base, previous, parked):
    gt, gr, k = base
    choices = [base]
    if state.virtual_distance > 0:
        choices.extend((speed, gr, turn) for speed in (gt, .86, 1.26) for turn in (-K, 0., K))
    plans = []
    for gains in dict.fromkeys(choices):
        speed, _, turn = gains
        ds = state.virtual_distance / state.dt / speed * HORIZON / SAMPLES
        points = tuple(_point_on_arc(state.physical_position, state.physical_heading,
                                     ds*i, turn) for i in range(SAMPLES+1))
        # Enlarge the disc by an upper bound on arc-to-chord deviation.
        radius = state.radius + ds*ds*abs(turn)/8
        cost = .06*abs(turn-k)/K + .4*abs(speed-gt)
        if previous:
            cost += .04*abs(turn-previous[2])/K + .2*abs(speed-previous[0])
        for i, (a, b) in enumerate(zip(points, points[1:])):
            if segment_collision(a, b, radius, state.physical_border, state.physical_obstacles):
                cost += 100 + 10*(SAMPLES-1-i)
                break
        plan = Plan(gains, points, radius, cost)
        cost += sum(pair_cost(plan, disc) for disc in parked)
        plans.append(Plan(gains, points, radius, cost))
    return plans


def joint_choice(groups):
    """Exact for two users. Keep the 32 cheapest partial assignments thereafter."""
    beam = [(0., ())]
    for i, plans in enumerate(groups):
        costs = [[[pair_cost(a, b) for b in plans] for a in prior] for prior in groups[:i]]
        expanded = []
        for score, prefix in beam:
            for j, plan in enumerate(plans):
                interactions = sum(costs[m][v][j] for m, v in enumerate(prefix))
                expanded.append((score + plan.cost + interactions, prefix + (j,)))
        beam = sorted(expanded)[:BEAM]
    return beam[0][1]


class CooperativeController:
    def __init__(self, *, joint=True):
        self.joint = joint  # False is the matched independent-planning ablation.
        self.chosen = {}
        self.signature = None
        self.elapsed = 0.
        self.decisions = self.interventions = 0

    def prepare_frame(self, active, parked):
        states = sorted(active, key=lambda s: repr(s.user_id))
        signature = tuple((s.user_id, s.virtual_distance > 0) for s in states)
        self.elapsed += states[0].dt
        if signature == self.signature and self.elapsed < .3-1e-9:
            return
        self.signature, self.elapsed = signature, 0.
        stationary = [Plan((), ((x, y),)*(SAMPLES+1), r, 0.) for x, y, r in sorted(parked)]
        groups = []
        for s in states:
            base = _bounded(calculate_gains("p2r", s.physical_position, s.physical_heading,
                                           s.physical_border, s.physical_obstacles,
                                           s.virtual_turn, sorted(s.others), s.options))
            if len(states) == 1 and not parked:
                self.chosen = {s.user_id: base}
                self.signature = None  # Single-user P2R updates every frame.
                return
            groups.append(candidates(s, base, self.chosen.get(s.user_id), stationary))
        independent = tuple(min(range(len(g)), key=lambda j: g[j].cost) for g in groups)
        selected = joint_choice(groups) if self.joint else independent
        self.decisions += 1
        self.interventions += int(selected != independent)
        self.chosen = {s.user_id: g[j].gains for s, g, j in zip(states, groups, selected)}

    def gains(self, state):
        return self.chosen[state.user_id]

    def on_reset(self, state):
        self.signature = None
        self.chosen.pop(state.user_id, None)

    def diagnostics(self):
        return dict(planning_rounds=self.decisions, joint_changes=self.interventions,
                    horizon_seconds=HORIZON, beam_width=BEAM)
