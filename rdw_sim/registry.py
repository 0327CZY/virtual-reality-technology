"""Create a fresh controller for one run and apply optional benchmark limits."""

import math

from .controllers import calculate_gains

METHODS = ("none", "s2c", "s2o", "p2r", "arc", "apf_s2t", "p2r_smooth", "p2r_risk_smooth",
           "p2r_continuous", "p2r_predictive", "adaptive_online", "cooperative")
COMMON_LIMITS = ((0.86, 1.26), (0.85, 1.24), (-1 / 7.5, 1 / 7.5))


class _Baseline:
    def __init__(self, name):
        self.name = name

    def gains(self, state):
        return calculate_gains(
            self.name, state.physical_position, state.physical_heading,
            state.physical_border, state.physical_obstacles, state.virtual_turn,
            state.others, state.options,
        )


class _BoundedController:
    def __init__(self, controller):
        self.controller = controller
        self.prepare_frame = getattr(controller, "prepare_frame", None)

    def gains(self, state):
        gains = self.controller.gains(state)
        # Leave malformed gains to the simulator's validation. A clamp must not
        # silently turn NaN, infinity or a nonpositive ratio into a valid gain.
        if (
            not isinstance(gains, (tuple, list)) or len(gains) != 3
            or any(isinstance(value, bool) or not isinstance(value, (int, float))
                   or not math.isfinite(value) for value in gains)
            or min(gains[0], gains[1]) <= 0
        ):
            return gains
        return tuple(max(low, min(high, value)) for value, (low, high) in zip(gains, COMMON_LIMITS))

    def reset(self, state, reason):
        reset = getattr(self.controller, "reset", None)
        return reset(state, reason) if reset else None

    def on_reset(self, state):
        on_reset = getattr(self.controller, "on_reset", None)
        if on_reset:
            on_reset(state)


def make_controller(name: str, *, common_limits: bool = False):
    """Return a new run-local controller. Common bounds are opt-in for comparison."""
    if name in ("none", "s2c", "s2o", "p2r"):
        controller = _Baseline(name)
    elif name == "arc":
        from .arc import ArcController

        controller = ArcController()
    elif name == "apf_s2t":
        from .apf_s2t import ApfS2TController

        controller = ApfS2TController()
    elif name in ("p2r_smooth", "p2r_risk_smooth"):
        from .smoothing import SmoothedP2RController

        controller = SmoothedP2RController(risk_aware=name == "p2r_risk_smooth")
    elif name == "p2r_continuous":
        from .continuous_curvature import ContinuousCurvatureP2RController

        controller = ContinuousCurvatureP2RController()
    elif name == "p2r_predictive":
        from .predictive_curvature import PredictiveCurvatureController

        controller = PredictiveCurvatureController()
    elif name == "cooperative":
        from .cooperative import CooperativeController

        controller = CooperativeController()
    elif name == "adaptive_online":
        from .online_selector import OnlineAdaptiveController

        controller = OnlineAdaptiveController()
    else:
        raise ValueError(f"unknown controller: {name!r}")
    return _BoundedController(controller) if common_limits else controller
