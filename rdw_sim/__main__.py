"""Run one scenario and emit trajectories, gains, and reset events as JSON."""

import argparse
import json
from pathlib import Path

from .registry import METHODS, make_controller
from .simulation import run_scenario


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", type=Path, help="path to the scenario JSON")
    parser.add_argument(
        "--controller", choices=(*METHODS, "adaptive", "adaptive_probe", "adaptive_context"), default="none"
    )
    parser.add_argument(
        "--selector-model", type=Path,
        help="frozen model JSON (required for adaptive, optional for adaptive_context)",
    )
    parser.add_argument(
        "--probe-settings", type=Path,
        help="frozen bounded-prefix settings JSON (optional for adaptive_probe)",
    )
    parser.add_argument(
        "--native-reset", action="store_true",
        help="try the controller's paper-based Reset before the common Reset",
    )
    parser.add_argument("--output", type=Path, help="write JSON to this file instead of stdout")
    args = parser.parse_args()

    try:
        config = json.loads(args.scenario.read_text(encoding="utf-8-sig"))
        if not isinstance(config, dict):
            raise ValueError("the scenario must be a JSON object")
        method = args.controller
        selection = None
        if args.probe_settings is not None and method != "adaptive_probe":
            raise ValueError("--probe-settings is only used with --controller adaptive_probe")
        if method == "adaptive_probe":
            if args.selector_model is not None:
                raise ValueError("--selector-model requires adaptive or adaptive_context")
            from .predictive_selector import PredictiveSelector

            settings = (None if args.probe_settings is None else
                        json.loads(args.probe_settings.read_text(encoding="utf-8-sig")))
            selection = PredictiveSelector(settings).explain(config, native_reset=args.native_reset)
            method = selection["method"]
        elif method == "adaptive_context":
            from .contextual_policy import ContextualPolicy

            model = ContextualPolicy.load(args.selector_model) if args.selector_model else ContextualPolicy.load()
            selection = model.explain(config)
            method = selection["method"]
        elif method == "adaptive":
            if args.selector_model is None:
                raise ValueError("adaptive requires --selector-model")
            from .adaptive import SelectionModel

            model = SelectionModel.from_dict(json.loads(args.selector_model.read_text(encoding="utf-8-sig")))
            selection = model.explain(config)
            method = selection["method"]
        elif args.selector_model is not None:
            raise ValueError("--selector-model requires adaptive or adaptive_context")
        controller = make_controller(method, common_limits=selection is not None)
        options = None
        if args.controller in ("adaptive_probe", "adaptive_context", "adaptive_online", "cooperative"):
            from .benchmark import COMMON_LIMITS

            options = COMMON_LIMITS
        result = run_scenario(config, controller, options=options, native_reset=args.native_reset)
        result["controller"] = method
        if selection is not None:
            result["selection"] = selection
        if args.controller == "adaptive_online":
            result["selection"] = controller.diagnostics()
        if args.controller == "cooperative":
            result["coordination"] = controller.diagnostics()
        result["requested_reset_policy"] = "native" if args.native_reset else "common"
        output = json.dumps(result, ensure_ascii=True, allow_nan=False, separators=(",", ":"))
        if args.output is None:
            print(output)
        else:
            args.output.write_text(output + "\n", encoding="utf-8")
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))

    return 0 if result["status"] == "completed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
