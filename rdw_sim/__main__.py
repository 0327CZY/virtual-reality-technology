"""Run one scenario and emit trajectories, gains, and reset events as JSON."""

import argparse
import json
from functools import partial
from pathlib import Path

from .controllers import calculate_gains
from .simulation import run_scenario


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", type=Path, help="path to the scenario JSON")
    parser.add_argument(
        "--controller", choices=("none", "s2c", "s2o", "p2r"), default="none"
    )
    parser.add_argument("--output", type=Path, help="write JSON to this file instead of stdout")
    args = parser.parse_args()

    try:
        config = json.loads(args.scenario.read_text(encoding="utf-8-sig"))
        if not isinstance(config, dict):
            raise ValueError("the scenario must be a JSON object")
        controller = partial(calculate_gains, args.controller)
        result = run_scenario(config, controller)
        result["controller"] = args.controller
        output = json.dumps(result, ensure_ascii=True, allow_nan=False, separators=(",", ":"))
        if args.output is None:
            print(output)
        else:
            args.output.write_text(output + "\n", encoding="utf-8")
    except (OSError, ValueError) as error:
        parser.error(str(error))

    return 0 if result["status"] == "completed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
