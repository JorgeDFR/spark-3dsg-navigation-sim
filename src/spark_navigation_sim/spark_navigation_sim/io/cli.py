import argparse
import json
from pathlib import Path

from .scenario_schema import InputError, load_scenario


def main(argv=None):
    parser = argparse.ArgumentParser(description="Validate simulator inputs and summarize output")
    parser.add_argument("command", choices=("validate", "summarize"))
    parser.add_argument("path", type=Path)
    args = parser.parse_args(argv)
    try:
        if args.command == "validate":
            scenario = load_scenario(args.path)
            print(f"{scenario.data['scenario_id']}: valid scenario for {scenario.world.frame}")
        else:
            for name in ("result.json", "metrics.json"):
                print(json.dumps(json.loads((args.path / name).read_text()), indent=2))
    except (InputError, OSError, ValueError) as error:
        parser.error(str(error))
    return 0
