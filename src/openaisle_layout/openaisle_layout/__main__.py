"""Command-line entry point: ``python -m openaisle_layout {generate,validate}``."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

from . import ConfigError, generate, load_config, plan


def _summary(profile: str, manifest: dict) -> str:
    counts = manifest["counts"]
    dims = manifest["dimensions_m"]
    return (f"{profile}: {dims['width']:.2f} m x {dims['length']:.2f} m, {counts['racks']} racks, "
            f"{counts['internal_aisles']} internal aisles, {counts['cubbies']} cubbies "
            f"({counts['reachable_cubbies']} robot-reachable), {counts['markers']} ArUco markers, "
            f"{counts['robots']} GooseBots, {counts['tote_slots']} tote compartments, {counts['docks']} docks")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m openaisle_layout",
                                     description="Validate configuration and generate OpenAisle store runs.")
    commands = parser.add_subparsers(dest="command", required=True)
    for name, text in (("generate", "write a new run directory (world, manifest, markers, seed, plan map)"),
                       ("validate", "validate the resolved configuration and layout without writing files")):
        sub = commands.add_parser(name, help=text)
        sub.add_argument("--config", type=Path, default=Path("config/openaisle.yaml"))
        sub.add_argument("--profile", default="default")
        if name == "generate":
            sub.add_argument("--output", type=Path, help="new output directory (default: generated/<profile>)")
        else:
            sub.add_argument("--json", action="store_true", help="print the derived counts and warnings as JSON")
    args = parser.parse_args(argv)

    try:
        if args.command == "validate":
            config, _ = load_config(args.config, args.profile)
            manifest = plan(config)["manifest"]
            if args.json:
                print(json.dumps({"valid": True, "config_sha256": config.sha256, "counts": manifest["counts"],
                                  "dimensions_m": manifest["dimensions_m"], "warnings": manifest["warnings"]}, indent=2))
            else:
                print("Valid. " + _summary(args.profile, manifest))
                for warning in manifest["warnings"]:
                    print(f"warning: {warning}")
            return 0
        output = args.output or Path("generated") / args.profile
        result = generate(args.config, args.profile, output)
    except ConfigError as error:
        if getattr(args, "json", False):
            print(json.dumps({"valid": False, "errors": error.errors}, indent=2))
        else:
            print("openaisle-layout: configuration is invalid:", file=sys.stderr)
            for message in error.errors:
                print(f"  - {message}", file=sys.stderr)
        return 2
    except (OSError, RuntimeError) as error:
        print(f"openaisle-layout: {error}", file=sys.stderr)
        return 2

    print(f"Generated {result['output']}. " + _summary(args.profile, result["manifest"]))
    for warning in result["manifest"]["warnings"]:
        print(f"warning: {warning}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
