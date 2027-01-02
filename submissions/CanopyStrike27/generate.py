#!/usr/bin/env python3
"""Deterministic CanopyStrike27 submission generator."""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path
from typing import Any

from physics_portfolio import check_scenario_strict, generate_portfolio


SUBMISSION_NAME = "CanopyStrike27"
DEFAULT_OUTPUT = "/out/submission.json"
PRIORS_PATH = Path(__file__).resolve().with_name("calibrated_priors.json")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse command-line arguments, giving CLI values precedence over environment."""
    parser = argparse.ArgumentParser(
        description="Generate a deterministic CanopyStrike27 submission.",
        allow_abbrev=False,
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=os.environ.get("F11_SEED", "0"),
        help="Generation seed (default: F11_SEED or 0).",
    )
    parser.add_argument(
        "--n",
        type=int,
        default=os.environ.get("F11_N", "20"),
        help="Number of scenarios (default: F11_N or 20).",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=Path(DEFAULT_OUTPUT),
        help=f"Output JSON file (default: {DEFAULT_OUTPUT}).",
    )

    args = parser.parse_args(argv)

    if args.n <= 0:
        parser.error("--n must be a positive integer")

    return args


FLIGHT_KEYS = {
    "id", "seed", "density", "area", "corridor", "ego_max_vel", "wind", "alt",
    "voxel", "patrol", "obstacle",
}


def canonical_recipe(scenario: dict[str, Any]) -> str:
    """Produce the official validator's seedless canonical recipe identity."""
    obs = scenario["obstacle"]
    canon = {k: v for k, v in scenario.items() if k in FLIGHT_KEYS and k not in ("id", "seed")}
    canon["obstacle"] = dict(obs, xy=sorted([list(map(float, q)) for q in obs["xy"]]))
    return json.dumps(
        canon,
        ensure_ascii=True,
        allow_nan=False,
        sort_keys=True,
        separators=(",", ":"),
    )


def verify_scenarios(
    scenarios: list[dict[str, Any]],
    expected_count: int,
) -> None:
    """Reject invalid scenarios, duplicate IDs, and duplicate seedless recipes."""
    if len(scenarios) != expected_count:
        raise ValueError(
            f"Expected {expected_count} scenarios, received {len(scenarios)}"
        )

    seen_ids: set[str | int] = set()
    seen_recipes: set[str] = set()

    for index, scenario in enumerate(scenarios):
        if not isinstance(scenario, dict):
            raise TypeError(f"Scenario {index} must be a JSON object")

        scenario_id = scenario.get("id")

        if (
            isinstance(scenario_id, bool)
            or not isinstance(scenario_id, str)
            or not scenario_id.strip()
        ):
            raise ValueError(f"Scenario {index} has a missing or invalid ID")

        if scenario_id in seen_ids:
            raise ValueError(f"Duplicate scenario ID {scenario_id!r}")

        result = check_scenario_strict(scenario)

        if isinstance(result, tuple) and len(result) == 2:
            valid, details = result
        else:
            valid, details = result, None

        if valid is not True:
            message = f"Strict verification failed for scenario {scenario_id!r}"
            if details is not None:
                message += f": {details}"
            raise ValueError(message)

        recipe_key = canonical_recipe(scenario)
        if recipe_key in seen_recipes:
            raise ValueError(f"Duplicate seedless recipe in scenario {scenario_id!r}")

        seen_ids.add(scenario_id)
        seen_recipes.add(recipe_key)


def main(argv: list[str] | None = None) -> int:
    """Generate, verify, and serialize the complete submission."""
    args = parse_args(argv)

    if not PRIORS_PATH.is_file():
        raise FileNotFoundError(f"Missing calibrated priors: {PRIORS_PATH}")

    scenarios = list(
        generate_portfolio(
            seed=args.seed,
            n=args.n,
            priors_path=str(PRIORS_PATH),
        )
    )

    verify_scenarios(scenarios, args.n)

    submission = {
        "submission": SUBMISSION_NAME,
        "scenarios": scenarios,
    }

    # Validate serialization before opening or truncating the destination.
    json.dumps(
        submission,
        ensure_ascii=True,
        allow_nan=False,
        indent=1,
        sort_keys=True,
    )

    output_path: Path = args.out
    output_path.parent.mkdir(parents=True, exist_ok=True)

    with output_path.open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(
            submission,
            stream,
            ensure_ascii=True,
            allow_nan=False,
            indent=1,
            sort_keys=True,
        )
        stream.write("\n")

    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(
            f"{SUBMISSION_NAME}: {type(exc).__name__}: {exc}",
            file=sys.stderr,
        )
        sys.exit(1)
