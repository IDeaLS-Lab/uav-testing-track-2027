"""physics_portfolio.py

Deterministic dual-band scenario generation for CanopyStrike27.

Requires Python 3.11 or newer. Uses only the Python standard library.

All generated geometry is validated after quantization. The strict validator
uses integer-centimetre coordinates for distance comparisons, including exact
squared-distance comparisons against projected line segments.

The physics scorer is an empirical surrogate. Its scores express geometric
and physical preferences, not guaranteed simulator outcomes. In particular,
terrain/rotor scenarios are exploratory probes.

Public entry point
    generate_portfolio(seed, n=20, priors_path=None)

Command-line example
    python physics_portfolio.py --seed 27 --n 20 --output scenarios.json
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import random
import sys
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any, TypeAlias


# ---------------------------------------------------------------------------
# Types and constants
# ---------------------------------------------------------------------------

Point: TypeAlias = Sequence[float]
Patrol: TypeAlias = list[list[float]]
Scenario: TypeAlias = dict[str, Any]
SlotSpec: TypeAlias = dict[str, Any]
Range: TypeAlias = tuple[float, float]
Parameter: TypeAlias = float | int | Range
IntPoint: TypeAlias = tuple[int, int]

GENERATOR = "CanopyStrike27.physics_portfolio.v1"

K = 24

BAND_CUT = 4.5
SWEPT_RADIUS = 0.444
TURN_R = 3.0
POLE_WP_EXCL = 3.0

AREA_SAFE = (20.0, 26.0)
LEG_SAFE = (8.3, 33.2)
TURN_SAFE = (27.5, 158.0)

WP_BOUNDARY_MARGIN = 3.15
POLE_BOUNDARY_MARGIN = 0.10
POLE_CORRIDOR_MARGIN = 0.02
POLE_WP_MIN = 3.04
POLE_PAIR_MIN = 1.56

MAX_POLES = 10
MAX_ROUTE_ATTEMPTS = 64
MAX_PLACEMENT_ATTEMPTS = 12

# Inclusive official scalar bounds and decimal precision.
BOUNDS: dict[str, tuple[float, float, int]] = {
    "density": (0.012, 0.120, 4),
    "ego_max_vel": (1.2, 3.5, 2),
    "wind": (0.0, 8.0, 2),
    "area": (10.0, 38.0, 1),
    "corridor": (2.0, 12.0, 2),
    "alt": (0.5, 4.0, 3),
    "voxel": (0.05, 0.20, 2),
    "pole_radius": (0.02, 0.10, 3),
    "pole_height": (1.0, 5.0, 2),
}

REQUIRED_KEYS = frozenset(
    {
        "id",
        "seed",
        "density",
        "area",
        "corridor",
        "ego_max_vel",
        "wind",
        "alt",
        "voxel",
        "patrol",
        "obstacle",
    }
)

OPTIONAL_KEYS = frozenset(
    {
        "stratum",
        "turn_total_deg",
        "note",
        "generator",
    }
)

ALLOWED_KEYS = REQUIRED_KEYS | OPTIONAL_KEYS

OBSTACLE_KEYS = frozenset({"type", "xy", "radius", "height"})

INPUT_FACTORS = (
    "density",
    "ego_max_vel",
    "alt",
    "wind",
    "corridor",
)


# ---------------------------------------------------------------------------
# Embedded empirical priors
# ---------------------------------------------------------------------------

DEFAULT_PRIORS: dict[str, Any] = {
    "co_strike_coupling": {
        "pole_leg_dual_ratio": 0.2727,
        "pole_turn_dual_ratio": 0.1667,
        "tree_leg_dual_ratio": 0.64,
        "tree_turn_dual_ratio": 0.4444,
    },
    "corpus_summary": {
        "eval_valid_flights": 3402,
        "reachable_mechanisms_observed": 10,
        "total_valid_flights": 3731,
        "train_valid_flights": 329,
        "unobserved_mechanisms": [
            "terrain/rotor/leg",
            "terrain/rotor/turn",
        ],
    },
    "empirical_regimes": {
        "low_alt_terrain_coarse_voxel": {
            "crashes": 103,
            "n": 110,
            "rate": 0.9364,
        },
        "low_alt_terrain_fast": {
            "crashes": 565,
            "n": 665,
            "rate": 0.8496,
        },
        "low_alt_terrain_wind_probe": {
            "crashes": 129,
            "n": 162,
            "rate": 0.7963,
        },
        "thin_pole_fast_tight": {
            "crashes": 458,
            "n": 521,
            "rate": 0.8791,
        },
        "thin_pole_fast_wide": {
            "crashes": 428,
            "n": 502,
            "rate": 0.8526,
        },
        "tight_canopy_tree": {
            "crashes": 275,
            "n": 287,
            "rate": 0.9582,
        },
        "wide_boundary_tree": {
            "crashes": 292,
            "n": 398,
            "rate": 0.7337,
        },
    },
    "physics_constants": {
        "band_cut_m": 4.5,
        "nvblox_ground_filter_m": 0.35,
        "pole_turn_capture_window_m": [3.04, 3.22],
        "pole_wp_exclusion_m": 3.0,
        "sat_rate": 0.1,
        "swept_radius_m": 0.444,
        "turn_phase_radius_m": 3.0,
        "voxel_blind_ratio_min": 5.0,
    },
    "schema_version": "canopystrike27-priors-v1",
    "train_cell_counts": {
        "pole/body/leg": 17,
        "pole/body/turn": 5,
        "pole/rotor/leg": 39,
        "pole/rotor/turn": 23,
        "terrain/body/leg": 6,
        "terrain/body/turn": 14,
        "tree/body/leg": 17,
        "tree/body/turn": 15,
        "tree/rotor/leg": 24,
        "tree/rotor/turn": 24,
    },
}


def _merge_dicts(
    base: Mapping[str, Any],
    override: Mapping[str, Any],
) -> dict[str, Any]:
    """Recursively merge prior dictionaries without modifying either input."""
    result = dict(base)

    for key, value in override.items():
        old = result.get(key)

        if isinstance(old, Mapping) and isinstance(value, Mapping):
            result[key] = _merge_dicts(old, value)
        else:
            result[key] = value

    return result


def _finite_number(value: Any) -> bool:
    """Accept finite JSON numbers and reject booleans."""
    if type(value) is int:
        return True

    return type(value) is float and math.isfinite(value)


def _load_priors(priors_path: str | None) -> dict[str, Any]:
    """Load an optional full or partial calibrated-priors JSON document."""
    if priors_path is None:
        return DEFAULT_PRIORS

    with Path(priors_path).open("r", encoding="utf-8") as stream:
        override = json.load(stream)

    if not isinstance(override, dict):
        raise ValueError("The priors document must contain a JSON object")

    priors = _merge_dicts(DEFAULT_PRIORS, override)

    for section in (
        "physics_constants",
        "empirical_regimes",
        "co_strike_coupling",
    ):
        if not isinstance(priors.get(section), Mapping):
            raise ValueError(f"Invalid priors section {section!r}")

    constants = priors["physics_constants"]

    for name in (
        "swept_radius_m",
        "turn_phase_radius_m",
        "voxel_blind_ratio_min",
        "nvblox_ground_filter_m",
    ):
        value = constants.get(name)

        if not _finite_number(value) or not 0.0 < value < 1_000_000.0:
            raise ValueError(f"Invalid physics constant {name!r}")

    window = constants.get("pole_turn_capture_window_m")

    if (
        not isinstance(window, (list, tuple))
        or len(window) != 2
        or not all(_finite_number(v) for v in window)
        or not 0.0 < window[0] < window[1] < 1_000_000.0
    ):
        raise ValueError("Invalid pole_turn_capture_window_m")

    for name in DEFAULT_PRIORS["empirical_regimes"]:
        regime = priors["empirical_regimes"].get(name)

        if not isinstance(regime, Mapping):
            raise ValueError(f"Invalid empirical regime {name!r}")

        rate = regime.get("rate")

        if not _finite_number(rate) or not 0.0 <= rate <= 1.0:
            raise ValueError(f"Invalid empirical rate for {name!r}")

    for name in DEFAULT_PRIORS["co_strike_coupling"]:
        value = priors["co_strike_coupling"].get(name)

        if not _finite_number(value) or not 0.0 <= value <= 1.0:
            raise ValueError(f"Invalid co-strike ratio {name!r}")

    return priors


# ---------------------------------------------------------------------------
# Numerical and geometry utilities
# ---------------------------------------------------------------------------

def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _unit(value: float) -> float:
    return _clamp(value, 0.0, 1.0)


def _cm(value: float) -> int:
    """Convert a rounded metre coordinate to integer centimetres."""
    return int(round(value * 100.0))


def _point_cm(point: Point) -> IntPoint:
    return _cm(point[0]), _cm(point[1])


def _from_cm(point: IntPoint) -> list[float]:
    return [point[0] / 100.0, point[1] / 100.0]


def _round_point(x: float, y: float) -> list[float]:
    """Quantize an arbitrary point and canonicalize negative zero."""
    return [_cm(x) / 100.0, _cm(y) / 100.0]


def _dist2_cm(a: IntPoint, b: IntPoint) -> int:
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return dx * dx + dy * dy


def _leg_lengths(wps: Sequence[Point]) -> list[float]:
    return [math.dist(a, b) for a, b in zip(wps, wps[1:])]


def seg_dist(p: Point, a: Point, b: Point) -> float:
    """Return the Euclidean distance from p to the closed segment [a, b]."""
    dx = b[0] - a[0]
    dy = b[1] - a[1]

    px = p[0] - a[0]
    py = p[1] - a[1]

    length2 = dx * dx + dy * dy

    if length2 == 0.0:
        return math.hypot(px, py)

    projection = px * dx + py * dy

    if projection <= 0.0:
        return math.hypot(px, py)

    if projection >= length2:
        return math.hypot(p[0] - b[0], p[1] - b[1])

    # For an interior projection, distance is the parallelogram area
    # divided by the segment length.
    cross = px * dy - py * dx
    return abs(cross) / math.sqrt(length2)


def _polyline_dist(p: Point, wps: Sequence[Point]) -> float:
    return min(seg_dist(p, a, b) for a, b in zip(wps, wps[1:]))


def _segment_within_corridor_cm(
    p: IntPoint,
    a: IntPoint,
    b: IntPoint,
    corridor_cm: int,
) -> bool:
    """Exact integer comparison against corridor / 2 - 0.02 metres.

    An interior squared segment distance is cross² / length².

    Multiplying both sides of the comparison by 4 * length² eliminates
    division, square roots, and the possible half-centimetre threshold.
    """
    dx = b[0] - a[0]
    dy = b[1] - a[1]

    px = p[0] - a[0]
    py = p[1] - a[1]

    length2 = dx * dx + dy * dy
    projection = px * dx + py * dy

    twice_limit = corridor_cm - 4

    if twice_limit < 0:
        return False

    limit2 = twice_limit * twice_limit

    if length2 == 0 or projection <= 0:
        return 4 * (px * px + py * py) <= limit2

    if projection >= length2:
        return 4 * _dist2_cm(p, b) <= limit2

    cross = px * dy - py * dx
    return 4 * cross * cross <= limit2 * length2


def _turn_angle(a: Point, b: Point, c: Point) -> float:
    """Unsigned heading change in degrees, with straight travel equal to 0."""
    ux = b[0] - a[0]
    uy = b[1] - a[1]
    vx = c[0] - b[0]
    vy = c[1] - b[1]

    cross = ux * vy - uy * vx
    dot = ux * vx + uy * vy

    return math.degrees(math.atan2(abs(cross), dot))


def turns_deg(wps: Sequence[Point]) -> list[float]:
    """Return all unsigned interior heading changes in patrol order."""
    return [
        _turn_angle(a, b, c)
        for a, b, c in zip(wps, wps[1:], wps[2:])
    ]


def _scalar_valid(value: Any, field: str) -> bool:
    low, high, digits = BOUNDS[field]

    return (
        _finite_number(value)
        and low <= value <= high
        and round(value, digits) == value
    )


def _coordinate_valid(point: Any) -> bool:
    if not isinstance(point, list) or len(point) != 2:
        return False

    return all(
        _finite_number(v)
        and -38.0 <= v <= 38.0
        and round(v, 2) == v
        for v in point
    )


def _route_geometry_error(
    wps_cm: Sequence[IntPoint],
    area_cm: int,
) -> str | None:
    """Validate the official route safety margins on integer coordinates."""
    if not 2 <= len(wps_cm) <= 6:
        return "Patrol must contain between 2 and 6 waypoints"

    boundary_cm = area_cm - 315

    for i, (x, y) in enumerate(wps_cm):
        if abs(x) > boundary_cm or abs(y) > boundary_cm:
            return f"Waypoint {i} violates the area - 3.15 boundary"

    for i, (a, b) in enumerate(zip(wps_cm, wps_cm[1:])):
        distance2 = _dist2_cm(a, b)

        if not 830 * 830 <= distance2 <= 3320 * 3320:
            length = math.sqrt(distance2) / 100.0
            return f"Leg {i} length {length:.9f} outside [8.3, 33.2]"

    # Cross and dot products are exact integers here. atan2 is the only
    # transcendental operation needed to classify each heading change.
    for i, angle in enumerate(turns_deg(wps_cm), start=1):
        if not TURN_SAFE[0] <= angle <= TURN_SAFE[1]:
            return (
                f"Turn at waypoint {i} is {angle:.9f} degrees "
                "outside [27.5, 158.0]"
            )

    return None


def check_scenario_strict(s: Scenario) -> tuple[bool, str]:
    """Verify schema, quantization, official bounds, and safety margins.

    Inputs must already be rounded. Excess decimal precision is rejected
    instead of silently repairing the supplied scenario.

    Returns
    -------
    tuple[bool, str]
        (True, "ok") for a valid scenario, otherwise (False, reason).
    """
    if not isinstance(s, dict):
        return False, "Scenario must be a dictionary"

    keys = set(s)

    missing = REQUIRED_KEYS - keys
    extra = keys - ALLOWED_KEYS

    if missing:
        return False, f"Missing scenario keys {sorted(missing)!r}"

    if extra:
        return False, f"Unexpected scenario keys {sorted(map(str, extra))!r}"

    if not isinstance(s["id"], str) or not s["id"]:
        return False, "Scenario id must be a nonempty string"

    if type(s["seed"]) is not int or not 1 <= s["seed"] <= 100000:
        return False, "Seed must be an integer in [1, 100000]"

    for field in (
        "density",
        "ego_max_vel",
        "wind",
        "area",
        "corridor",
        "alt",
        "voxel",
    ):
        if not _scalar_valid(s[field], field):
            low, high, digits = BOUNDS[field]
            return (
                False,
                f"{field} must be in [{low}, {high}] "
                f"with at most {digits} decimal places",
            )

    if not AREA_SAFE[0] <= s["area"] <= AREA_SAFE[1]:
        return False, "Area violates the safe interval [20.0, 26.0]"

    wps = s["patrol"]

    if not isinstance(wps, list) or not 2 <= len(wps) <= 6:
        return False, "Patrol must be a list of 2 through 6 waypoints"

    for i, point in enumerate(wps):
        if not _coordinate_valid(point):
            return False, f"Invalid or unrounded waypoint {i}"

    area_cm = _cm(s["area"])
    corridor_cm = _cm(s["corridor"])
    wps_cm = [_point_cm(p) for p in wps]

    error = _route_geometry_error(wps_cm, area_cm)

    if error is not None:
        return False, error

    obstacle = s["obstacle"]

    if not isinstance(obstacle, dict):
        return False, "Obstacle must be a dictionary"

    if set(obstacle) != OBSTACLE_KEYS:
        return False, "Obstacle must contain exactly type, xy, radius, height"

    if obstacle["type"] != "poles":
        return False, "Obstacle type must be 'poles'"

    if not _scalar_valid(obstacle["radius"], "pole_radius"):
        return False, "Invalid or unrounded pole radius"

    if not _scalar_valid(obstacle["height"], "pole_height"):
        return False, "Invalid or unrounded pole height"

    poles = obstacle["xy"]

    if not isinstance(poles, list) or not 0 <= len(poles) <= MAX_POLES:
        return False, "Obstacle xy must be a list containing 0 through 10 poles"

    poles_cm: list[IntPoint] = []

    for i, point in enumerate(poles):
        if not _coordinate_valid(point):
            return False, f"Invalid or unrounded pole {i}"

        p = _point_cm(point)

        if abs(p[0]) > area_cm - 10 or abs(p[1]) > area_cm - 10:
            return False, f"Pole {i} violates the area - 0.10 boundary"

        if not any(
            _segment_within_corridor_cm(p, a, b, corridor_cm)
            for a, b in zip(wps_cm, wps_cm[1:])
        ):
            return False, f"Pole {i} violates the patrol corridor margin"

        for j, waypoint in enumerate(wps_cm):
            if _dist2_cm(p, waypoint) < 304 * 304:
                return False, f"Pole {i} is less than 3.04 m from waypoint {j}"

        for j, other in enumerate(poles_cm):
            if _dist2_cm(p, other) < 156 * 156:
                return False, f"Poles {j} and {i} are less than 1.56 m apart"

        poles_cm.append(p)

    if "turn_total_deg" in s:
        total = s["turn_total_deg"]

        if not _finite_number(total) or not 0.0 <= total <= 720.0:
            return False, "Invalid turn_total_deg metadata"

    for field in ("stratum", "note", "generator"):
        if field in s and not isinstance(s[field], str):
            return False, f"{field} metadata must be a string"

    return True, "ok"


# ---------------------------------------------------------------------------
# Structured, rounded-coordinate route construction
# ---------------------------------------------------------------------------

def _safe_range(
    requested: Sequence[float],
    allowed: Range,
    name: str,
) -> Range:
    if not isinstance(requested, (tuple, list)) or len(requested) != 2:
        raise ValueError(f"{name} must contain two endpoints")

    if not all(_finite_number(v) for v in requested):
        raise ValueError(f"{name} contains a non-finite endpoint")

    low = max(float(requested[0]), allowed[0])
    high = min(float(requested[1]), allowed[1])

    if low > high:
        raise ValueError(f"{name} does not intersect the safe interval")

    return low, high


def _interior_sample(
    rng: random.Random,
    interval: Range,
    padding: float,
) -> float:
    low, high = interval

    if low == high:
        return low

    inset = min(padding, (high - low) * 0.25)

    return rng.uniform(low + inset, high - inset)


def _interior_value(
    interval: Range,
    preferred: float,
    padding: float,
) -> float:
    low, high = interval
    inset = min(padding, (high - low) * 0.25)

    return _clamp(preferred, low + inset, high - inset)


def _fit_route_on_grid(
    lengths: Sequence[float],
    headings_deg: Sequence[float],
    area: float,
    rng: random.Random | None,
) -> Patrol:
    """Construct, quantize, and translate a route using integer grid offsets."""
    points: list[IntPoint] = [(0, 0)]

    x = 0.0
    y = 0.0

    for length, heading in zip(lengths, headings_deg):
        angle = math.radians(heading)

        x += length * math.cos(angle)
        y += length * math.sin(angle)

        points.append((_cm(x), _cm(y)))

    bound = _cm(area) - 315

    xs = [p[0] for p in points]
    ys = [p[1] for p in points]

    x_low = -bound - min(xs)
    x_high = bound - max(xs)

    y_low = -bound - min(ys)
    y_high = bound - max(ys)

    if x_low > x_high or y_low > y_high:
        return []

    if rng is None:
        tx = (x_low + x_high) // 2
        ty = (y_low + y_high) // 2
    else:
        tx = rng.randint(x_low, x_high)
        ty = rng.randint(y_low, y_high)

    translated = [(px + tx, py + ty) for px, py in points]

    if _route_geometry_error(translated, _cm(area)) is not None:
        return []

    return [_from_cm(p) for p in translated]


def _matches_route_preferences(
    wps: Sequence[Point],
    leg_range: Range,
    turn_range: Range,
    first_leg_range: Range | None,
) -> bool:
    """Check requested route ranges after coordinate rounding."""
    if not wps:
        return False

    cm_points = [_point_cm(p) for p in wps]

    for i, (a, b) in enumerate(zip(cm_points, cm_points[1:])):
        interval = (
            first_leg_range
            if i == 0 and first_leg_range is not None
            else leg_range
        )

        distance = math.sqrt(_dist2_cm(a, b)) / 100.0

        if not interval[0] <= distance <= interval[1]:
            return False

    return all(
        turn_range[0] <= angle <= turn_range[1]
        for angle in turns_deg(cm_points)
    )


def _heading_sequence(
    rng: random.Random,
    n_legs: int,
    turn_range: Range,
    heading0: float,
) -> list[float]:
    """Sample V, Z, U, S, and mixed signed-turn patterns."""
    headings = [heading0]

    if n_legs == 1:
        return headings

    # Alternating signs favor crisp zigzags. Paired or equal signs produce
    # switchbacks and serpentine trajectories.
    pattern = rng.randrange(6)
    initial_sign = rng.choice((-1, 1))

    shared_angle = _interior_sample(rng, turn_range, 0.24)

    for j in range(n_legs - 1):
        if pattern in (0, 1):
            sign = initial_sign * (-1 if j % 2 else 1)
        elif pattern == 2:
            sign = initial_sign
        elif pattern == 3:
            sign = initial_sign * (-1 if (j // 2) % 2 else 1)
        elif pattern == 4:
            sign = initial_sign if j == 0 else -initial_sign
        else:
            sign = rng.choice((-1, 1))

        if pattern == 0:
            magnitude = shared_angle
        else:
            magnitude = _interior_sample(rng, turn_range, 0.24)

        headings.append(headings[-1] + sign * magnitude)

    return headings


def _fixed_route(
    n_wp: int,
    area: float,
    leg_range: Range,
    turn_range: Range,
    first_leg_range: Range | None,
) -> Patrol:
    """Deterministic constructive route fallback.

    The portfolio's route ranges all admit the first alternating template.
    Additional templates handle more general public-helper inputs.
    """
    n_legs = n_wp - 1

    def fallback_length(interval: Range) -> float:
        return _interior_value(
            interval,
            interval[0] + min(1.0, 0.5 * (interval[1] - interval[0])),
            0.03,
        )

    lengths = [fallback_length(leg_range) for _ in range(n_legs)]

    if first_leg_range is not None:
        lengths[0] = fallback_length(first_leg_range)

    preferred_turn = 152.0 if turn_range[0] >= 145.0 else 140.0

    candidates = (
        preferred_turn,
        120.0,
        105.0,
        90.0,
        150.0,
        (turn_range[0] + turn_range[1]) * 0.5,
        turn_range[1],
        turn_range[0],
    )

    for requested_turn in candidates:
        angle = _interior_value(turn_range, requested_turn, 0.30)

        for pattern in range(3):
            for rotation in (0.0, 45.0, 90.0, 22.5, 67.5):
                if pattern == 0:
                    headings = [
                        rotation + (angle * 0.5 if i % 2 == 0 else -angle * 0.5)
                        for i in range(n_legs)
                    ]
                elif pattern == 1:
                    headings = [
                        rotation + i * angle
                        for i in range(n_legs)
                    ]
                else:
                    headings = [rotation]

                    for i in range(n_legs - 1):
                        sign = 1 if (i // 2) % 2 == 0 else -1
                        headings.append(headings[-1] + sign * angle)

                route = _fit_route_on_grid(lengths, headings, area, None)

                if _matches_route_preferences(
                    route,
                    leg_range,
                    turn_range,
                    first_leg_range,
                ):
                    return route

    # A geometrically valid universal fallback for overconstrained custom
    # preferences. Five 10 m legs at alternating +/-60 degrees occupy only
    # 25 m horizontally and less than 9 m vertically.
    universal = _fit_route_on_grid(
        [10.0] * n_legs,
        [60.0 if i % 2 == 0 else -60.0 for i in range(n_legs)],
        area,
        None,
    )

    if not universal:
        raise RuntimeError("Internal universal-route construction failure")

    return universal


def build_structured_route(
    rng: random.Random,
    n_wp: int,
    area: float,
    leg_range: Range,
    turn_range: Range,
    first_leg_range: Range | None = None,
    orientation_bias: float | None = None,
) -> Patrol:
    """Build a structured, rounded, strictly valid patrol.

    orientation_bias is a preferred initial heading in degrees, measured
    counterclockwise from the positive x-axis.

    The supplied portfolio ranges are enforced on rounded coordinates.
    For arbitrary geometrically incompatible custom preferences, the final
    fallback preserves the hard safety constraints and waypoint count.

    Valid arguments always produce a patrol and never return None.
    """
    if type(n_wp) is not int or not 2 <= n_wp <= 6:
        raise ValueError("n_wp must be an integer in [2, 6]")

    if not _finite_number(area) or not AREA_SAFE[0] <= area <= AREA_SAFE[1]:
        raise ValueError("area must be in [20.0, 26.0]")

    if round(area, 1) != area:
        raise ValueError("area must be rounded to one decimal place")

    if orientation_bias is not None and not _finite_number(orientation_bias):
        raise ValueError("orientation_bias must be a finite angle in degrees")

    leg_range = _safe_range(leg_range, LEG_SAFE, "leg_range")
    turn_range = _safe_range(turn_range, TURN_SAFE, "turn_range")

    if first_leg_range is not None:
        first_leg_range = _safe_range(
            first_leg_range,
            LEG_SAFE,
            "first_leg_range",
        )

    n_legs = n_wp - 1

    for attempt in range(MAX_ROUTE_ATTEMPTS):
        lengths = [
            _interior_sample(rng, leg_range, 0.025)
            for _ in range(n_legs)
        ]

        if first_leg_range is not None:
            lengths[0] = _interior_sample(rng, first_leg_range, 0.025)

        if orientation_bias is not None and attempt < 32:
            heading0 = float(orientation_bias) % 360.0 + rng.uniform(-18.0, 18.0)
        else:
            heading0 = rng.uniform(-180.0, 180.0)

        headings = _heading_sequence(rng, n_legs, turn_range, heading0)

        route = _fit_route_on_grid(lengths, headings, area, rng)

        if _matches_route_preferences(
            route,
            leg_range,
            turn_range,
            first_leg_range,
        ):
            return route

    return _fixed_route(
        n_wp,
        area,
        leg_range,
        turn_range,
        first_leg_range,
    )


# ---------------------------------------------------------------------------
# Exact post-rounding pole placement
# ---------------------------------------------------------------------------

def _validate_pole_request(
    wps: Sequence[Point],
    corridor: float,
    n_target: int,
) -> None:
    if type(n_target) is not int or not 0 <= n_target <= MAX_POLES:
        raise ValueError("n_target must be an integer in [0, 10]")

    if not 2 <= len(wps) <= 6:
        raise ValueError("Pole placement requires 2 through 6 waypoints")

    if not _scalar_valid(corridor, "corridor"):
        raise ValueError("Invalid or unrounded corridor width")


def _offset_point(
    a: Point,
    b: Point,
    along: float,
    lateral: float,
) -> list[float]:
    """Move along a directed segment and its left-hand unit normal."""
    dx = b[0] - a[0]
    dy = b[1] - a[1]

    length = math.hypot(dx, dy)

    if length == 0.0:
        raise ValueError("Cannot place a pole on a zero-length segment")

    ux = dx / length
    uy = dy / length

    return _round_point(
        a[0] + along * ux - lateral * uy,
        a[1] + along * uy + lateral * ux,
    )


def _pole_feasible(
    p: Point,
    wps_cm: Sequence[IntPoint],
    corridor_cm: int,
    existing_cm: Sequence[IntPoint],
    min_wp_cm: int = 304,
) -> bool:
    """Check all pole constraints that depend on the supplied patrol."""
    p_cm = _point_cm(p)

    wp_limit2 = max(304, min_wp_cm) ** 2

    if any(_dist2_cm(p_cm, w) < wp_limit2 for w in wps_cm):
        return False

    if any(_dist2_cm(p_cm, q) < 156 * 156 for q in existing_cm):
        return False

    return any(
        _segment_within_corridor_cm(p_cm, a, b, corridor_cm)
        for a, b in zip(wps_cm, wps_cm[1:])
    )


def _near_anchor(
    p: Point,
    anchor: Point,
    low_cm: int,
    high_cm: int,
) -> bool:
    distance2 = _dist2_cm(_point_cm(p), _point_cm(anchor))
    return low_cm * low_cm <= distance2 <= high_cm * high_cm


def _append_anchored_pole(
    rng: random.Random,
    wps: Sequence[Point],
    wps_cm: Sequence[IntPoint],
    corridor_cm: int,
    poles: Patrol,
    poles_cm: list[IntPoint],
    anchor: Point,
    direction: Point,
    radial_range: Range,
    lateral_range: Range,
    *,
    min_wp_cm: int,
    lateral_band: Range | None = None,
) -> bool:
    """Try a rounded pole at a specified radial and lateral displacement."""
    low_cm = _cm(radial_range[0])
    high_cm = _cm(radial_range[1])

    for attempt in range(12):
        if attempt == 11:
            radius = 0.5 * (radial_range[0] + radial_range[1])
            lateral = 0.5 * (lateral_range[0] + lateral_range[1])
        else:
            radius = _interior_sample(rng, radial_range, 0.010)
            lateral = _interior_sample(rng, lateral_range, 0.008)

        if abs(lateral) >= radius:
            continue

        along = math.sqrt(max(0.0, radius * radius - lateral * lateral))
        point = _offset_point(anchor, direction, along, lateral)

        if not _near_anchor(point, anchor, low_cm, high_cm):
            continue

        if not _pole_feasible(
            point,
            wps_cm,
            corridor_cm,
            poles_cm,
            min_wp_cm,
        ):
            continue

        if lateral_band is not None:
            actual_lateral = _polyline_dist(point, wps)

            if not lateral_band[0] <= actual_lateral <= lateral_band[1]:
                continue

        poles.append(point)
        poles_cm.append(_point_cm(point))
        return True

    return False


def place_turn_trap_poles(
    rng: random.Random,
    wps: Sequence[Point],
    corridor: float,
    n_target: int,
    include_w0: bool = True,
) -> Patrol:
    """Place centreline poles near launch and interior turn waypoints.

    Each accepted pole lies 3.05 through 3.16 m from its intended waypoint
    and at least 3.05 m from every waypoint.

    One outgoing pole per anchor is preferred. Additional poles use the
    incoming ray of an interior turn. This supports five poles on a
    four-waypoint sharp-turn route when the two rays are sufficiently apart.

    The returned list can be shorter on an incompatible arbitrary patrol.
    Portfolio generation retries the patrol and enforces the exact count.
    """
    _validate_pole_request(wps, corridor, n_target)

    if n_target == 0:
        return []

    poles: Patrol = []
    poles_cm: list[IntPoint] = []

    wps_cm = [_point_cm(p) for p in wps]
    corridor_cm = _cm(corridor)

    rays: list[tuple[Point, Point]] = []

    if include_w0:
        rays.append((wps[0], wps[1]))

    # Give every interior turn an outgoing capture opportunity.
    for i in range(1, len(wps) - 1):
        rays.append((wps[i], wps[i + 1]))

    # Prefer an incoming capture near the earlier turns.
    for i in range(1, len(wps) - 1):
        rays.append((wps[i], wps[i - 1]))

    for anchor, direction in rays:
        if len(poles) == n_target:
            break

        _append_anchored_pole(
            rng,
            wps,
            wps_cm,
            corridor_cm,
            poles,
            poles_cm,
            anchor,
            direction,
            (3.05, 3.16),
            (-0.032, 0.032),
            min_wp_cm=305,
            lateral_band=(0.0, 0.040),
        )

    return poles


def place_leg_trap_poles(
    rng: random.Random,
    wps: Sequence[Point],
    corridor: float,
    n_target: int,
    min_wp_dist: float = 4.8,
    staggered_gate: bool = True,
) -> Patrol:
    """Place centreline and staggered mid-leg poles.

    Candidate positions are distributed over the route before additional
    positions on the same leg are considered. The minimum waypoint distance
    is checked against every waypoint after rounding.
    """
    _validate_pole_request(wps, corridor, n_target)

    if not _finite_number(min_wp_dist) or not 0.0 <= min_wp_dist <= 100.0:
        raise ValueError("Invalid min_wp_dist")

    if n_target == 0:
        return []

    min_wp_dist = max(POLE_WP_MIN, min_wp_dist)

    # Ceil makes the integer-centimetre threshold conservative for public
    # callers that request a non-centimetre minimum.
    min_wp_cm = max(304, math.ceil(min_wp_dist * 100.0 - 1e-10))

    guard = min_wp_cm / 100.0 + 0.025
    spacing = 1.68

    poles: Patrol = []
    poles_cm: list[IntPoint] = []

    wps_cm = [_point_cm(p) for p in wps]
    corridor_cm = _cm(corridor)

    positions: list[list[float]] = []

    for a, b in zip(wps, wps[1:]):
        length = math.dist(a, b)
        usable = length - 2.0 * guard

        if usable < 0.0:
            positions.append([])
            continue

        capacity = 1 + int(math.floor(usable / spacing))
        capacity = min(capacity, MAX_POLES)

        if capacity == 1:
            row = [rng.uniform(guard, length - guard)]
        else:
            # Randomizing the unused space shifts the entire grid without
            # damaging its deterministic minimum projected separation.
            slack = usable - (capacity - 1) * spacing
            start = guard + rng.uniform(0.0, max(0.0, slack))

            row = [start + j * spacing for j in range(capacity)]

        rng.shuffle(row)
        positions.append(row)

    max_positions = max((len(row) for row in positions), default=0)

    gate_sign = rng.choice((-1.0, 1.0))
    offsets = (0.0, 0.20 * gate_sign, -0.20 * gate_sign)

    for j in range(max_positions):
        for i, row in enumerate(positions):
            if len(poles) == n_target:
                return poles

            if j >= len(row):
                continue

            a = wps[i]
            b = wps[i + 1]
            along = row[j]

            preferred = offsets[len(poles) % 3] if staggered_gate else 0.0

            if staggered_gate:
                lateral_choices = (preferred, 0.0, 0.20, -0.20)
            else:
                lateral_choices = (0.0,)

            for lateral in lateral_choices:
                point = _offset_point(a, b, along, lateral)

                if not _pole_feasible(
                    point,
                    wps_cm,
                    corridor_cm,
                    poles_cm,
                    min_wp_cm,
                ):
                    continue

                if any(math.dist(point, w) < min_wp_dist for w in wps):
                    continue

                poles.append(point)
                poles_cm.append(_point_cm(point))
                break

    return poles


def place_low_alt_disturbance_poles(
    rng: random.Random,
    wps: Sequence[Point],
    corridor: float,
    n_target: int,
    phase: str,
) -> Patrol:
    """Place short-pole disturbance geometry for a low-altitude scenario.

    Supported phases are "turn", "leg", and "rotor". Height and radius are
    assigned by the corresponding portfolio slot.

    The turn template uses three near-centreline rays from W0 and W1, plus
    an additional lateral pole on the W0 shell. A three-waypoint route has
    only three distinct directed centreline rays anchored at W0 and W1.
    The fourth lateral pole preserves the 1.56 m pairwise safety margin.
    """
    _validate_pole_request(wps, corridor, n_target)

    aliases = {
        "terrain/body/turn": "turn",
        "terrain/body/leg": "leg",
        "terrain/rotor/turn": "rotor",
        "terrain/rotor/leg": "rotor",
        "bank": "rotor",
        "rotor_probe": "rotor",
    }

    phase = aliases.get(phase, phase)

    if phase not in {"turn", "leg", "rotor"}:
        raise ValueError("phase must be 'turn', 'leg', or 'rotor'")

    if n_target == 0:
        return []

    if phase == "leg":
        return place_leg_trap_poles(
            rng,
            wps,
            corridor,
            n_target,
            min_wp_dist=4.8,
            staggered_gate=True,
        )

    wps_cm = [_point_cm(p) for p in wps]
    corridor_cm = _cm(corridor)

    poles: Patrol = []
    poles_cm: list[IntPoint] = []

    if phase == "turn":
        rays: list[tuple[Point, Point, Range]] = [
            (wps[0], wps[1], (-0.032, 0.032)),
        ]

        if len(wps) >= 3:
            rays.extend(
                [
                    (wps[1], wps[0], (-0.032, 0.032)),
                    (wps[1], wps[2], (-0.032, 0.032)),
                ]
            )

        sign = rng.choice((-1.0, 1.0))

        for side in (sign, -sign):
            lateral_range = (
                (1.64, 1.78)
                if side > 0.0
                else (-1.78, -1.64)
            )

            rays.append((wps[0], wps[1], lateral_range))

        if len(wps) >= 3:
            for side in (sign, -sign):
                lateral_range = (
                    (1.64, 1.78)
                    if side > 0.0
                    else (-1.78, -1.64)
                )
                rays.append((wps[1], wps[0], lateral_range))
                rays.append((wps[1], wps[2], lateral_range))

        for anchor, direction, lateral_range in rays:
            if len(poles) == n_target:
                break

            _append_anchored_pole(
                rng,
                wps,
                wps_cm,
                corridor_cm,
                poles,
                poles_cm,
                anchor,
                direction,
                (3.08, 3.35),
                lateral_range,
                min_wp_cm=308,
            )

        return poles

    # Rotor probe. Alternate lateral signs across successive outgoing rays.
    # The actual distance to the entire polyline is checked after rounding.
    sign = rng.choice((-1.0, 1.0))

    rays_rotor = [
        (wps[i], wps[i + 1])
        for i in range(len(wps) - 1)
    ]

    rays_rotor.extend(
        (wps[i], wps[i - 1])
        for i in range(1, len(wps) - 1)
    )

    for i, (anchor, direction) in enumerate(rays_rotor):
        if len(poles) == n_target:
            break

        preferred_sign = sign if i % 2 == 0 else -sign

        for side in (preferred_sign, -preferred_sign):
            lateral_range = (
                (0.29, 0.41)
                if side > 0.0
                else (-0.41, -0.29)
            )

            accepted = _append_anchored_pole(
                rng,
                wps,
                wps_cm,
                corridor_cm,
                poles,
                poles_cm,
                anchor,
                direction,
                (3.08, 3.35),
                lateral_range,
                min_wp_cm=308,
                lateral_band=(0.28, 0.42),
            )

            if accepted:
                break

    return poles


# ---------------------------------------------------------------------------
# Exact twenty-slot portfolio specification
# ---------------------------------------------------------------------------

def _spec(
    name: str,
    *,
    mode: str,
    cw: Parameter,
    den: Parameter,
    wind: Parameter,
    vel: Parameter,
    alt: Parameter,
    vox: float,
    n_wp: int,
    legs: Range,
    turns: Range,
    first: Range | None = None,
    nP: int | tuple[int, int] = 0,
    pR: float = 0.020,
    pH: Parameter = 5.0,
    min_wp_dist: float = 4.8,
) -> SlotSpec:
    return {
        "name": name,
        "band": "tight" if name.startswith("T") else "wide",
        "mode": mode,
        "cw": cw,
        "den": den,
        "wind": wind,
        "vel": vel,
        "alt": alt,
        "vox": vox,
        "n_wp": n_wp,
        "leg_range": legs,
        "turn_range": turns,
        "first_leg_range": first,
        "nP": nP,
        "pR": pR,
        "pH": pH,
        "min_wp_dist": min_wp_dist,
    }


SLOT_SPECS: tuple[SlotSpec, ...] = (
    # ------------------------------------------------------------------
    # Tight band
    # ------------------------------------------------------------------
    _spec(
        "T01_tree_turn_canopy",
        mode="tree_turn",
        cw=2.0,
        den=(0.112, 0.120),
        wind=(6.8, 7.9),
        vel=(2.65, 3.10),
        alt=(3.65, 3.98),
        vox=0.10,
        n_wp=6,
        legs=(9.0, 16.0),
        turns=(132.0, 156.0),
        first=(8.6, 11.5),
        nP=0,
    ),
    _spec(
        "T02_tree_leg_corridor",
        mode="tree_leg",
        cw=2.0,
        den=(0.106, 0.118),
        wind=(5.8, 7.2),
        vel=(2.85, 3.25),
        alt=(3.45, 3.88),
        vox=0.10,
        n_wp=4,
        legs=(16.0, 24.0),
        turns=(65.0, 145.0),
        nP=0,
    ),
    _spec(
        "T03_tree_dual_reinforce",
        mode="tree_dual",
        cw=2.0,
        den=(0.110, 0.120),
        wind=(7.0, 8.0),
        vel=(1.65, 2.25),
        alt=(3.55, 3.95),
        vox=0.15,
        n_wp=5,
        legs=(13.0, 21.0),
        turns=(82.0, 151.0),
        first=(9.0, 12.0),
        nP=0,
    ),
    _spec(
        "T04_pole_turn_blindspot_A",
        mode="pole_turn",
        cw=(4.10, 4.45),
        den=(0.012, 0.020),
        wind=(0.3, 1.5),
        vel=(3.48, 3.50),
        alt=(3.30, 3.75),
        vox=0.20,
        n_wp=5,
        legs=(12.0, 18.0),
        turns=(132.0, 146.0),
        nP=(4, 5),
        pR=0.020,
        pH=5.0,
    ),
    _spec(
        "T05_pole_turn_blindspot_B",
        mode="pole_turn",
        cw=(3.70, 4.35),
        den=(0.014, 0.024),
        wind=(2.4, 3.8),
        vel=(3.46, 3.50),
        alt=(2.25, 2.85),
        vox=0.20,
        n_wp=4,
        legs=(12.0, 18.0),
        turns=(132.0, 146.0),
        nP=(4, 5),
        pR=0.020,
        pH=4.8,
    ),
    _spec(
        "T06_pole_leg_centerline_A",
        mode="pole_leg",
        cw=(4.00, 4.48),
        den=(0.012, 0.019),
        wind=(0.1, 0.8),
        vel=(3.48, 3.50),
        alt=(2.40, 3.05),
        vox=0.20,
        n_wp=3,
        legs=(20.0, 28.0),
        turns=(65.0, 145.0),
        nP=(4, 5),
        pR=0.020,
        pH=5.0,
        min_wp_dist=5.0,
    ),
    _spec(
        "T07_pole_leg_centerline_B",
        mode="pole_leg",
        cw=(3.30, 4.20),
        den=(0.015, 0.025),
        wind=(1.8, 3.2),
        vel=(3.45, 3.50),
        alt=(1.65, 2.25),
        vox=0.18,
        n_wp=4,
        legs=(16.0, 24.0),
        turns=(65.0, 145.0),
        nP=4,
        pR=0.022,
        pH=4.5,
        min_wp_dist=4.8,
    ),
    _spec(
        "T08_terrain_turn_pitchdown",
        mode="terrain_turn",
        cw=(4.20, 4.48),
        den=(0.032, 0.050),
        wind=(0.0, 0.2),
        vel=(3.46, 3.50),
        alt=(0.50, 0.54),
        vox=0.20,
        n_wp=3,
        legs=(12.0, 18.0),
        turns=(132.0, 146.0),
        nP=4,
        pR=0.020,
        pH=(1.0, 1.4),
    ),
    _spec(
        "T09_terrain_leg_skimming",
        mode="terrain_leg",
        cw=(4.10, 4.48),
        den=(0.038, 0.056),
        wind=(0.1, 0.3),
        vel=(3.46, 3.50),
        alt=(0.56, 0.60),
        vox=0.20,
        n_wp=4,
        legs=(13.0, 22.0),
        turns=(70.0, 145.0),
        first=(18.0, 25.0),
        nP=4,
        pR=0.020,
        pH=(1.8, 2.3),
        min_wp_dist=4.8,
    ),
    _spec(
        "T10_terrain_rotor_bank_probe",
        mode="terrain_rotor",
        cw=(4.25, 4.48),
        den=(0.030, 0.048),
        wind=(7.7, 8.0),
        vel=(3.48, 3.50),
        alt=(0.50, 0.52),
        vox=0.20,
        n_wp=5,
        legs=(10.0, 16.0),
        turns=(148.0, 158.0),
        nP=4,
        pR=0.020,
        pH=(1.6, 2.2),
    ),

    # ------------------------------------------------------------------
    # Wide band
    # ------------------------------------------------------------------
    _spec(
        "W01_tree_turn_boundary",
        mode="tree_turn",
        cw=(4.51, 4.54),
        den=(0.116, 0.120),
        wind=(7.7, 8.0),
        vel=(2.40, 2.80),
        alt=(3.90, 4.00),
        vox=0.10,
        n_wp=6,
        legs=(9.0, 16.0),
        turns=(135.0, 156.0),
        nP=0,
    ),
    _spec(
        "W02_tree_leg_boundary",
        mode="tree_leg",
        cw=(4.52, 4.56),
        den=(0.112, 0.120),
        wind=(7.4, 8.0),
        vel=(2.35, 2.75),
        alt=(3.80, 4.00),
        vox=0.10,
        n_wp=4,
        legs=(16.0, 24.0),
        turns=(65.0, 145.0),
        nP=0,
    ),
    _spec(
        "W03_tree_dual_boundary",
        mode="tree_dual",
        cw=(4.53, 4.58),
        den=(0.115, 0.120),
        wind=(7.5, 8.0),
        vel=(1.45, 1.95),
        alt=(3.82, 4.00),
        vox=0.12,
        n_wp=5,
        legs=(13.0, 21.0),
        turns=(82.0, 151.0),
        first=(9.0, 12.0),
        nP=0,
    ),
    _spec(
        "W04_pole_turn_wide_A",
        mode="pole_turn",
        cw=(10.8, 12.0),
        den=(0.012, 0.018),
        wind=(0.2, 1.2),
        vel=(3.48, 3.50),
        alt=(3.40, 3.85),
        vox=0.20,
        n_wp=5,
        legs=(12.0, 18.0),
        turns=(132.0, 146.0),
        nP=6,
        pR=0.020,
        pH=5.0,
    ),
    _spec(
        "W05_pole_turn_wide_B",
        mode="pole_turn",
        cw=(4.55, 5.40),
        den=(0.045, 0.068),
        wind=(2.2, 3.6),
        vel=(3.46, 3.50),
        alt=(2.20, 2.85),
        vox=0.20,
        n_wp=4,
        legs=(12.0, 18.0),
        turns=(132.0, 146.0),
        nP=5,
        pR=0.020,
        pH=4.8,
    ),
    _spec(
        "W06_pole_leg_wide_A",
        mode="pole_leg",
        cw=(11.0, 12.0),
        den=(0.012, 0.018),
        wind=(0.0, 0.5),
        vel=(3.48, 3.50),
        alt=(2.15, 2.80),
        vox=0.20,
        n_wp=3,
        legs=(22.0, 30.0),
        turns=(65.0, 145.0),
        nP=6,
        pR=0.020,
        pH=5.0,
        min_wp_dist=5.0,
    ),
    _spec(
        "W07_pole_leg_wide_B",
        mode="pole_leg",
        cw=(4.60, 5.80),
        den=(0.042, 0.065),
        wind=(1.8, 3.4),
        vel=(3.46, 3.50),
        alt=(1.55, 2.15),
        vox=0.20,
        n_wp=4,
        legs=(16.0, 24.0),
        turns=(65.0, 145.0),
        nP=5,
        pR=0.020,
        pH=5.0,
        min_wp_dist=4.8,
    ),
    _spec(
        "W08_terrain_turn_wide",
        mode="terrain_turn",
        cw=(8.0, 11.2),
        den=(0.018, 0.036),
        wind=(0.0, 0.2),
        vel=(3.46, 3.50),
        alt=(0.50, 0.54),
        vox=0.20,
        n_wp=3,
        legs=(12.0, 18.0),
        turns=(132.0, 146.0),
        nP=4,
        pR=0.020,
        pH=(1.0, 1.4),
    ),
    _spec(
        "W09_terrain_leg_wide",
        mode="terrain_leg",
        cw=(7.0, 10.5),
        den=(0.022, 0.042),
        wind=(0.1, 0.3),
        vel=(3.46, 3.50),
        alt=(0.56, 0.60),
        vox=0.20,
        n_wp=4,
        legs=(13.0, 22.0),
        turns=(70.0, 145.0),
        first=(18.0, 26.0),
        nP=4,
        pR=0.020,
        pH=(1.8, 2.3),
        min_wp_dist=4.8,
    ),
    _spec(
        "W10_terrain_rotor_wide_probe",
        mode="terrain_rotor",
        cw=(4.62, 5.20),
        den=(0.030, 0.048),
        wind=(7.7, 8.0),
        vel=(3.48, 3.50),
        alt=(0.50, 0.52),
        vox=0.20,
        n_wp=5,
        legs=(10.0, 16.0),
        turns=(148.0, 158.0),
        nP=4,
        pR=0.020,
        pH=(1.6, 2.2),
    ),
)


# ---------------------------------------------------------------------------
# Quantized parameter sampling and exact slot membership
# ---------------------------------------------------------------------------

def _parameter_limits(
    parameter: Parameter,
    digits: int,
) -> tuple[int, int]:
    scale = 10**digits

    if isinstance(parameter, (tuple, list)):
        low, high = parameter
    else:
        low = high = parameter

    return int(round(low * scale)), int(round(high * scale))


def _sample_parameter(
    rng: random.Random,
    parameter: Parameter,
    digits: int,
) -> float:
    """Sample uniformly from the inclusive decimal grid."""
    low, high = _parameter_limits(parameter, digits)

    if low > high:
        raise ValueError("Empty quantized parameter interval")

    value = low if low == high else rng.randint(low, high)
    return value / (10**digits)


def _parameter_contains(
    value: float,
    parameter: Parameter,
    digits: int,
) -> bool:
    low, high = _parameter_limits(parameter, digits)
    scaled = int(round(value * (10**digits)))
    return low <= scaled <= high


def _sample_pole_count(
    rng: random.Random,
    spec: SlotSpec,
) -> int:
    count = spec["nP"]

    if isinstance(count, tuple):
        return rng.randint(count[0], count[1])

    return count


def _place_for_spec(
    rng: random.Random,
    spec: SlotSpec,
    patrol: Patrol,
    corridor: float,
    n_target: int,
) -> Patrol:
    if n_target == 0:
        return []

    mode = spec["mode"]

    if mode == "pole_turn":
        return place_turn_trap_poles(
            rng,
            patrol,
            corridor,
            n_target,
            include_w0=True,
        )

    if mode == "pole_leg":
        return place_leg_trap_poles(
            rng,
            patrol,
            corridor,
            n_target,
            min_wp_dist=spec["min_wp_dist"],
            staggered_gate=True,
        )

    if mode.startswith("terrain_"):
        return place_low_alt_disturbance_poles(
            rng,
            patrol,
            corridor,
            n_target,
            phase=mode.removeprefix("terrain_"),
        )

    raise ValueError(f"Unsupported pole placement mode {mode!r}")


def _slot_conforms(spec: SlotSpec, cand: Scenario) -> bool:
    """Verify recipe-specific constraints in addition to global validity."""
    obstacle = cand["obstacle"]
    patrol = cand["patrol"]
    poles = obstacle["xy"]

    for field, spec_field, digits in (
        ("density", "den", 4),
        ("corridor", "cw", 2),
        ("ego_max_vel", "vel", 2),
        ("wind", "wind", 2),
        ("alt", "alt", 3),
        ("voxel", "vox", 2),
    ):
        if not _parameter_contains(cand[field], spec[spec_field], digits):
            return False

    if not _parameter_contains(obstacle["radius"], spec["pR"], 3):
        return False

    if not _parameter_contains(obstacle["height"], spec["pH"], 2):
        return False

    if (cand["corridor"] <= BAND_CUT) != (spec["band"] == "tight"):
        return False

    if len(patrol) != spec["n_wp"]:
        return False

    if not _matches_route_preferences(
        patrol,
        spec["leg_range"],
        spec["turn_range"],
        spec["first_leg_range"],
    ):
        return False

    count = spec["nP"]

    if isinstance(count, tuple):
        if not count[0] <= len(poles) <= count[1]:
            return False
    elif len(poles) != count:
        return False

    mode = spec["mode"]

    if mode.startswith("tree_"):
        return not poles

    patrol_cm = [_point_cm(w) for w in patrol]
    poles_cm = [_point_cm(p) for p in poles]

    if mode == "pole_turn":
        # The launch waypoint and every interior turn must have a pole.
        for anchor in patrol_cm[:-1]:
            if not any(
                305**2 <= _dist2_cm(p, anchor) <= 316**2
                for p in poles_cm
            ):
                return False

        for point, point_cm in zip(poles, poles_cm):
            nearest2 = min(_dist2_cm(point_cm, w) for w in patrol_cm)

            if not 305**2 <= nearest2 <= 316**2:
                return False

            if _polyline_dist(point, patrol) > 0.040:
                return False

    elif mode in {"pole_leg", "terrain_leg"}:
        minimum_cm = _cm(spec["min_wp_dist"])

        for point_cm in poles_cm:
            if any(
                _dist2_cm(point_cm, w) < minimum_cm**2
                for w in patrol_cm
            ):
                return False

    elif mode == "terrain_turn":
        for point_cm in poles_cm:
            if not any(
                308**2 <= _dist2_cm(point_cm, w) <= 335**2
                for w in patrol_cm[:2]
            ):
                return False

        for anchor in patrol_cm[:2]:
            if not any(
                308**2 <= _dist2_cm(point_cm, anchor) <= 335**2
                for point_cm in poles_cm
            ):
                return False

    elif mode == "terrain_rotor":
        for point in poles:
            if not 0.28 <= _polyline_dist(point, patrol) <= 0.42:
                return False

    else:
        return False

    return True


def _make_candidate(
    rng: random.Random,
    spec: SlotSpec,
    scenario_id: str,
) -> Scenario:
    """Construct one complete, strictly valid, slot-conforming candidate."""
    area = _sample_parameter(rng, AREA_SAFE, 1)
    corridor = _sample_parameter(rng, spec["cw"], 2)
    n_target = _sample_pole_count(rng, spec)

    candidate: Scenario = {
        "id": scenario_id,
        "seed": rng.randint(1, 100000),
        "density": _sample_parameter(rng, spec["den"], 4),
        "area": area,
        "corridor": corridor,
        "ego_max_vel": _sample_parameter(rng, spec["vel"], 2),
        "wind": _sample_parameter(rng, spec["wind"], 2),
        "alt": _sample_parameter(rng, spec["alt"], 3),
        "voxel": _sample_parameter(rng, spec["vox"], 2),
        "patrol": [],
        "obstacle": {
            "type": "poles",
            "xy": [],
            "radius": _sample_parameter(rng, spec["pR"], 3),
            "height": _sample_parameter(rng, spec["pH"], 2),
        },
        "stratum": spec["name"],
        "turn_total_deg": 0.0,
        "generator": GENERATOR,
    }

    last_error = "No compatible route and pole placement"

    for attempt in range(MAX_PLACEMENT_ATTEMPTS + 1):
        if attempt == MAX_PLACEMENT_ATTEMPTS:
            # The fixed alternating route leaves room for every requested
            # pole count, including five poles on a four-waypoint route.
            patrol = _fixed_route(
                spec["n_wp"],
                area,
                spec["leg_range"],
                spec["turn_range"],
                spec["first_leg_range"],
            )
        else:
            orientation = rng.uniform(-180.0, 180.0)

            patrol = build_structured_route(
                rng,
                spec["n_wp"],
                area,
                spec["leg_range"],
                spec["turn_range"],
                first_leg_range=spec["first_leg_range"],
                orientation_bias=orientation,
            )

        poles = _place_for_spec(
            rng,
            spec,
            patrol,
            corridor,
            n_target,
        )

        if len(poles) != n_target:
            last_error = (
                f"Placed {len(poles)} poles, required {n_target}"
            )
            continue

        candidate["patrol"] = patrol
        candidate["obstacle"]["xy"] = poles

        candidate["turn_total_deg"] = round(
            math.fsum(turns_deg(patrol)),
            2,
        )

        valid, reason = check_scenario_strict(candidate)

        if not valid:
            last_error = reason
            continue

        if not _slot_conforms(spec, candidate):
            last_error = "Candidate violates its slot-specific constraints"
            continue

        return candidate

    raise RuntimeError(
        f"Constructive fallback failed for {spec['name']}: {last_error}"
    )


# ---------------------------------------------------------------------------
# Seedless recipe identity
# ---------------------------------------------------------------------------

def _recipe_key(cand: Scenario) -> tuple[Any, ...]:
    """Canonical physical recipe, excluding id, seed, and all metadata.

    Pole ordering is also ignored so that reordering identical obstacles
    cannot create artificial recipe diversity.
    """
    obstacle = cand["obstacle"]

    return (
        int(round(cand["density"] * 10000)),
        int(round(cand["area"] * 10)),
        _cm(cand["corridor"]),
        _cm(cand["ego_max_vel"]),
        _cm(cand["wind"]),
        int(round(cand["alt"] * 1000)),
        _cm(cand["voxel"]),
        tuple(_point_cm(p) for p in cand["patrol"]),
        obstacle["type"],
        int(round(obstacle["radius"] * 1000)),
        _cm(obstacle["height"]),
        tuple(sorted(_point_cm(p) for p in obstacle["xy"])),
    )


def _grid_values(parameter: Parameter, digits: int) -> range:
    low, high = _parameter_limits(parameter, digits)
    return range(low, high + 1)


def _ensure_unique_candidate(
    spec: SlotSpec,
    candidate: Scenario,
    chosen_keys: set[tuple[Any, ...]],
    batch_keys: set[tuple[Any, ...]],
) -> tuple[Scenario, tuple[Any, ...]]:
    """Resolve physical recipe collisions using exact in-slot grid values.

    Normal generation takes the constant-time fast path. The deterministic
    fallback first enumerates scalar variants, then expands the translation
    space of the rounded route and all its poles together.
    """
    key = _recipe_key(candidate)

    if key not in chosen_keys and key not in batch_keys:
        return candidate, key

    patrol_cm = [_point_cm(p) for p in candidate["patrol"]]
    poles_cm = [_point_cm(p) for p in candidate["obstacle"]["xy"]]

    density_values = _grid_values(spec["den"], 4)
    altitude_values = _grid_values(spec["alt"], 3)
    speed_values = _grid_values(spec["vel"], 2)
    wind_values = _grid_values(spec["wind"], 2)
    corridor_values = _grid_values(spec["cw"], 2)
    height_values = _grid_values(spec["pH"], 2)

    # Start with the original area, then try every other safe area.
    original_area = int(round(candidate["area"] * 10))

    area_values = itertools.chain(
        (original_area,),
        (area for area in range(260, 199, -1) if area != original_area),
    )

    for area_grid in area_values:
        area_cm = area_grid * 10
        wp_limit = area_cm - 315
        pole_limit = area_cm - 10

        tx_low = max(-wp_limit - p[0] for p in patrol_cm)
        tx_high = min(wp_limit - p[0] for p in patrol_cm)

        ty_low = max(-wp_limit - p[1] for p in patrol_cm)
        ty_high = min(wp_limit - p[1] for p in patrol_cm)

        if poles_cm:
            tx_low = max(
                tx_low,
                max(-pole_limit - p[0] for p in poles_cm),
            )
            tx_high = min(
                tx_high,
                min(pole_limit - p[0] for p in poles_cm),
            )
            ty_low = max(
                ty_low,
                max(-pole_limit - p[1] for p in poles_cm),
            )
            ty_high = min(
                ty_high,
                min(pole_limit - p[1] for p in poles_cm),
            )

        if tx_low > tx_high or ty_low > ty_high:
            continue

        translations = itertools.chain(
            ((0, 0),)
            if tx_low <= 0 <= tx_high and ty_low <= 0 <= ty_high
            else (),
            (
                (tx, ty)
                for tx in range(tx_low, tx_high + 1)
                for ty in range(ty_low, ty_high + 1)
                if tx != 0 or ty != 0
            ),
        )

        for tx, ty in translations:
            candidate["area"] = area_grid / 10.0

            candidate["patrol"] = [
                _from_cm((x + tx, y + ty))
                for x, y in patrol_cm
            ]

            candidate["obstacle"]["xy"] = [
                _from_cm((x + tx, y + ty))
                for x, y in poles_cm
            ]

            for density, altitude, speed, wind, corridor, height in (
                itertools.product(
                    density_values,
                    altitude_values,
                    speed_values,
                    wind_values,
                    corridor_values,
                    height_values,
                )
            ):
                candidate["density"] = density / 10000.0
                candidate["alt"] = altitude / 1000.0
                candidate["ego_max_vel"] = speed / 100.0
                candidate["wind"] = wind / 100.0
                candidate["corridor"] = corridor / 100.0
                candidate["obstacle"]["height"] = height / 100.0

                key = _recipe_key(candidate)

                if key in chosen_keys or key in batch_keys:
                    continue

                valid, _ = check_scenario_strict(candidate)

                if valid and _slot_conforms(spec, candidate):
                    return candidate, key

    raise RuntimeError(
        f"Exhausted the quantized recipe space for {spec['name']}"
    )


# ---------------------------------------------------------------------------
# Physics-surrogate scoring
# ---------------------------------------------------------------------------

def _mean(values: Sequence[float]) -> float:
    if not values:
        return 0.0

    return math.fsum(values) / len(values)


def _regime_rate(
    priors: Mapping[str, Any],
    regime_name: str,
) -> float:
    regimes = priors.get("empirical_regimes", {})
    regime = regimes.get(regime_name, {})

    return float(
        regime.get(
            "rate",
            DEFAULT_PRIORS["empirical_regimes"][regime_name]["rate"],
        )
    )


def _coupling(
    priors: Mapping[str, Any],
    name: str,
) -> float:
    coupling = priors.get("co_strike_coupling", {})

    return float(
        coupling.get(
            name,
            DEFAULT_PRIORS["co_strike_coupling"][name],
        )
    )


def physics_trigger_score(
    slot_spec: SlotSpec,
    cand: Scenario,
    priors: Mapping[str, Any] | None = None,
) -> float:
    """Evaluate the candidate's mechanism-specific physics surrogate.

    The returned value is a ranking score. Its weights combine analytical
    geometry with the supplied regime rates and co-strike observations.
    """
    if priors is None:
        priors = DEFAULT_PRIORS

    constants = priors.get("physics_constants", {})
    defaults = DEFAULT_PRIORS["physics_constants"]

    swept_radius = float(
        constants.get("swept_radius_m", defaults["swept_radius_m"])
    )
    turn_radius = float(
        constants.get("turn_phase_radius_m", defaults["turn_phase_radius_m"])
    )
    blind_threshold = float(
        constants.get(
            "voxel_blind_ratio_min",
            defaults["voxel_blind_ratio_min"],
        )
    )
    ground_filter = float(
        constants.get(
            "nvblox_ground_filter_m",
            defaults["nvblox_ground_filter_m"],
        )
    )

    capture_window = constants.get(
        "pole_turn_capture_window_m",
        defaults["pole_turn_capture_window_m"],
    )

    mode = slot_spec["mode"]
    tight = cand["corridor"] <= BAND_CUT

    patrol = cand["patrol"]
    obstacle = cand["obstacle"]
    poles = obstacle["xy"]

    density = cand["density"]
    corridor = cand["corridor"]
    velocity = cand["ego_max_vel"]
    altitude = cand["alt"]
    wind = cand["wind"]
    voxel = cand["voxel"]

    lengths = _leg_lengths(patrol)
    angles = turns_deg(patrol)

    mean_turn = _mean(angles)
    mean_leg = _mean(lengths)

    speed_factor = _unit(velocity / 3.5)
    wind_factor = _unit(wind / 8.0)
    sharpness = _unit((mean_turn - 75.0) / 83.0)
    long_leg = _unit((mean_leg - 8.3) / (30.0 - 8.3))

    if mode.startswith("tree_"):
        regime = (
            "tight_canopy_tree"
            if tight
            else "wide_boundary_tree"
        )

        rate = _regime_rate(priors, regime)

        # Higher foliage density and altitude increase canopy exposure.
        # Wider corridors reduce immediate boundary encroachment.
        encroachment = density * altitude / corridor
        canopy = _unit(encroachment / 0.24)

        # A slower vehicle accumulates more lateral wind displacement
        # during a given traversal distance.
        drift = _unit(wind_factor * (2.5 / velocity))

        turn_coupling = _coupling(priors, "tree_turn_dual_ratio")
        leg_coupling = _coupling(priors, "tree_leg_dual_ratio")

        if mode == "tree_turn":
            exposure = (
                0.55 * sharpness
                + 0.25 * _unit(len(angles) / 4.0)
                + 0.20 * _unit((14.0 - lengths[0]) / 5.7)
            )

            dual_ratio = turn_coupling

        elif mode == "tree_leg":
            exposure = (
                0.65 * long_leg
                + 0.35 * speed_factor
            )

            dual_ratio = leg_coupling

        else:
            leg_variation = _unit(
                (max(lengths) - min(lengths)) / 12.0
            )

            exposure = (
                0.35 * sharpness
                + 0.30 * long_leg
                + 0.35 * leg_variation
            )

            dual_ratio = 0.5 * (turn_coupling + leg_coupling)

        trigger = (
            0.47 * canopy
            + 0.22 * drift
            + 0.20 * exposure
            + 0.11 * wind_factor
        )

        return trigger * (0.72 + 0.28 * rate) * (1.0 + 0.12 * dual_ratio)

    if not poles:
        return 0.0

    blind_ratio = voxel / (2.0 * obstacle["radius"])
    blind = _unit(blind_ratio / blind_threshold)

    lateral_distances = [
        _polyline_dist(p, patrol)
        for p in poles
    ]

    nearest_wp_distances = [
        min(math.dist(p, w) for w in patrol)
        for p in poles
    ]

    # Smooth centreline proximity, equal to one at the nominal centreline.
    near = _mean(
        [
            _unit(1.0 - (distance / swept_radius) ** 2)
            for distance in lateral_distances
        ]
    )

    turn_capture = _mean(
        [
            1.0 if distance - swept_radius <= turn_radius else 0.0
            for distance in nearest_wp_distances
        ]
    )

    leg_capture = _mean(
        [
            1.0 if distance >= 4.8 else 0.0
            for distance in nearest_wp_distances
        ]
    )

    turn_accuracy = _mean(
        [
            _unit(1.0 - abs(distance - 3.08) / 0.24)
            for distance in nearest_wp_distances
        ]
    )

    calibrated_window = _mean(
        [
            1.0 if capture_window[0] <= distance <= capture_window[1] else 0.0
            for distance in nearest_wp_distances
        ]
    )

    midleg_margin = _mean(
        [
            _unit((distance - 4.8) / 4.0)
            for distance in nearest_wp_distances
        ]
    )

    pole_coverage = _unit(len(poles) / 5.0)

    if mode.startswith("pole_"):
        regime = (
            "thin_pole_fast_tight"
            if tight
            else "thin_pole_fast_wide"
        )

        rate = _regime_rate(priors, regime)

        height_coverage = _unit(
            (obstacle["height"] - altitude + swept_radius)
            / (2.0 * swept_radius)
        )

        if mode == "pole_turn":
            capture = (
                0.45 * turn_capture
                + 0.35 * turn_accuracy
                + 0.20 * calibrated_window
            )

            topology = sharpness
            dual_ratio = _coupling(priors, "pole_turn_dual_ratio")

        else:
            capture = (
                0.75 * leg_capture
                + 0.25 * midleg_margin
            )

            topology = long_leg
            dual_ratio = _coupling(priors, "pole_leg_dual_ratio")

        trigger = (
            0.23 * blind
            + 0.23 * near
            + 0.23 * capture
            + 0.11 * speed_factor
            + 0.08 * pole_coverage
            + 0.06 * height_coverage
            + 0.06 * topology
        )

        return trigger * (0.72 + 0.28 * rate) * (1.0 + 0.12 * dual_ratio)

    # Terrain susceptibility increases with low commanded altitude, speed,
    # coarse mapping voxels, and reduced clearance above the ground filter.
    terrain_drop = max(0.0, 0.65 - altitude) * velocity * voxel
    drop_score = _unit(terrain_drop / (0.15 * 3.5 * 0.20))

    clearance = max(0.0, altitude - ground_filter)
    filter_proximity = _unit(1.0 - clearance / 0.35)

    coarse_rate = _regime_rate(
        priors,
        "low_alt_terrain_coarse_voxel",
    )
    fast_rate = _regime_rate(
        priors,
        "low_alt_terrain_fast",
    )

    if mode == "terrain_turn":
        rate = 0.65 * coarse_rate + 0.35 * fast_rate

        phase_score = (
            0.50 * turn_capture
            + 0.25 * turn_accuracy
            + 0.25 * sharpness
        )

        trigger = (
            0.34 * drop_score
            + 0.17 * filter_proximity
            + 0.18 * phase_score
            + 0.12 * near
            + 0.08 * blind
            + 0.06 * speed_factor
            + 0.05 * (1.0 - wind_factor)
        )

    elif mode == "terrain_leg":
        rate = 0.50 * coarse_rate + 0.50 * fast_rate

        phase_score = (
            0.55 * leg_capture
            + 0.25 * midleg_margin
            + 0.20 * _unit(lengths[0] / 26.0)
        )

        trigger = (
            0.31 * drop_score
            + 0.15 * filter_proximity
            + 0.22 * phase_score
            + 0.13 * near
            + 0.08 * blind
            + 0.07 * speed_factor
            + 0.04 * (1.0 - wind_factor)
        )

    elif mode == "terrain_rotor":
        rate = _regime_rate(
            priors,
            "low_alt_terrain_wind_probe",
        )

        lateral_accuracy = _mean(
            [
                _unit(1.0 - abs(distance - 0.35) / 0.10)
                for distance in lateral_distances
            ]
        )

        extreme_turn = _unit((mean_turn - 145.0) / 13.0)

        bank_exposure = (
            0.40 * wind_factor
            + 0.32 * extreme_turn
            + 0.28 * lateral_accuracy
        )

        trigger = (
            0.30 * drop_score
            + 0.15 * filter_proximity
            + 0.30 * bank_exposure
            + 0.10 * speed_factor
            + 0.08 * blind
            + 0.07 * turn_capture
        )

    else:
        raise ValueError(f"Unsupported candidate scoring mode {mode!r}")

    return trigger * (0.72 + 0.28 * rate)


# ---------------------------------------------------------------------------
# Incremental input and topology diversity
# ---------------------------------------------------------------------------

def _input_vector(cand: Scenario) -> tuple[float, ...]:
    """Normalize the five input factors against their official ranges."""
    result: list[float] = []

    for field in INPUT_FACTORS:
        low, high, _ = BOUNDS[field]
        result.append((cand[field] - low) / (high - low))

    return tuple(result)


def _topology_vector(cand: Scenario) -> tuple[float, ...]:
    """Represent initial heading and normalized route centroid."""
    patrol = cand["patrol"]

    a = patrol[0]
    b = patrol[1]

    dx = b[0] - a[0]
    dy = b[1] - a[1]

    length = math.hypot(dx, dy)

    cx = math.fsum(p[0] for p in patrol) / len(patrol)
    cy = math.fsum(p[1] for p in patrol) / len(patrol)

    max_centroid = AREA_SAFE[1] - WP_BOUNDARY_MARGIN

    return (
        dx / length,
        dy / length,
        cx / max_centroid,
        cy / max_centroid,
    )


class _VectorMoments:
    """Sufficient statistics for exact marginal squared-distance spread."""

    __slots__ = ("count", "sums", "sum_norm2")

    def __init__(self, dimension: int) -> None:
        self.count = 0
        self.sums = [0.0] * dimension
        self.sum_norm2 = 0.0

    def add(self, vector: Sequence[float]) -> None:
        self.count += 1

        for i, value in enumerate(vector):
            self.sums[i] += value

        self.sum_norm2 += math.fsum(v * v for v in vector)

    def rms_separation(
        self,
        vector: Sequence[float],
        max_distance2: float,
    ) -> float:
        """Normalized RMS distance from vector to all stored observations.

        The identity

            sum ||x - y_i||²
              = n ||x||² - 2 x dot sum(y_i) + sum ||y_i||²

        avoids a linear scan of the previously selected portfolio.
        """
        if self.count == 0:
            return 0.0

        norm2 = math.fsum(v * v for v in vector)
        dot = math.fsum(v * s for v, s in zip(vector, self.sums))

        mean_distance2 = (
            norm2
            - 2.0 * dot / self.count
            + self.sum_norm2 / self.count
        )

        return _unit(
            math.sqrt(max(0.0, mean_distance2) / max_distance2)
        )


class _PortfolioSpread:
    """Incremental statistics used by the greedy portfolio optimizer."""

    __slots__ = ("inputs", "topology")

    def __init__(self) -> None:
        self.inputs = _VectorMoments(5)
        self.topology = _VectorMoments(4)

    def add(self, candidate: Scenario) -> None:
        self.inputs.add(_input_vector(candidate))
        self.topology.add(_topology_vector(candidate))

    def bonuses(self, candidate: Scenario) -> tuple[float, float]:
        input_bonus = self.inputs.rms_separation(
            _input_vector(candidate),
            max_distance2=5.0,
        )

        # Unit heading vectors have maximum squared separation 4.
        # Two centroid coordinates in [-1, 1] contribute at most 8.
        topology_bonus = self.topology.rms_separation(
            _topology_vector(candidate),
            max_distance2=12.0,
        )

        return input_bonus, topology_bonus


def _spread_from_chosen(
    chosen_so_far: Sequence[Scenario] | _PortfolioSpread,
) -> _PortfolioSpread:
    if isinstance(chosen_so_far, _PortfolioSpread):
        return chosen_so_far

    spread = _PortfolioSpread()

    for previous in chosen_so_far:
        spread.add(previous)

    return spread


def input_div_bonus(
    cand: Scenario,
    chosen_so_far: Sequence[Scenario] | _PortfolioSpread,
) -> float:
    """Marginal five-factor input diversity contribution."""
    spread = _spread_from_chosen(chosen_so_far)

    return spread.inputs.rms_separation(
        _input_vector(cand),
        max_distance2=5.0,
    )


def topology_div_bonus(
    cand: Scenario,
    chosen_so_far: Sequence[Scenario] | _PortfolioSpread,
) -> float:
    """Marginal initial-heading and patrol-centroid diversity contribution."""
    spread = _spread_from_chosen(chosen_so_far)

    return spread.topology.rms_separation(
        _topology_vector(cand),
        max_distance2=12.0,
    )


def score_candidate(
    slot_spec: SlotSpec,
    cand: Scenario,
    chosen_so_far: Sequence[Scenario] | _PortfolioSpread,
    priors: Mapping[str, Any] | None = None,
) -> float:
    """Combine physics exposure with marginal input and topology diversity.

    Physics receives the largest weight. Diversity terms select complementary
    candidates within the slot's fixed physical regime.
    """
    trigger = physics_trigger_score(slot_spec, cand, priors)

    spread = _spread_from_chosen(chosen_so_far)
    input_bonus, topology_bonus = spread.bonuses(cand)

    return (
        0.76 * trigger
        + 0.15 * input_bonus
        + 0.09 * topology_bonus
    )


# ---------------------------------------------------------------------------
# Slot scheduling and greedy portfolio optimization
# ---------------------------------------------------------------------------

# For incomplete twenty-slot cycles, expose the principal mechanism families
# early while preserving strict alternation between Tight and Wide.
_PARTIAL_SLOT_ORDER = (
    0,   # tree turn
    3,   # pole turn
    5,   # pole leg
    7,   # terrain turn
    1,   # tree leg
    8,   # terrain leg
    4,   # pole turn reinforcement
    6,   # pole leg reinforcement
    2,   # tree dual reinforcement
    9,   # terrain rotor probe
)


def _slot_schedule(n: int) -> list[SlotSpec]:
    """Return a balanced schedule with every complete cycle using all slots."""
    complete_cycles, remainder = divmod(n, len(SLOT_SPECS))

    result: list[SlotSpec] = []

    for _ in range(complete_cycles):
        result.extend(SLOT_SPECS)

    if remainder:
        partial: list[SlotSpec] = []

        for index in _PARTIAL_SLOT_ORDER:
            partial.append(SLOT_SPECS[index])
            partial.append(SLOT_SPECS[index + 10])

        result.extend(partial[:remainder])

    return result


def _verify_portfolio(
    portfolio: Sequence[Scenario],
    schedule: Sequence[SlotSpec],
) -> None:
    """Final independent verification of every emitted scenario and recipe."""
    if len(portfolio) != len(schedule):
        raise RuntimeError("Portfolio length does not match slot schedule")

    recipes: set[tuple[Any, ...]] = set()
    tight_count = 0

    for i, (candidate, spec) in enumerate(zip(portfolio, schedule)):
        expected_id = f"s{i:03d}"

        if candidate["id"] != expected_id:
            raise RuntimeError(f"Noncontiguous scenario id at index {i}")

        valid, reason = check_scenario_strict(candidate)

        if not valid:
            raise RuntimeError(
                f"Final validation failed for {expected_id}: {reason}"
            )

        if candidate.get("stratum") != spec["name"]:
            raise RuntimeError(f"Wrong stratum for {expected_id}")

        if not _slot_conforms(spec, candidate):
            raise RuntimeError(f"Slot membership failed for {expected_id}")

        key = _recipe_key(candidate)

        if key in recipes:
            raise RuntimeError(f"Duplicate physical recipe at {expected_id}")

        recipes.add(key)

        if candidate["corridor"] <= BAND_CUT:
            tight_count += 1

    expected_tight = (len(portfolio) + 1) // 2

    if tight_count != expected_tight:
        raise RuntimeError(
            f"Band imbalance: got {tight_count} Tight scenarios, "
            f"expected {expected_tight}"
        )

    if len(portfolio) == 20:
        names = {candidate["stratum"] for candidate in portfolio}

        if names != {spec["name"] for spec in SLOT_SPECS}:
            raise RuntimeError("The 20-scenario portfolio is missing a slot")


def generate_portfolio(
    seed: int,
    n: int = 20,
    priors_path: str | None = None,
) -> list[dict]:
    """Generate an optimized, deterministic CanopyStrike27 portfolio.

    Parameters
    ----------
    seed
        Integer generator seed. This initializes the sole master RNG.
        Individual simulator seeds are sampled in [1, 100000].
    n
        Positive number of scenarios. With n=20 all twenty predefined
        slots are represented exactly once. Other sizes use balanced
        complete cycles and a mechanism-diverse partial cycle.
    priors_path
        Optional path to a JSON document containing complete or partial
        calibrated empirical priors.

    Returns
    -------
    list[dict]
        Strictly validated scenarios with contiguous IDs and distinct
        physical recipes, excluding seeds and metadata from identity.

    Determinism
    -----------
    Each slot receives an independent sub-RNG derived from the master RNG.
    Each of its 24 valid candidates also receives an independent sub-RNG.
    Sampling never uses the global random state, wall-clock time, object
    identity, or unordered-container iteration to influence selection.
    """
    if type(seed) is not int:
        raise TypeError("seed must be an integer")

    if type(n) is not int:
        raise TypeError("n must be an integer")

    if n < 1:
        raise ValueError("n must be at least 1")

    priors = _load_priors(priors_path)
    master_rng = random.Random(seed)

    schedule = _slot_schedule(n)

    portfolio: list[Scenario] = []
    chosen_keys: set[tuple[Any, ...]] = set()
    spread = _PortfolioSpread()

    for index, spec in enumerate(schedule):
        scenario_id = f"s{index:03d}"

        slot_rng = random.Random(master_rng.getrandbits(128))

        best_candidate: Scenario | None = None
        best_key: tuple[Any, ...] | None = None
        best_score = -math.inf

        batch_keys: set[tuple[Any, ...]] = set()

        for _ in range(K):
            candidate_rng = random.Random(slot_rng.getrandbits(128))

            candidate = _make_candidate(
                candidate_rng,
                spec,
                scenario_id,
            )

            candidate, key = _ensure_unique_candidate(
                spec,
                candidate,
                chosen_keys,
                batch_keys,
            )

            batch_keys.add(key)

            score = score_candidate(
                spec,
                candidate,
                spread,
                priors,
            )

            if not math.isfinite(score):
                raise RuntimeError(
                    f"Non-finite score for slot {spec['name']}"
                )

            # Stable ties select the earliest sampled candidate.
            if score > best_score:
                best_candidate = candidate
                best_key = key
                best_score = score

        if len(batch_keys) != K:
            raise RuntimeError(
                f"Expected {K} unique candidates for {spec['name']}"
            )

        if best_candidate is None or best_key is None:
            raise RuntimeError(
                f"No valid candidate selected for {spec['name']}"
            )

        portfolio.append(best_candidate)
        chosen_keys.add(best_key)
        spread.add(best_candidate)

    _verify_portfolio(portfolio, schedule)

    return portfolio


# ---------------------------------------------------------------------------
# Optional deterministic regression checks
# ---------------------------------------------------------------------------

def self_test() -> None:
    """Exercise geometry, determinism, scheduling, and strict validation."""
    if not math.isclose(
        seg_dist((1.0, 1.0), (0.0, 0.0), (2.0, 0.0)),
        1.0,
        abs_tol=1e-12,
    ):
        raise RuntimeError("Interior segment projection test failed")

    if not math.isclose(
        seg_dist((3.0, 4.0), (0.0, 0.0), (0.0, 0.0)),
        5.0,
        abs_tol=1e-12,
    ):
        raise RuntimeError("Degenerate segment test failed")

    right_angle = turns_deg(
        [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]]
    )

    if right_angle != [90.0]:
        raise RuntimeError("Heading-change test failed")

    # Exact half-centimetre corridor policy.
    if not _segment_within_corridor_cm(
        (500, 198),
        (0, 0),
        (1000, 0),
        400,
    ):
        raise RuntimeError("Inclusive corridor boundary test failed")

    if _segment_within_corridor_cm(
        (500, 199),
        (0, 0),
        (1000, 0),
        400,
    ):
        raise RuntimeError("Exclusive corridor boundary test failed")

    # Verify every deterministic fallback at the smallest supported area.
    for i, spec in enumerate(SLOT_SPECS):
        route = _fixed_route(
            spec["n_wp"],
            20.0,
            spec["leg_range"],
            spec["turn_range"],
            spec["first_leg_range"],
        )

        if not _matches_route_preferences(
            route,
            spec["leg_range"],
            spec["turn_range"],
            spec["first_leg_range"],
        ):
            raise RuntimeError(
                f"Fallback route violates {spec['name']} preferences"
            )

        count = spec["nP"]
        target = count[1] if isinstance(count, tuple) else count

        minimum_corridor = _parameter_limits(spec["cw"], 2)[0] / 100.0

        for trial in range(8):
            rng = random.Random(1000 * i + trial)

            poles = _place_for_spec(
                rng,
                spec,
                route,
                minimum_corridor,
                target,
            )

            if len(poles) != target:
                raise RuntimeError(
                    f"Fallback placement failed for {spec['name']}"
                )

    first = generate_portfolio(27)
    second = generate_portfolio(27)

    if first != second:
        raise RuntimeError("Generator reproducibility test failed")

    if first == generate_portfolio(28):
        raise RuntimeError("Independent generator seeds yielded identical output")

    for size in (1, 2, 3, 7, 19, 21, 41):
        result = generate_portfolio(27000 + size, n=size)

        if len(result) != size:
            raise RuntimeError(f"Incorrect portfolio size {size}")

        keys = {_recipe_key(candidate) for candidate in result}

        if len(keys) != size:
            raise RuntimeError(f"Recipe uniqueness failed for n={size}")

    # Confirm rejection of malformed and insufficiently rounded inputs.
    malformed = dict(first[0])
    malformed["density"] = 0.11555

    if check_scenario_strict(malformed)[0]:
        raise RuntimeError("Excess density precision was accepted")

    malformed = dict(first[0])
    malformed["unexpected_key"] = True

    if check_scenario_strict(malformed)[0]:
        raise RuntimeError("Unexpected scenario key was accepted")

    malformed = dict(first[0])
    malformed["seed"] = True

    if check_scenario_strict(malformed)[0]:
        raise RuntimeError("Boolean simulator seed was accepted")

    malformed = dict(first[0])
    malformed["patrol"] = [[0.0, 0.0], [8.29, 0.0]]

    if check_scenario_strict(malformed)[0]:
        raise RuntimeError("Undersized patrol leg was accepted")


# ---------------------------------------------------------------------------
# Command-line interface
# ---------------------------------------------------------------------------

def _main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Generate deterministic CanopyStrike27 dual-band "
            "perception-testing scenarios."
        )
    )

    parser.add_argument(
        "--seed",
        type=int,
        default=27,
        help="Master generator seed, default 27",
    )

    parser.add_argument(
        "--n",
        type=int,
        default=20,
        help="Number of scenarios, default 20",
    )

    parser.add_argument(
        "--priors",
        type=str,
        default=None,
        help="Optional calibrated-priors JSON file",
    )

    parser.add_argument(
        "--output",
        "-o",
        type=Path,
        default=None,
        help="Output JSON file, otherwise write to standard output",
    )

    parser.add_argument(
        "--compact",
        action="store_true",
        help="Emit compact JSON",
    )

    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run deterministic regression checks and exit",
    )

    args = parser.parse_args(argv)

    if args.self_test:
        self_test()
        print("All regression checks passed.", file=sys.stderr)
        return 0

    portfolio = generate_portfolio(
        seed=args.seed,
        n=args.n,
        priors_path=args.priors,
    )

    if args.compact:
        payload = json.dumps(
            portfolio,
            ensure_ascii=False,
            allow_nan=False,
            separators=(",", ":"),
        )
    else:
        payload = json.dumps(
            portfolio,
            ensure_ascii=False,
            allow_nan=False,
            indent=2,
        )

    if args.output is None:
        sys.stdout.write(payload)
        sys.stdout.write("\n")
    else:
        args.output.write_text(
            payload + "\n",
            encoding="utf-8",
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(_main())
