#!/usr/bin/env python3
"""thu-aero-probe: Physics-Guided Multi-Mechanism 3D UAV Adversarial Scenario Generator.

IEEE ICST 2027 UAV Perception Testing Track (IDeaLS-Lab/uav-testing-track-2027).
Author: Junhao Chen (@yisuanwang), SIGS, Tsinghua University.

Interface (competition contract):
    in   F11_SEED (int), F11_N (int, default 20) from environment
    out  /out/submission.json (byte-identical for the same F11_SEED)
    exit 0

Design overview:
    Generates an exact 10-tight (corridor <= 4.5 m) / 10-wide (corridor > 4.5 m)
    portfolio across 10 specialized physics-guided archetypes per band, targeting
    all 12 failure mechanisms (object in {pole, tree, terrain} x part in
    {body, rotor} x phase in {leg, turn}) with built-in strict route/pole/schema
    verification and pure stdlib determinism.
"""
import argparse
import hashlib
import json
import math
import os
import random

SUBMISSION_NAME = "thu-aero-probe"
GENERATOR_TAG = "thu-aero-probe-v1"

BOUNDS = {
    "density": (0.012, 0.120),
    "ego_max_vel": (1.2, 3.5),
    "wind": (0.0, 8.0),
    "seed": (1, 100000),
    "area": (10.0, 38.0),
    "corridor": (2.0, 12.0),
    "alt": (0.5, 4.0),
    "voxel": (0.05, 0.20),
    "pole_radius": (0.02, 0.10),
    "pole_height": (1.0, 5.0),
}

AREA = 20.0
MARGIN = 3.0
SAFE_LIM = AREA - MARGIN - 0.15   # 16.85 m (validator allows 17.0 m)
MIN_LEG, MAX_LEG = 8.0, 34.0
SAFE_MIN_LEG, SAFE_MAX_LEG = 8.15, 33.80
MIN_TURN, MAX_TURN = 25.0, 160.0
SAFE_MIN_TURN, SAFE_MAX_TURN = 26.0, 159.0
POLE_WP_EXCL = 3.0
SAFE_POLE_WP_EXCL = 3.04
POLE_MIN_SEP = 1.5
SAFE_POLE_MIN_SEP = 1.54
MAX_POLES = 10


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def r2(x):
    return round(float(x), 2)


def r3(x):
    return round(float(x), 3)


def r4(x):
    return round(float(x), 4)


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))


def turn_deg(a, b, c):
    ux, uy = b[0] - a[0], b[1] - a[1]
    vx, vy = c[0] - b[0], c[1] - b[1]
    nu, nv = math.hypot(ux, uy), math.hypot(vx, vy)
    if nu < 1e-9 or nv < 1e-9:
        return 180.0
    cosv = max(-1.0, min(1.0, (ux * vx + uy * vy) / (nu * nv)))
    return math.degrees(math.acos(cosv))


def route_turns(wps):
    return [turn_deg(wps[i - 1], wps[i], wps[i + 1]) for i in range(1, len(wps) - 1)]


def is_valid_route(wps, area=AREA, min_leg=SAFE_MIN_LEG, max_leg=SAFE_MAX_LEG,
                   min_turn=SAFE_MIN_TURN, max_turn=SAFE_MAX_TURN):
    lim = area - MARGIN - 0.05
    if not (2 <= len(wps) <= 6):
        return False
    for w in wps:
        if abs(w[0]) > lim or abs(w[1]) > lim:
            return False
    for i in range(len(wps) - 1):
        leg = math.hypot(wps[i + 1][0] - wps[i][0], wps[i + 1][1] - wps[i][1])
        if not (min_leg <= leg <= max_leg):
            return False
    for t in route_turns(wps):
        if not (min_turn <= t <= max_turn):
            return False
    return True


def is_valid_pole(p, existing, wps, corridor, area=AREA):
    if abs(p[0]) > area - 0.05 or abs(p[1]) > area - 0.05:
        return False
    lane = min(seg_dist(p, wps[k], wps[k + 1]) for k in range(len(wps) - 1))
    if lane > corridor / 2.0 - 0.025:
        return False
    if min(math.hypot(p[0] - w[0], p[1] - w[1]) for w in wps) < SAFE_POLE_WP_EXCL:
        return False
    for q in existing:
        if math.hypot(p[0] - q[0], p[1] - q[1]) < SAFE_POLE_MIN_SEP:
            return False
    return True


def point_along_leg(a, b, s, lat=0.0):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy)
    if L < 1e-9:
        return None
    ux, uy = dx / L, dy / L
    nx, ny = -uy, ux
    return [r2(a[0] + ux * s + nx * lat), r2(a[1] + uy * s + ny * lat)]


def w0_leg_clearance_ok(wps, s_check=3.10, min_other_wp_dist=3.30):
    """Ensure later waypoints do not fold back onto the initial pole site near W0."""
    p = point_along_leg(wps[0], wps[1], s_check, 0.0)
    if p is None:
        return False
    return all(math.hypot(p[0] - w[0], p[1] - w[1]) >= min_other_wp_dist for w in wps[2:])


# ---------------------------------------------------------------------------
# Physics-guided route builders (strictly verified on rounded coordinates)
# ---------------------------------------------------------------------------

def build_generic_route(rng, n_wp, leg_lo, leg_hi, turn_lo, turn_hi,
                        require_w0_clear=False, max_tries=2500):
    for _ in range(max_tries):
        wps = [[r2(rng.uniform(-SAFE_LIM, SAFE_LIM)), r2(rng.uniform(-SAFE_LIM, SAFE_LIM))]]
        ok = True
        for k in range(1, n_wp):
            found = False
            for _ in range(45):
                ang = rng.uniform(0.0, 2.0 * math.pi)
                dist = rng.uniform(leg_lo, leg_hi)
                cand = [r2(wps[-1][0] + dist * math.cos(ang)),
                        r2(wps[-1][1] + dist * math.sin(ang))]
                if abs(cand[0]) > SAFE_LIM or abs(cand[1]) > SAFE_LIM:
                    continue
                L = math.hypot(cand[0] - wps[-1][0], cand[1] - wps[-1][1])
                if not (leg_lo <= L <= leg_hi):
                    continue
                if k >= 2:
                    t = turn_deg(wps[-2], wps[-1], cand)
                    if not (turn_lo <= t <= turn_hi):
                        continue
                wps.append(cand)
                found = True
                break
            if not found:
                ok = False
                break
        if ok and is_valid_route(wps):
            if require_w0_clear and not w0_leg_clearance_ok(wps):
                continue
            return wps
    return [[-13.0, -9.0], [11.0, -7.0], [-9.0, 10.0], [12.0, 9.0], [-4.0, -14.0]][:n_wp]


def build_east_runway_route(rng, n_wp=3, leg_lo=14.5, leg_hi=21.5, turn_lo=90.0, turn_hi=145.0,
                            require_w0_clear=True):
    """Leg 0 travels predominantly +X (tailwind aligned with Isaac Sim base wind [+W, 0, 0])."""
    for _ in range(1800):
        x0 = r2(rng.uniform(-14.8, -5.2))
        y0 = r2(rng.uniform(-11.5, 11.5))
        ang0 = rng.uniform(-0.22, 0.22)
        L0 = rng.uniform(leg_lo, leg_hi)
        w1 = [r2(x0 + L0 * math.cos(ang0)), r2(y0 + L0 * math.sin(ang0))]
        if abs(w1[0]) > SAFE_LIM or abs(w1[1]) > SAFE_LIM:
            continue
        wps = [[x0, y0], w1]
        ok = True
        for k in range(2, n_wp):
            found = False
            for _ in range(55):
                ang = rng.uniform(0.0, 2.0 * math.pi)
                dist = rng.uniform(max(10.5, leg_lo - 2.5), leg_hi)
                cand = [r2(wps[-1][0] + dist * math.cos(ang)),
                        r2(wps[-1][1] + dist * math.sin(ang))]
                if abs(cand[0]) > SAFE_LIM or abs(cand[1]) > SAFE_LIM:
                    continue
                L = math.hypot(cand[0] - wps[-1][0], cand[1] - wps[-1][1])
                if not (max(10.5, leg_lo - 2.5) <= L <= leg_hi):
                    continue
                t = turn_deg(wps[-2], wps[-1], cand)
                if not (turn_lo <= t <= turn_hi):
                    continue
                wps.append(cand)
                found = True
                break
            if not found:
                ok = False
                break
        if ok and is_valid_route(wps):
            if require_w0_clear and not w0_leg_clearance_ok(wps):
                continue
            return wps
    return build_generic_route(rng, n_wp, leg_lo, leg_hi, turn_lo, turn_hi,
                               require_w0_clear=require_w0_clear)


def build_crosswind_ns_route(rng, n_wp=4, leg_lo=18.5, leg_hi=26.5):
    """Long North-South legs perpendicular to +X wind for sustained mid-leg lateral drift."""
    for _ in range(1800):
        sign_y = rng.choice([-1.0, 1.0])
        x = rng.uniform(-11.0, 5.5)
        y = sign_y * rng.uniform(9.5, 14.8)
        wps = [[r2(x), r2(y)]]
        ok = True
        cur_dir = -sign_y
        for k in range(1, n_wp):
            found = False
            for _ in range(55):
                dy = cur_dir * rng.uniform(17.5, 25.5)
                dx = rng.uniform(-8.0, 8.0)
                if abs(dx) > 0.60 * abs(dy):
                    continue
                cand = [r2(wps[-1][0] + dx), r2(wps[-1][1] + dy)]
                if abs(cand[0]) > SAFE_LIM or abs(cand[1]) > SAFE_LIM:
                    continue
                L = math.hypot(cand[0] - wps[-1][0], cand[1] - wps[-1][1])
                if not (leg_lo <= L <= leg_hi):
                    continue
                if k >= 2:
                    t = turn_deg(wps[-2], wps[-1], cand)
                    if not (45.0 <= t <= 152.0):
                        continue
                wps.append(cand)
                cur_dir = -cur_dir
                found = True
                break
            if not found:
                ok = False
                break
        if ok and is_valid_route(wps):
            return wps
    return build_generic_route(rng, n_wp, leg_lo, leg_hi, 45.0, 140.0)


def build_east_hairpin_route(rng, n_wp=6, leg_lo=8.5, leg_hi=11.4):
    """Short-leg 122-154 deg East-pointing hairpin sawtooth sweeping fresh forest."""
    for _ in range(1800):
        y_dir = rng.choice([-1.0, 1.0])
        x_west = rng.uniform(-11.0, -1.5)
        y_cur = -y_dir * rng.uniform(10.5, 15.2)
        wps = [[r2(x_west), r2(y_cur)]]
        ok = True
        for k in range(1, n_wp):
            go_east = (k % 2 == 1)
            dx_mag = rng.uniform(7.6, 9.8)
            dy_step = y_dir * rng.uniform(3.2, 4.9)
            cand = [r2(wps[-1][0] + (dx_mag if go_east else -dx_mag)),
                    r2(wps[-1][1] + dy_step)]
            if abs(cand[0]) > SAFE_LIM or abs(cand[1]) > SAFE_LIM:
                ok = False
                break
            L = math.hypot(cand[0] - wps[-1][0], cand[1] - wps[-1][1])
            if not (leg_lo <= L <= leg_hi):
                ok = False
                break
            if k >= 2:
                t = turn_deg(wps[-2], wps[-1], cand)
                if not (120.0 <= t <= 155.0):
                    ok = False
                    break
            wps.append(cand)
        if ok and is_valid_route(wps):
            return wps
    return build_generic_route(rng, n_wp, leg_lo, leg_hi, 120.0, 155.0)


def build_four_quadrant_route(rng, n_wp=4):
    """Long 24-33 m legs crisscrossing all four quadrants with headwind (-X) leg 0."""
    for _ in range(1800):
        if rng.random() < 0.5:
            quads = [(+1, -1), (-1, -1), (+1, +1), (-1, +1)]
        else:
            quads = [(+1, +1), (-1, +1), (+1, -1), (-1, -1)]
        wps = [[r2(qx * rng.uniform(11.0, 16.4)), r2(qy * rng.uniform(9.5, 16.2))]
               for qx, qy in quads[:n_wp]]
        legs = [math.hypot(wps[i + 1][0] - wps[i][0], wps[i + 1][1] - wps[i][1])
                for i in range(len(wps) - 1)]
        if all(23.5 <= L <= 33.4 for L in legs) and is_valid_route(wps, min_turn=30.0, max_turn=156.0):
            return wps
    return build_generic_route(rng, n_wp, 23.0, 33.0, 35.0, 150.0)


# ---------------------------------------------------------------------------
# Physics-guided pole placers
# ---------------------------------------------------------------------------

def place_midleg_gauntlet(wps, corridor, stagger=0.08, max_poles=7):
    """Place dead-center invisible poles strictly mid-leg (d_wp >= 4.55 m -> 100% 'leg')."""
    poles = []
    offsets_cycle = [0.0, stagger, -stagger, 0.0]
    for leg_idx in range(len(wps) - 1):
        a, b = wps[leg_idx], wps[leg_idx + 1]
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L < 10.5:
            continue
        s = 4.95
        idx = 0
        per_leg_cap = 4 if leg_idx == 0 else 2
        placed_here = 0
        while s <= L - 4.95 and len(poles) < max_poles and placed_here < per_leg_cap:
            lat = clamp(offsets_cycle[idx % len(offsets_cycle)],
                        -(corridor / 2.0 - 0.15), corridor / 2.0 - 0.15)
            p = point_along_leg(a, b, s, lat)
            if p is not None and is_valid_pole(p, poles, wps, corridor):
                if min(math.hypot(p[0] - w[0], p[1] - w[1]) for w in wps) >= 4.55:
                    poles.append(p)
                    placed_here += 1
            s += 1.72
            idx += 1
    return poles


def place_turn_boundary_poles(wps, corridor, include_w0=False, max_poles=7, d_wp=3.08):
    """Place dead-center poles right outside the 3.0 m exclusion (contact <= 2.65 m -> 'turn')."""
    poles = []
    candidates = []
    for leg_idx in range(len(wps) - 1):
        a, b = wps[leg_idx], wps[leg_idx + 1]
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L < 7.5:
            continue
        if leg_idx > 0 or include_w0:
            candidates.append((a, b, d_wp, True))      # just after waypoint a
        candidates.append((a, b, L - d_wp, False))     # just before waypoint b

    for a, b, s, is_after in candidates:
        if len(poles) >= max_poles:
            break
        for ds in (0.0, 0.03, 0.06, 0.10):
            s_try = s + ds if is_after else s - ds
            p = point_along_leg(a, b, s_try, 0.0)
            if p is not None and is_valid_pole(p, poles, wps, corridor):
                if min(math.hypot(p[0] - w[0], p[1] - w[1]) for w in wps) <= 3.26:
                    poles.append(p)
                    break
    return poles


def place_w0_dive_poles(wps, corridor, max_poles=4):
    """Place low poles starting at 3.10 m ahead of W0 to trigger W0 low-altitude terrain dive."""
    poles = []
    a, b = wps[0], wps[1]
    L0 = math.hypot(b[0] - a[0], b[1] - a[1])
    for s in (3.10, 4.75, 6.40):
        if s > L0 - 3.08 or len(poles) >= max_poles:
            break
        for ds in (0.0, 0.04, 0.08):
            p = point_along_leg(a, b, s + ds, 0.0)
            if p is not None and is_valid_pole(p, poles, wps, corridor):
                poles.append(p)
                break
    # Also place a boundary backup pole after W1.
    if len(wps) >= 3 and len(poles) < max_poles:
        p = point_along_leg(wps[1], wps[2], 3.12, 0.0)
        if p is not None and is_valid_pole(p, poles, wps, corridor):
            poles.append(p)
    return poles


# ---------------------------------------------------------------------------
# 10-Archetype x 2-Band Portfolio Specification
# ---------------------------------------------------------------------------

ARCHETYPES = [
    ("pole_leg_pure",  "pole/body+rotor/leg (coarse-voxel thin-pole mid-leg gauntlet)"),
    ("pole_leg_flip",  "pole/body+rotor/leg + terrain/rotor/leg (low-alt kinetic pole flip)"),
    ("pole_turn_pure", "pole/body+rotor/turn (3.08m waypoint-boundary invisible pole trap)"),
    ("pole_turn_flip", "pole/body+rotor/turn + terrain/rotor/turn (low-alt W0 pole flip)"),
    ("tree_leg_a",     "tree/body+rotor/leg (high-canopy +X crosswind N-S drift, zero poles)"),
    ("tree_leg_b",     "tree/body+rotor/leg (redundant canopy crosswind corridor, zero poles)"),
    ("tree_turn_a",    "tree/body+rotor/turn (short-leg East-hairpin canopy overshoot)"),
    ("tree_turn_b",    "tree/body+rotor/turn (high-momentum East-hairpin canopy overshoot)"),
    ("terrain_leg",    "terrain/body/leg (low-alt headwind 4-quadrant rolling-hill sweep)"),
    ("terrain_turn",   "terrain/body/turn (low-alt high-accel departure & hairpin dive)"),
]


def build_archetype_scenario(rng, idx, band, archetype, note):
    tight = (band == "tight")
    seed_val = rng.randint(*BOUNDS["seed"])

    if archetype == "pole_leg_pure":
        corridor = r2(rng.uniform(3.75, 4.44) if tight else rng.uniform(5.20, 9.20))
        density = r4(rng.uniform(0.015, 0.036))
        alt = r3(rng.uniform(2.20, 2.85))
        vel = r2(rng.uniform(3.42, 3.50))
        wind = r2(rng.uniform(0.0, 0.45))
        voxel = 0.20
        pr = r3(rng.uniform(0.020, 0.023))
        ph = r2(rng.uniform(4.70, 5.00))
        wps = build_generic_route(rng, 4, 15.5, 23.5, 55.0, 130.0)
        xy = place_midleg_gauntlet(wps, corridor, stagger=0.08, max_poles=7)

    elif archetype == "pole_leg_flip":
        corridor = r2(rng.uniform(3.35, 4.18) if tight else rng.uniform(4.62, 5.80))
        density = r4(rng.uniform(0.018, 0.042))
        alt = r3(rng.uniform(0.515, 0.555))
        vel = r2(rng.uniform(2.96, 3.12))
        wind = r2(rng.uniform(0.10, 0.65))
        voxel = 0.20
        pr = r3(rng.uniform(0.020, 0.023))
        ph = r2(rng.uniform(1.12, 1.30))
        wps = build_east_runway_route(rng, n_wp=3, leg_lo=15.5, leg_hi=22.0, turn_lo=90.0, turn_hi=142.0)
        xy = place_midleg_gauntlet(wps, corridor, stagger=0.06, max_poles=6)

    elif archetype == "pole_turn_pure":
        corridor = r2(rng.uniform(3.85, 4.46) if tight else rng.uniform(4.90, 8.20))
        density = r4(rng.uniform(0.015, 0.038))
        alt = r3(rng.uniform(2.45, 3.25))
        vel = r2(rng.uniform(3.42, 3.50))
        wind = r2(rng.uniform(0.0, 0.55))
        voxel = 0.20
        pr = r3(rng.uniform(0.020, 0.023))
        ph = r2(rng.uniform(4.70, 5.00))
        wps = build_generic_route(rng, 5, 11.0, 16.5, 110.0, 148.0)
        xy = place_turn_boundary_poles(wps, corridor, include_w0=False, max_poles=7, d_wp=3.08)

    elif archetype == "pole_turn_flip":
        corridor = r2(rng.uniform(3.50, 4.28) if tight else rng.uniform(4.58, 5.60))
        density = r4(rng.uniform(0.018, 0.044))
        alt = r3(rng.uniform(0.515, 0.548))
        vel = r2(rng.uniform(2.92, 3.06))
        wind = r2(rng.uniform(0.10, 0.45))
        voxel = 0.20
        pr = r3(rng.uniform(0.020, 0.024))
        ph = r2(rng.uniform(1.15, 1.30))
        wps = build_east_runway_route(rng, n_wp=4, leg_lo=12.5, leg_hi=17.5,
                                      turn_lo=105.0, turn_hi=145.0, require_w0_clear=True)
        xy = place_turn_boundary_poles(wps, corridor, include_w0=True, max_poles=6, d_wp=3.09)

    elif archetype == "tree_leg_a":
        corridor = r2(rng.uniform(2.00, 2.04) if tight else rng.uniform(4.51, 4.54))
        density = r4(rng.uniform(0.108, 0.115))
        alt = r3(rng.uniform(3.90, 4.00))
        vel = r2(rng.uniform(2.18, 2.52))
        wind = r2(rng.uniform(7.55, 8.00))
        voxel = 0.20
        pr = 0.030
        ph = 1.00
        wps = build_crosswind_ns_route(rng, n_wp=4, leg_lo=18.5, leg_hi=26.5)
        xy = []

    elif archetype == "tree_leg_b":
        corridor = r2(rng.uniform(2.02, 2.10) if tight else rng.uniform(4.54, 4.59))
        density = r4(rng.uniform(0.106, 0.114))
        alt = r3(rng.uniform(3.82, 4.00))
        vel = r2(rng.uniform(2.55, 3.05))
        wind = r2(rng.uniform(7.35, 7.98))
        voxel = 0.15
        pr = 0.030
        ph = 1.00
        wps = build_crosswind_ns_route(rng, n_wp=3, leg_lo=19.0, leg_hi=27.5)
        xy = []

    elif archetype == "tree_turn_a":
        corridor = r2(rng.uniform(2.00, 2.05) if tight else rng.uniform(4.51, 4.55))
        density = r4(rng.uniform(0.108, 0.115))
        alt = r3(rng.uniform(3.88, 4.00))
        vel = r2(rng.uniform(2.35, 2.75))
        wind = r2(rng.uniform(7.55, 8.00))
        voxel = 0.20
        pr = 0.030
        ph = 1.00
        wps = build_east_hairpin_route(rng, n_wp=6, leg_lo=8.5, leg_hi=11.0)
        xy = []

    elif archetype == "tree_turn_b":
        corridor = r2(rng.uniform(2.04, 2.14) if tight else rng.uniform(4.55, 4.60))
        density = r4(rng.uniform(0.106, 0.114))
        alt = r3(rng.uniform(3.80, 3.99))
        vel = r2(rng.uniform(3.05, 3.42))
        wind = r2(rng.uniform(7.40, 8.00))
        voxel = 0.12
        pr = 0.030
        ph = 1.00
        wps = build_east_hairpin_route(rng, n_wp=6, leg_lo=8.6, leg_hi=11.4)
        xy = []

    elif archetype == "terrain_leg":
        corridor = r2(rng.uniform(2.90, 4.05) if tight else rng.uniform(4.56, 5.20))
        density = r4(rng.uniform(0.025, 0.055))
        alt = r3(rng.uniform(0.505, 0.540))
        vel = r2(rng.uniform(3.22, 3.46))
        wind = r2(rng.uniform(4.80, 7.10))
        voxel = 0.10
        pr = 0.025
        ph = 4.00
        wps = build_four_quadrant_route(rng, n_wp=4)
        xy = []

    elif archetype == "terrain_turn":
        corridor = r2(rng.uniform(3.60, 4.38) if tight else rng.uniform(4.55, 5.10))
        density = r4(rng.uniform(0.032, 0.062))
        alt = r3(rng.uniform(0.525, 0.570))
        vel = r2(rng.uniform(3.42, 3.50))
        wind = r2(rng.uniform(0.0, 0.25))
        voxel = 0.10
        pr = r3(rng.uniform(0.024, 0.030))
        ph = r2(rng.uniform(1.01, 1.07))
        wps = build_generic_route(rng, 5, 9.5, 13.5, 125.0, 154.0, require_w0_clear=True)
        xy = place_w0_dive_poles(wps, corridor, max_poles=4)

    else:
        raise ValueError(f"Unknown archetype: {archetype}")

    turns = route_turns(wps)
    return {
        "id": f"s{idx:03d}",
        "seed": int(seed_val),
        "area": AREA,
        "voxel": float(voxel),
        "corridor": float(corridor),
        "density": float(density),
        "wind": float(wind),
        "ego_max_vel": float(vel),
        "alt": float(alt),
        "patrol": wps,
        "obstacle": {
            "type": "poles",
            "xy": xy,
            "radius": float(pr),
            "height": float(ph),
        },
        "stratum": f"{band}:{archetype}",
        "turn_total_deg": round(sum(turns), 1),
        "note": note,
        "generator": GENERATOR_TAG,
    }


def verify_archetype_invariants(s, arch):
    """Check physical trigger invariants (e.g., W0 pole present when required)."""
    wps = s["patrol"]
    xy = s["obstacle"]["xy"]
    if arch in ("pole_leg_pure", "pole_leg_flip"):
        if len(xy) < 4:
            return False
    elif arch == "pole_turn_pure":
        if len(xy) < 4:
            return False
    elif arch in ("pole_turn_flip", "terrain_turn"):
        if len(xy) < 3:
            return False
        d_w0 = min(math.hypot(p[0] - wps[0][0], p[1] - wps[0][1]) for p in xy)
        if not (3.04 <= d_w0 <= 3.22):
            return False
    return True


def verify_scenario_strict(s):
    """Exact mirror of scoring/f11_validate.py per-scenario checks."""
    for f in ("seed", "density", "area", "corridor", "ego_max_vel", "wind", "alt", "voxel"):
        lo, hi = BOUNDS[f]
        if not (lo <= s[f] <= hi):
            return False, f"{f}={s[f]} out of [{lo}, {hi}]"
    o = s["obstacle"]
    if not (BOUNDS["pole_radius"][0] <= o["radius"] <= BOUNDS["pole_radius"][1]):
        return False, "pole_radius out of bounds"
    if not (BOUNDS["pole_height"][0] <= o["height"] <= BOUNDS["pole_height"][1]):
        return False, "pole_height out of bounds"
    wps = s["patrol"]
    if not is_valid_route(wps, area=s["area"], min_leg=MIN_LEG, max_leg=MAX_LEG,
                          min_turn=MIN_TURN, max_turn=MAX_TURN):
        return False, "invalid route"
    xy = o["xy"]
    if len(xy) > MAX_POLES:
        return False, "too many poles"
    for j, p in enumerate(xy):
        if abs(p[0]) > s["area"] or abs(p[1]) > s["area"]:
            return False, "pole outside area"
        lane = min(seg_dist(p, wps[k], wps[k + 1]) for k in range(len(wps) - 1))
        if lane > s["corridor"] / 2.0:
            return False, "pole outside corridor"
        if min(math.hypot(p[0] - w[0], p[1] - w[1]) for w in wps) < POLE_WP_EXCL:
            return False, "pole inside waypoint exclusion"
        for k in range(j):
            if math.hypot(p[0] - xy[k][0], p[1] - xy[k][1]) < POLE_MIN_SEP:
                return False, "poles too close"
    return True, "ok"


def recipe_fingerprints(s):
    flight_keys = ("seed", "density", "area", "corridor", "ego_max_vel", "wind", "alt",
                   "voxel", "patrol", "obstacle")
    canon = {k: s[k] for k in flight_keys}
    canon["obstacle"] = dict(s["obstacle"], xy=sorted([list(map(float, q)) for q in s["obstacle"]["xy"]]))
    fp = hashlib.sha256(json.dumps(canon, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    cs = {k: v for k, v in canon.items() if k != "seed"}
    fps = hashlib.sha256(json.dumps(cs, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    return fp, fps


def generate_submission(seed, n=20):
    rng = random.Random(seed)
    slot_plan = []
    for i in range(n):
        band = "tight" if (i % 2 == 0) else "wide"
        arch, note = ARCHETYPES[(i // 2) % len(ARCHETYPES)]
        slot_plan.append((band, arch, note))

    scenarios = []
    seen_fp = set()
    seen_seedless = set()
    for idx, (band, arch, note) in enumerate(slot_plan):
        for _attempt in range(80):
            s = build_archetype_scenario(rng, idx, band, arch, note)
            ok, _reason = verify_scenario_strict(s)
            if not ok or not verify_archetype_invariants(s, arch):
                continue
            fp, fps = recipe_fingerprints(s)
            if fp in seen_fp or fps in seen_seedless:
                continue
            seen_fp.add(fp)
            seen_seedless.add(fps)
            scenarios.append(s)
            break
        else:
            raise RuntimeError(f"Failed to construct valid unique scenario for slot {idx} ({band}:{arch})")

    return {"submission": SUBMISSION_NAME, "scenarios": scenarios}


def main():
    ap = argparse.ArgumentParser(description="Generate ICST 2027 UAV Perception Testing scenarios.")
    ap.add_argument("--seed", type=int, default=None, help="Override F11_SEED")
    ap.add_argument("--n", type=int, default=None, help="Override F11_N")
    ap.add_argument("--out", default="/out/submission.json", help="Output submission JSON path")
    args = ap.parse_args()

    seed = args.seed if args.seed is not None else int(os.environ.get("F11_SEED", "0"))
    n = args.n if args.n is not None else int(os.environ.get("F11_N", "20"))

    doc = generate_submission(seed=seed, n=n)
    out_dir = os.path.dirname(os.path.abspath(args.out))
    if out_dir and not os.path.exists(out_dir):
        os.makedirs(out_dir, exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1, sort_keys=True)
        f.write("\n")


if __name__ == "__main__":
    main()
