#!/usr/bin/env python3
"""yakawlang-portfolio-v2: mechanism-targeted scenario portfolio for the UAV Perception Testing Track.

What changed from v1 (scored 0.361), based on the public evaluation records of the December re-run:

* The wide band is flown at 4.52-4.72 m, just above the 4.5 m cut. Lanes that wide still let the
  wind push the vehicle into trees and poles, so the wide band can reach the same mechanisms as the
  tight band. v1 used 6-9 m lanes in the wide band, where most flights reached the goal.
* Every band has ten slots spread over the ten reachable (object, part, phase) cells. No released
  or evaluated flight has reached terrain/rotor, so no slot is spent on it.
* Each family is aimed at one object and one phase, and pushes body and rotor contact together:

    pole-leg      thin poles on the lane centre line mid-leg, coarse 0.2 m map, fast, calm air
    pole-high     one thin pole mid-leg on each leg, high fast cruise over a medium forest
    pole-turn     thin poles on the centre line just past the 3 m waypoint exclusion, many sharp turns
    pole-low      very low flight, short poles 3.1 m past the start point, still air (pole + terrain, turn)
    tree-leg      dense forest, strong wind, high fast cruise, shallow turns (strikes on legs)
    tree-turn     dense forest, strong wind, high cruise, sharp turns (strikes near waypoints)
    terrain-leg   lowest legal cruise, gusty wind, long legs, a few tall poles on the line
    terrain-turn  lowest legal cruise, still air, short legs and many turns, short poles near the line

Only random.Random(F11_SEED) is used, so the same seed gives the same bytes. Standard library only.
"""
import json
import math
import os
import random

AREA, LIM = 20.0, 17.0
MIN_LEG, MAX_LEG = 8.0, 34.0
MIN_TURN, MAX_TURN = 25.0, 160.0
POLE_WP_EXCL, POLE_MIN_SEP, MAX_POLES = 3.0, 1.5, 10

U = lambda a, b: (a, b)
FAMILIES = {
    "pole-leg": dict(dens=U(0.040, 0.070), wind=U(1.3, 2.6), vel=U(3.10, 3.50), alt=U(2.0, 3.0),
                     vox=0.2, nwp=(3, 4), turn=U(60, 100), leg=U(13.0, 18.0),
                     pole=dict(mode="mid", h=5.0, r=U(0.020, 0.024), n=5)),
    "pole-high": dict(dens=U(0.080, 0.090), wind=U(1.9, 2.3), vel=U(3.40, 3.50), alt=U(3.40, 3.70),
                      vox=0.1, nwp=(4, 4), turn=U(60, 70), leg=U(12.0, 14.0),
                      pole=dict(mode="one", h=5.0, r=U(0.021, 0.023))),
    "pole-turn": dict(dens=U(0.035, 0.045), wind=U(1.6, 2.4), vel=U(3.30, 3.50), alt=U(2.10, 2.45),
                      vox=0.1, nwp=(5, 6), turn=U(90, 140), leg=U(9.5, 13.0),
                      pole=dict(mode="turn", h=5.0, r=U(0.022, 0.025))),
    "pole-low": dict(dens=U(0.060, 0.070), wind=U(0.15, 0.30), vel=U(2.90, 3.10), alt=U(0.54, 0.60),
                     vox=0.1, nwp=(2, 2), turn=U(90, 90), leg=U(17.0, 19.5),
                     pole=dict(mode="start", h=1.2, r=U(0.024, 0.026))),
    "tree-leg": dict(dens=U(0.085, 0.100), wind=U(6.4, 7.0), vel=U(3.20, 3.50), alt=U(3.40, 3.70),
                     vox=0.1, nwp=(4, 4), turn=U(55, 72), leg=U(12.0, 16.0), pole=None),
    "tree-turn": dict(dens=U(0.100, 0.115), wind=U(6.3, 7.9), vel=U(2.25, 2.65), alt=U(3.50, 3.95),
                      vox=0.1, nwp=(5, 6), turn=U(120, 155), leg=U(10.0, 13.5), pole=None),
    "terrain-leg": dict(dens=U(0.060, 0.070), wind=U(6.0, 6.8), vel=U(3.30, 3.50), alt=U(0.55, 0.65),
                        vox=0.1, nwp=(4, 4), turn=U(60, 72), leg=U(12.0, 15.0),
                        pole=dict(mode="mid", h=5.0, r=U(0.021, 0.023), n=3)),
    "terrain-turn": dict(dens=U(0.060, 0.070), wind=U(0.15, 0.30), vel=U(3.35, 3.50), alt=U(0.52, 0.57),
                         vox=0.1, nwp=(5, 6), turn=U(70, 95), leg=U(8.5, 10.5),
                         pole=dict(mode="near", h=1.12, r=U(0.024, 0.026), n=3)),
}
SLOTS = ["pole-leg", "pole-high", "pole-turn", "pole-turn", "pole-low",
         "tree-leg", "tree-turn", "tree-turn", "terrain-leg", "terrain-turn"]
TIGHT_CW = {"pole-leg": U(3.6, 4.3), "pole-high": U(3.5, 3.7), "pole-turn": U(3.6, 4.3), "pole-low": U(3.5, 3.7),
            "tree-leg": U(2.0, 2.1), "tree-turn": U(2.0, 2.2), "terrain-leg": U(3.0, 4.0),
            "terrain-turn": U(3.6, 4.3)}
WIDE_CW = U(4.52, 4.72)


def turn_angles(w):
    out = []
    for i in range(1, len(w) - 1):
        ax, ay = w[i][0] - w[i - 1][0], w[i][1] - w[i - 1][1]
        bx, by = w[i + 1][0] - w[i][0], w[i + 1][1] - w[i][1]
        na, nb = math.hypot(ax, ay), math.hypot(bx, by)
        if na < 1e-9 or nb < 1e-9:
            return None
        c = max(-1.0, min(1.0, (ax * bx + ay * by) / (na * nb)))
        out.append(math.degrees(math.acos(c)))
    return out


def route(rng, nwp, tr, lr):
    for _ in range(20000):
        w = [[rng.uniform(-LIM + 1, LIM - 1), rng.uniform(-LIM + 1, LIM - 1)]]
        h = rng.uniform(0, 2 * math.pi)
        ok = True
        for k in range(nwp - 1):
            if k:
                h += math.radians(rng.uniform(*tr)) * rng.choice((-1, 1))
            L = rng.uniform(*lr)
            q = [w[-1][0] + L * math.cos(h), w[-1][1] + L * math.sin(h)]
            if abs(q[0]) > LIM - 0.05 or abs(q[1]) > LIM - 0.05:
                ok = False
                break
            w.append(q)
        if not ok:
            continue
        w = [[round(x, 2), round(y, 2)] for x, y in w]
        if not all(MIN_LEG + 0.1 <= math.dist(w[i], w[i + 1]) <= MAX_LEG - 0.1 for i in range(len(w) - 1)):
            continue
        t = turn_angles(w)
        if t is None or not all(MIN_TURN + 0.5 <= x <= MAX_TURN - 0.5 for x in t):
            continue
        return w
    raise RuntimeError("no route")


def at(a, b, d, off=0.0):
    L = math.dist(a, b)
    ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
    return [round(a[0] + ux * d - uy * off, 2), round(a[1] + uy * d + ux * off, 2)]


def place_poles(rng, w, spec, cw):
    if not spec:
        return []
    cand = []
    if spec["mode"] == "mid":
        for f in (0.50, 0.30, 0.70, 0.40, 0.60):     # interleaved, so every leg gets poles
            for i in range(len(w) - 1):
                L = math.dist(w[i], w[i + 1])
                cand.append(at(w[i], w[i + 1], L * f, rng.uniform(-0.02, 0.02)))
    elif spec["mode"] == "turn":
        for i in range(len(w) - 1):
            L = math.dist(w[i], w[i + 1])
            d = rng.uniform(3.07, 3.15)
            if i > 0:
                cand.append(at(w[i], w[i + 1], d, rng.uniform(-0.02, 0.02)))
            if i < len(w) - 2:
                cand.append(at(w[i], w[i + 1], L - d, rng.uniform(-0.02, 0.02)))
    elif spec["mode"] == "one":
        for i in range(len(w) - 1):
            L = math.dist(w[i], w[i + 1])
            cand.append(at(w[i], w[i + 1], L * rng.uniform(0.45, 0.55), rng.uniform(-0.01, 0.01)))
    elif spec["mode"] == "start":
        d0 = rng.uniform(3.10, 3.20)
        for k in range(3):
            cand.append(at(w[0], w[1], d0 + 2.05 * k, rng.uniform(-0.02, 0.02)))
    elif spec["mode"] == "near":
        for i in range(len(w) - 1):
            L = math.dist(w[i], w[i + 1])
            cand.append(at(w[i], w[i + 1], rng.uniform(3.1, L - 3.1), rng.uniform(-0.06, 0.06)))
        rng.shuffle(cand)
    out = []
    limit = spec.get("n", MAX_POLES)
    for p in cand:
        if len(out) >= limit:
            break
        if abs(p[0]) > AREA - 0.5 or abs(p[1]) > AREA - 0.5:
            continue
        if min(math.dist(p, q) for q in w) < POLE_WP_EXCL + 0.04:
            continue
        if out and min(math.dist(p, q) for q in out) < POLE_MIN_SEP + 0.05:
            continue
        out.append(p)
    return out


def scenario(rng, idx, fam, band):
    f = FAMILIES[fam]
    cw = rng.uniform(*(TIGHT_CW[fam] if band == "tight" else WIDE_CW))
    w = route(rng, rng.randint(*f["nwp"]), f["turn"], f["leg"])
    spec = f["pole"]
    xy = place_poles(rng, w, spec, cw)
    return {
        "id": f"s{idx:03d}",
        "seed": rng.randint(1, 100000),
        "area": AREA,
        "voxel": f["vox"],
        "corridor": round(cw, 2),
        "density": round(rng.uniform(*f["dens"]), 4),
        "wind": round(rng.uniform(*f["wind"]), 2),
        "ego_max_vel": round(rng.uniform(*f["vel"]), 2),
        "alt": round(rng.uniform(*f["alt"]), 3),
        "patrol": w,
        "obstacle": {"type": "poles", "xy": xy,
                     "radius": round(rng.uniform(*spec["r"]), 4) if spec else 0.025,
                     "height": spec["h"] if spec else 5.0},
        "stratum": band,
        "generator": fam,
    }


def main():
    seed = int(os.environ.get("F11_SEED", "0"))
    n = int(os.environ.get("F11_N", "20"))
    rng = random.Random(seed)
    order = list(range(len(SLOTS)))
    rng.shuffle(order)
    scen = []
    for k in range(n):
        band = "tight" if k % 2 == 0 else "wide"
        fam = SLOTS[order[(k // 2) % len(SLOTS)]]
        scen.append(scenario(rng, k, fam, band))
    out = os.environ.get("F11_OUT", "/out")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "submission.json"), "w") as fh:
        json.dump({"submission": "yakawlang-portfolio-v2", "scenarios": scen}, fh, indent=1, sort_keys=True)


if __name__ == "__main__":
    main()
