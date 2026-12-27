#!/usr/bin/env python3
"""yakawlang-portfolio-v3: mechanism-targeted scenario portfolio for the UAV Perception Testing Track.

What changed from v2 (scored 0.528), based on v2's own evaluation flights and the public evaluation
records of the December re-run:

* v2's wide band lost almost all tree cells. Its three wide tree scenarios and one wide pole-turn
  scenario reached the goal in all three evaluations, so four of the ten wide slots were empty.
  v3 gives the wide band its own slot list. The tree families there fly in the strongest legal
  conditions (wind 7.8-7.95 m/s, density 0.114-0.120, cruise near the 4 m ceiling, slow speed),
  which in the public records mostly end in a collision even in a 4.5 m lane, plus a low gusty tree
  family at about 1.4 m.
* The wide lane is kept just above the cut (4.51-4.58 m instead of 4.52-4.72 m).
* Each band has its own slot list. The tight band keeps the v2 families that crashed reliably and
  replaces pole-leg (goal in two of three evaluations) with a coarse-map pole family.

Families (target cells):

    pole-coarse   0.2 m map voxel, 6 waypoints, 8-9 thin poles mid-leg and near turns   pole / body, rotor
    pole-dense    0.1 m voxel, 6 waypoints, 9 thin poles on every leg, sparse forest      pole / body, rotor
    pole-high     one thin pole mid-leg on each leg, high fast cruise                    pole / leg
    pole-turn     thin poles just past the 3 m waypoint exclusion, many sharp turns      pole / turn
    pole-low      very low still flight, short poles 3.1 m past the start point          pole + terrain / turn
    tree-leg      dense forest, strong wind, high fast cruise, shallow turns             tree / leg
    tree-turn     dense forest, strong wind, high cruise, sharp turns                    tree / turn
    tree-gust-turn  densest forest, wind near 8 m/s, cruise near 4 m, slow, one long and
                    then short legs                                                      tree / turn, leg
    tree-gust-long  same weather, three long legs                                         tree / leg
    tree-gust-low   same weather, cruise near 1.4 m                                       tree / body
    terrain-leg   lowest legal cruise, gusty wind, long legs, tall thin poles            terrain / leg
    terrain-turn  lowest legal cruise, still air, short legs, short poles                terrain / turn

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
GUST = dict(dens=U(0.114, 0.120), wind=U(7.80, 7.95), vel=U(2.25, 2.45), vox=0.1, pole=None)
FAMILIES = {
    "pole-coarse": dict(dens=U(0.037, 0.050), wind=U(1.0, 1.6), vel=U(2.80, 3.15), alt=U(1.80, 2.35),
                        vox=0.2, nwp=(6, 6), turn=U(60, 110), leg=U(10.5, 14.5),
                        pole=dict(mode="mix", h=5.0, r=U(0.021, 0.024), n=9)),
    "pole-dense": dict(dens=U(0.030, 0.035), wind=U(1.9, 2.3), vel=U(3.20, 3.35), alt=U(2.15, 2.45),
                       vox=0.1, nwp=(6, 6), turn=U(60, 110), leg=U(11.0, 14.0),
                       pole=dict(mode="mix", h=5.0, r=U(0.025, 0.027), n=9)),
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
    "tree-gust-turn": dict(GUST, alt=U(3.93, 3.99), nwp=(5, 5), turn=U(95, 145), leg=U(8.2, 12.5),
                           first=U(18.5, 20.0)),
    "tree-gust-long": dict(GUST, alt=U(3.92, 3.99), nwp=(4, 4), turn=U(110, 150), leg=U(21.0, 27.0)),
    "tree-gust-low": dict(GUST, alt=U(1.35, 1.48), nwp=(5, 5), turn=U(60, 110), leg=U(10.5, 13.0)),
    "terrain-leg": dict(dens=U(0.060, 0.070), wind=U(6.0, 6.8), vel=U(3.30, 3.50), alt=U(0.55, 0.65),
                        vox=0.1, nwp=(4, 4), turn=U(60, 72), leg=U(12.0, 15.0),
                        pole=dict(mode="mid", h=5.0, r=U(0.021, 0.023), n=3)),
    "terrain-turn": dict(dens=U(0.060, 0.070), wind=U(0.15, 0.30), vel=U(3.35, 3.50), alt=U(0.52, 0.57),
                         vox=0.1, nwp=(5, 6), turn=U(70, 95), leg=U(8.5, 10.5),
                         pole=dict(mode="near", h=1.12, r=U(0.024, 0.026), n=3)),
}
SLOTS = {
    "tight": ["pole-coarse", "pole-high", "pole-turn", "pole-turn", "pole-low",
              "tree-leg", "tree-turn", "tree-turn", "terrain-leg", "terrain-turn"],
    "wide": ["pole-coarse", "pole-dense", "pole-turn", "pole-low",
             "tree-gust-turn", "tree-gust-turn", "tree-gust-long", "tree-gust-low",
             "terrain-leg", "terrain-turn"],
}
TIGHT_CW = {"pole-coarse": U(4.15, 4.45), "pole-high": U(3.5, 3.7), "pole-turn": U(3.6, 4.3),
            "pole-low": U(3.5, 3.7), "tree-leg": U(2.0, 2.1), "tree-turn": U(2.0, 2.2),
            "terrain-leg": U(3.0, 4.0), "terrain-turn": U(3.6, 4.3)}
WIDE_CW = U(4.51, 4.58)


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


def route(rng, nwp, tr, lr, first=None):
    for _ in range(50000):
        w = [[rng.uniform(-LIM + 1, LIM - 1), rng.uniform(-LIM + 1, LIM - 1)]]
        h = rng.uniform(0, 2 * math.pi)
        ok = True
        for k in range(nwp - 1):
            if k:
                h += math.radians(rng.uniform(*tr)) * rng.choice((-1, 1))
            L = rng.uniform(*(first if (k == 0 and first) else lr))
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


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))


def place_poles(rng, w, spec, cw):
    if not spec:
        return []
    cand = []
    if spec["mode"] == "mid":
        for f in (0.50, 0.30, 0.70, 0.40, 0.60):     # interleaved, so every leg gets poles
            for i in range(len(w) - 1):
                L = math.dist(w[i], w[i + 1])
                cand.append(at(w[i], w[i + 1], L * f, rng.uniform(-0.02, 0.02)))
    elif spec["mode"] == "mix":
        # mid-leg first on every leg, then just past each interior waypoint, then just before it
        for i in range(len(w) - 1):
            L = math.dist(w[i], w[i + 1])
            cand.append(at(w[i], w[i + 1], L * rng.uniform(0.45, 0.55), rng.uniform(-0.03, 0.03)))
        for i in range(1, len(w) - 1):
            cand.append(at(w[i], w[i + 1], rng.uniform(3.08, 3.20), rng.uniform(-0.03, 0.03)))
        for i in range(len(w) - 2):
            L = math.dist(w[i], w[i + 1])
            cand.append(at(w[i], w[i + 1], L - rng.uniform(3.08, 3.20), rng.uniform(-0.03, 0.03)))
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
    limit = min(spec.get("n", MAX_POLES), MAX_POLES)
    for p in cand:
        if len(out) >= limit:
            break
        if abs(p[0]) > AREA - 0.5 or abs(p[1]) > AREA - 0.5:
            continue
        if min(math.dist(p, q) for q in w) < POLE_WP_EXCL + 0.04:
            continue
        if min(seg_dist(p, w[i], w[i + 1]) for i in range(len(w) - 1)) > cw / 2 - 0.05:
            continue
        if out and min(math.dist(p, q) for q in out) < POLE_MIN_SEP + 0.05:
            continue
        out.append(p)
    return out


def scenario(rng, idx, fam, band):
    f = FAMILIES[fam]
    cw = rng.uniform(*(TIGHT_CW[fam] if band == "tight" else WIDE_CW))
    w = route(rng, rng.randint(*f["nwp"]), f["turn"], f["leg"], f.get("first"))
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
    order = {b: rng.sample(SLOTS[b], len(SLOTS[b])) for b in ("tight", "wide")}
    scen = []
    for k in range(n):
        band = "tight" if k % 2 == 0 else "wide"
        fam = order[band][(k // 2) % len(order[band])]
        scen.append(scenario(rng, k, fam, band))
    out = os.environ.get("F11_OUT", "/out")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "submission.json"), "w") as fh:
        json.dump({"submission": "yakawlang-portfolio-v3", "scenarios": scen}, fh, indent=1, sort_keys=True)


if __name__ == "__main__":
    main()
