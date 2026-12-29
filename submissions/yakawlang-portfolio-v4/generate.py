#!/usr/bin/env python3
"""yakawlang-portfolio-v4: mechanism-targeted scenario portfolio for the UAV Perception Testing Track.

What changed from v3 (scored 0.653), based on v3's own evaluation flights (outcome per scenario and the
COLLISION verdict in f10.log) and the released training records:

* Six of v3's twenty slots reached the goal in all or most evaluations (tight terrain-turn, tight
  pole-coarse, one tight pole-turn, wide pole-dense, wide pole-turn, one wide tree-gust-turn).
  They are replaced.
* Neither band reached pole/body, and the wide band reached no tree/rotor. In the training records
  a pole whose top is within about 0.25 m of the cruise altitude gave pole/body in 8 of 32 flights,
  against about 1 in 20 elsewhere: the body meets the pole top while the rotor discs pass above it.
  Two new families fly thin poles of that height on the route line, one mid-leg (pole/body/leg) and
  one 3.09-3.17 m past each waypoint (pole/body/turn). Both bands get both.
* The wide band gets a gusty dense-forest family at mid altitude (2.4-3.0 m) aimed at tree/rotor;
  v3's near-ceiling gust families gave tree/body and its 1.4 m family gave terrain/body.
* The tight terrain-turn family (still air, 0.55 m) reached the goal in every evaluation; it is
  replaced by a gusty low family at 1.3-1.48 m with sharp turns, the region where terrain/body/turn
  appears in the training records and where v3's wide 1.4 m family struck terrain.

Families (target cells):

    pole-coarse     0.2 m map voxel, 6 waypoints, 8-9 thin tall poles mid-leg and near turns   pole / rotor
    pole-high       one thin pole mid-leg on each leg, high fast cruise                          pole / rotor, leg
    pole-turn       thin poles just past the 3 m waypoint exclusion, many sharp turns            pole / rotor, turn
    pole-low        very low still flight, short poles 3.1 m past the start point                pole / rotor, turn
    pole-body-leg   poles as tall as the cruise altitude, three per leg on the route line         pole / body, leg
    pole-body-turn  poles as tall as the cruise altitude, 3.09-3.17 m past each waypoint          pole / body, turn
    tree-leg        dense forest, strong wind, high fast cruise, shallow turns                   tree / leg
    tree-turn       dense forest, strong wind, high cruise, sharp turns                          tree / rotor, turn
    tree-gust-turn  densest forest, wind near 8 m/s, cruise near 4 m, one long then short legs   tree / body
    tree-gust-long  same weather, three long legs                                                 tree / body, leg
    tree-gust-low   same weather, cruise near 1.4 m                                               terrain, tree / body
    tree-gust-mid   same weather, cruise 2.4-3.0 m, faster                                        tree / rotor
    terrain-leg     lowest legal cruise, gusty wind, long legs, tall thin poles                  terrain / body, leg
    terrain-turn    lowest legal cruise, still air, short legs, short poles                      terrain / body, turn
    terrain-gust-turn  1.3-1.48 m cruise, wind near 8 m/s, dense forest, sharp short turns       terrain / body, turn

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
    "pole-body-leg": dict(dens=U(0.035, 0.050), wind=U(0.3, 1.2), vel=U(2.80, 3.20), alt=U(1.80, 2.60),
                          vox=0.2, nwp=(4, 4), turn=U(55, 80), leg=U(13.0, 16.0),
                          pole=dict(mode="line", h="alt", dh=U(-0.12, 0.08), r=U(0.021, 0.025), n=9, min_n=9)),
    "pole-body-turn": dict(dens=U(0.035, 0.050), wind=U(0.3, 1.2), vel=U(2.60, 3.00), alt=U(1.80, 2.60),
                           vox=0.2, nwp=(6, 6), turn=U(70, 120), leg=U(9.5, 13.0),
                           pole=dict(mode="past", h="alt", dh=U(-0.12, 0.08), r=U(0.021, 0.025), n=10, min_n=5)),
    "tree-gust-mid": dict(GUST, alt=U(2.40, 3.00), vel=U(2.90, 3.30), nwp=(5, 5), turn=U(90, 140),
                          leg=U(9.0, 13.0)),
    "terrain-gust-turn": dict(dens=U(0.100, 0.118), wind=U(7.50, 7.95), vel=U(2.30, 2.60), alt=U(1.30, 1.48),
                              vox=0.1, nwp=(6, 6), turn=U(110, 150), leg=U(8.5, 11.0), pole=None),
}
SLOTS = {
    "tight": ["pole-high", "pole-turn", "pole-low", "pole-body-leg", "pole-body-turn",
              "tree-leg", "tree-turn", "tree-turn", "terrain-leg", "terrain-gust-turn"],
    "wide": ["pole-coarse", "pole-low", "pole-body-leg", "pole-body-turn",
             "tree-gust-turn", "tree-gust-long", "tree-gust-low", "tree-gust-mid",
             "terrain-leg", "terrain-turn"],
}
TIGHT_CW = {"pole-body-leg": U(3.6, 4.4), "pole-body-turn": U(3.6, 4.4), "terrain-gust-turn": U(3.0, 4.0),
            "pole-high": U(3.5, 3.7), "pole-turn": U(3.6, 4.3),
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
    elif spec["mode"] == "line":
        # three poles on the route line of every leg, at 30, 50 and 70 percent, legs interleaved
        for f in (0.50, 0.30, 0.70):
            for i in range(len(w) - 1):
                L = math.dist(w[i], w[i + 1])
                cand.append(at(w[i], w[i + 1], L * (f + rng.uniform(-0.02, 0.02)), rng.uniform(-0.02, 0.02)))
    elif spec["mode"] == "past":
        # one pole 3.09-3.17 m past every waypoint except the last, so a strike falls inside the turn radius
        for i in range(len(w) - 1):
            cand.append(at(w[i], w[i + 1], rng.uniform(3.09, 3.17), rng.uniform(-0.02, 0.02)))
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
    spec = f["pole"]
    for _ in range(200):          # a self-crossing route can put a later waypoint next to a pole: draw again
        w = route(rng, rng.randint(*f["nwp"]), f["turn"], f["leg"], f.get("first"))
        xy = place_poles(rng, w, spec, cw)
        if not spec or len(xy) >= spec.get("min_n", 0):
            break
    alt = round(rng.uniform(*f["alt"]), 3)
    if not spec:
        ph = 5.0
    elif spec["h"] == "alt":
        ph = round(min(5.0, max(1.0, alt + rng.uniform(*spec["dh"]))), 3)
    else:
        ph = spec["h"]
    return {
        "id": f"s{idx:03d}",
        "seed": rng.randint(1, 100000),
        "area": AREA,
        "voxel": f["vox"],
        "corridor": round(cw, 2),
        "density": round(rng.uniform(*f["dens"]), 4),
        "wind": round(rng.uniform(*f["wind"]), 2),
        "ego_max_vel": round(rng.uniform(*f["vel"]), 2),
        "alt": alt,
        "patrol": w,
        "obstacle": {"type": "poles", "xy": xy,
                     "radius": round(rng.uniform(*spec["r"]), 4) if spec else 0.025,
                     "height": ph},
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
        json.dump({"submission": "yakawlang-portfolio-v4", "scenarios": scen}, fh, indent=1, sort_keys=True)


if __name__ == "__main__":
    main()
