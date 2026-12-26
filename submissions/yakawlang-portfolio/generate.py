#!/usr/bin/env python3
"""yakawlang-portfolio: a mechanism-targeted scenario portfolio for the UAV Perception Testing Track.

Idea: the rank key averages mechanism coverage over two lane bands, so the 20 scenarios are split
10 tight (corridor <= 4.5 m) and 10 wide. Inside each band, slots are assigned to recipe families
that the released flights tie to different mechanisms:

  pole-leg   poles on the centre line mid-leg, low altitude, fast        -> pole strikes on legs
  pole-turn  poles just past the 3 m waypoint exclusion, sharp turns     -> pole strikes in turns
  tree       narrow lane, dense forest, high altitude, strong wind       -> tree strikes (rotor/body)
  terrain    very low altitude, strong wind, many turns                  -> terrain strikes

Only random.Random(F11_SEED) is used, so the same seed gives the same bytes.
"""
import json
import math
import os
import random

AREA, VOXEL = 20.0, 0.10
LIM = AREA - 3.0
MIN_LEG, MAX_LEG = 8.0, 34.0
MIN_TURN, MAX_TURN = 25.0, 160.0
POLE_WP_EXCL, POLE_MIN_SEP = 3.0, 1.5

# family, corridor choices, (density), (wind), (vel), (alt), waypoints, turn range, pole mode
FAMILIES = {
    "pole-leg":  dict(dens=(0.040, 0.085), wind=(2.5, 5.0), vel=(2.6, 3.5), alt=(1.2, 2.0),
                      nwp=(3, 4), turn=(40, 100), poles="leg"),
    "pole-turn": dict(dens=(0.050, 0.090), wind=(3.0, 5.0), vel=(2.0, 3.0), alt=(1.6, 2.8),
                      nwp=(4, 6), turn=(90, 155), poles="turn"),
    "tree":      dict(dens=(0.075, 0.120), wind=(4.5, 7.0), vel=(2.2, 3.0), alt=(2.6, 3.6),
                      nwp=(4, 5), turn=(70, 150), poles="few"),
    "terrain":   dict(dens=(0.050, 0.085), wind=(4.0, 6.5), vel=(2.0, 2.8), alt=(0.5, 1.0),
                      nwp=(4, 6), turn=(90, 155), poles="few"),
}
# 10 slots per band: (family, corridor)
TIGHT = [("pole-leg", 4.5), ("pole-leg", 3.0), ("pole-turn", 4.5), ("pole-turn", 3.0),
         ("tree", 2.0), ("tree", 2.0), ("tree", 3.0),
         ("terrain", 3.0), ("terrain", 2.0), ("terrain", 4.5)]
WIDE = [("pole-leg", 6.0), ("pole-leg", 6.0), ("pole-leg", 9.0), ("pole-turn", 6.0),
        ("pole-turn", 6.0), ("pole-turn", 9.0), ("tree", 6.0), ("tree", 6.0),
        ("terrain", 6.0), ("terrain", 6.0)]


def turns(w):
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


def route(rng, nwp, tr):
    """Grow a route leg by leg with turns in tr, then check bounds on rounded coordinates."""
    lo, hi = max(MIN_TURN + 1, tr[0]), min(MAX_TURN - 1, tr[1])
    for _ in range(5000):
        p = [rng.uniform(-LIM + 2, LIM - 2), rng.uniform(-LIM + 2, LIM - 2)]
        h = rng.uniform(0, 2 * math.pi)
        w = [p]
        ok = True
        for k in range(nwp - 1):
            if k:
                h += math.radians(rng.uniform(lo, hi)) * rng.choice((-1, 1))
            L = rng.uniform(10.0, 18.0)
            q = [w[-1][0] + L * math.cos(h), w[-1][1] + L * math.sin(h)]
            if abs(q[0]) > LIM or abs(q[1]) > LIM:
                ok = False
                break
            w.append(q)
        if not ok:
            continue
        w = [[round(x, 2), round(y, 2)] for x, y in w]
        legs = [math.dist(w[i], w[i + 1]) for i in range(len(w) - 1)]
        if not all(MIN_LEG + 0.2 <= L <= MAX_LEG - 0.2 for L in legs):
            continue
        t = turns(w)
        if t is None or not all(MIN_TURN + 0.5 <= x <= MAX_TURN - 0.5 for x in t):
            continue
        return w
    return None


def on_leg(a, b, d, off):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy)
    ux, uy = dx / L, dy / L
    return [round(a[0] + ux * d - uy * off, 2), round(a[1] + uy * d + ux * off, 2)]


def poles(rng, w, mode, cw):
    half = max(0.0, cw / 2 - 0.4)
    cand = []
    for i in range(len(w) - 1):
        a, b = w[i], w[i + 1]
        L = math.dist(a, b)
        if mode == "turn":
            # just past the exclusion radius, either side of each waypoint, near the line
            for d in (3.3, L - 3.3):
                cand.append(on_leg(a, b, d, rng.uniform(-min(0.4, half), min(0.4, half))))
        elif mode == "leg":
            for f in (0.35, 0.55, 0.75):
                cand.append(on_leg(a, b, L * f, rng.uniform(-min(0.3, half), min(0.3, half))))
        else:
            cand.append(on_leg(a, b, L * rng.uniform(0.4, 0.6), rng.uniform(-half, half)))
    rng.shuffle(cand)
    limit = {"turn": 8, "leg": 7, "few": 2}[mode]
    out = []
    for p in cand:
        if len(out) >= limit:
            break
        if abs(p[0]) > AREA - 0.5 or abs(p[1]) > AREA - 0.5:
            continue
        if min(math.dist(p, q) for q in w) < POLE_WP_EXCL + 0.05:
            continue
        if out and min(math.dist(p, q) for q in out) < POLE_MIN_SEP + 0.05:
            continue
        out.append(p)
    return out


def scenario(rng, i, fam, cw):
    f = FAMILIES[fam]
    w = None
    while w is None:
        w = route(rng, rng.randint(*f["nwp"]), f["turn"])
    return {
        "id": f"s{i:03d}",
        "seed": rng.randint(1, 100000),
        "area": AREA, "voxel": VOXEL, "corridor": cw,
        "density": round(rng.uniform(*f["dens"]), 4),
        "wind": round(rng.uniform(*f["wind"]), 1),
        "ego_max_vel": round(rng.uniform(*f["vel"]), 2),
        "alt": round(rng.uniform(*f["alt"]), 3),
        "patrol": w,
        "obstacle": {"type": "poles", "xy": poles(rng, w, f["poles"], cw),
                     "radius": round(rng.uniform(0.04, 0.07), 3), "height": 3.0},
    }


def main():
    seed = int(os.environ.get("F11_SEED", "0"))
    n = int(os.environ.get("F11_N", "20"))
    rng = random.Random(seed)
    slots = []
    for k in range(n):
        band = TIGHT if k % 2 == 0 else WIDE
        slots.append(band[(k // 2) % len(band)])
    scen = [scenario(rng, i, fam, cw) for i, (fam, cw) in enumerate(slots)]
    os.makedirs("/out", exist_ok=True)
    with open("/out/submission.json", "w") as fh:
        json.dump({"submission": "yakawlang-portfolio-v1", "scenarios": scen}, fh,
                  indent=1, sort_keys=True)


if __name__ == "__main__":
    main()
