"""Scenario generator for the ICST 2027 UAV Perception Testing Track. Standard library only.

The forest and the ground of a scene follow from its seed, so the generator computes both before it chooses a scene.
Each scenario aims at one kind of failure; see README.md.
"""
import json
import math
import os
import random

AREA, LIMIT = 20.0, 16.9
TAU = 2 * math.pi
PINE = "pine"


# ------------------------------------------------------------------ scene from the seed
def forest(seed, density, corridor, route):
    """(x, y, kind, scale) of each tree, in the order in which the scene places them"""
    g = random.Random(seed)
    want = int(density * (2 * AREA) ** 2)
    trees, half = [], corridor / 2
    cells = {}
    while len(trees) < want:
        x, y = g.uniform(-AREA, AREA), g.uniform(-AREA, AREA)
        if lane_distance(x, y, route) < half:
            continue
        i, j = int(x // 2), int(y // 2)
        if any(math.hypot(x - t[0], y - t[1]) < 2.0
               for a in (i - 1, i, i + 1) for b in (j - 1, j, j + 1) for t in cells.get((a, b), ())):
            continue
        kind = g.choice(("spruce", PINE, "birch"))
        scale = g.uniform(0.55, 0.95)
        g.random()
        trees.append((x, y, kind, scale))
        cells.setdefault((i, j), []).append((x, y))
    return trees


class Pcg64:
    """numpy.random.default_rng(seed).random(), written out so that the image needs no packages"""
    M32, M64, M128 = (1 << 32) - 1, (1 << 64) - 1, (1 << 128) - 1

    def __init__(self, seed):
        m, c = self.M32, [0x43B0D7E5]

        def scramble(v):
            v = (v ^ c[0]) & m
            c[0] = c[0] * 0x931E8875 & m
            v = v * c[0] & m
            return v ^ (v >> 16)

        def mix(x, y):
            r = (x * 0xCA01F9DD - y * 0x4973F715) & m
            return r ^ (r >> 16)

        pool = [scramble(seed if i == 0 else 0) for i in range(4)]
        for i in range(4):
            for j in range(4):
                if i != j:
                    pool[j] = mix(pool[j], scramble(pool[i]))
        k, w = 0x8B51F9DD, []
        for i in range(8):
            v = (pool[i % 4] ^ k) & m
            k = k * 0x58F38DED & m
            v = v * k & m
            w.append(v ^ (v >> 16))
        a = [w[2 * i] | w[2 * i + 1] << 32 for i in range(4)]
        self.inc = ((a[2] << 64 | a[3]) << 1 | 1) & self.M128
        self.state = 0
        self.step()
        self.state = (self.state + (a[0] << 64 | a[1])) & self.M128
        self.step()

    def step(self):
        self.state = (self.state * 0x2360ED051FC65DA44385DF649FCCF645 + self.inc) & self.M128

    def random(self):
        self.step()
        x, r = (self.state >> 64 ^ self.state) & self.M64, self.state >> 122
        x = (x >> r | x << (64 - r)) & self.M64 if r else x
        return (x >> 11) / 9007199254740992.0


def ground(seed):
    """height of the ground up to a constant"""
    g, waves = Pcg64(seed), []
    for f, a in ((0.035, 0.78), (0.07, 0.33), (0.15, 0.132)):
        p, q = g.random() * TAU, g.random() * TAU
        waves.append((f, a, p, q, f * (0.7 + 0.6 * g.random())))
    return lambda x, y: sum(a * math.sin(f * x + p) * math.cos(k * y + q) for f, a, p, q, k in waves)


# ------------------------------------------------------------------ geometry
def lane_distance(x, y, route):
    best = 1e9
    for (ax, ay), (bx, by) in zip(route, route[1:]):
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(x - ax - t * dx, y - ay - t * dy))
    return best


def make_route(rng, points, first=(13.0, 20.0)):
    """random route: legs of 10 to 21 m, turns of 60 to 145 degrees, no leg close to an earlier one"""
    while True:
        x, y, h = rng.uniform(-LIMIT, LIMIT), rng.uniform(-LIMIT, LIMIT), rng.uniform(0, TAU)
        route = [[round(x, 2), round(y, 2)]]
        for i in range(points - 1):
            step = rng.uniform(*first) if i == 0 else rng.uniform(10.0, 21.0)
            if i:
                h += rng.choice((-1, 1)) * math.radians(rng.uniform(60, 145))
            x, y = x + step * math.cos(h), y + step * math.sin(h)
            if max(abs(x), abs(y)) > LIMIT:
                break
            route.append([round(x, 2), round(y, 2)])
        if len(route) == points and all(
                math.dist(a, b) > 6.5 for i, a in enumerate(route) for b in route[:i]):
            return route


def on_first_leg(route, distances):
    (ax, ay), (bx, by) = route[:2]
    n = math.hypot(bx - ax, by - ay)
    return [[round(ax + s * (bx - ax) / n, 3), round(ay + s * (by - ay) / n, 3)] for s in distances]


# Chance that the vehicle hits a tree once it gets there: a logistic model fitted to the published flights.
WEIGHT = dict(
    base=-0.31, birch=-2.48, spruce=-3.33,       # base = pine, whose branches reach furthest
    reach=1.46, far_reach=-0.48,                  # metres by which the branches pass the centre line
    start=-1.81,                                  # the scene clears trees near the take-off point
    before_inner=0.73, before_outer=-0.42,        # position relative to the turn
    after_inner=-1.04, after_outer=-0.73, beyond=-1.57, end=-0.39,
    wide=-0.63, alt=0.40, wind=0.16, speed=0.15, first_leg=0.14)
# share of the strikes that count as "turn", by the distance of the trunk from the closest waypoint
TURN_SHARE = ((1.5, 1.0), (2.5, 0.86), (3.5, 0.73), (4.5, 0.45), (5.5, 0.16), (1e9, 0.0))


def meetings(trees, route):
    """trees within 3 m of the centre line, in the order in which the vehicle meets them"""
    found, start = [], 0.0
    for i, ((ax, ay), (bx, by)) in enumerate(zip(route, route[1:])):
        n = math.hypot(bx - ax, by - ay)
        for x, y, kind, scale in trees:
            s = max(0.0, min(n, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / n))
            d = math.dist((x, y), (ax + s * (bx - ax) / n, ay + s * (by - ay) / n))
            if d < 3.0:
                found.append((start + s, d, x, y, kind, scale, i))
        start += n
    return sorted(found)


def strike_chances(trees, s, until=1e9):
    """chance that the first strike of the flight is at a tree near a waypoint, and on a leg"""
    route, w = s["patrol"], WEIGHT
    common = (w["base"] + w["alt"] * (s["alt"] - 3.4) + w["wind"] * (s["wind"] - 5) / 3
              + w["speed"] * (s["ego_max_vel"] - 2.8) + w["wide"] * (s["corridor"] > 4.5))
    alive, turn, leg = 1.0, 0.0, 0.0
    for along, d, x, y, kind, scale, i in meetings(trees, route):
        if along > until:
            break
        reach = max(-1.4, min(1.4, 2.684 * scale - d))
        z = common + w["reach"] * reach + w["far_reach"] * max(0.0, reach - 0.5) + w["first_leg"] * (i == 0)
        z += w.get(kind, 0.0) + w["start"] * (math.dist((x, y), route[0]) < 4.8)
        k = min(range(len(route)), key=lambda j: math.dist((x, y), route[j]))
        near = math.dist((x, y), route[k])
        if near < 3.6 and k == len(route) - 1:
            z += w["end"]
        elif near < 3.6 and k:
            (ax, ay), (bx, by), (cx, cy) = route[k - 1:k + 2]
            n, m = math.hypot(bx - ax, by - ay), math.hypot(cx - bx, cy - by)
            ux, uy, vx, vy = (bx - ax) / n, (by - ay) / n, (cx - bx) / m, (cy - by) / m
            ahead = (x - bx) * ux + (y - by) * uy
            inner = ((y - by) * ux - (x - bx) * uy) * (ux * vy - uy * vx) >= 0
            z += w["beyond" if ahead > 1.5 else ("after_" if ahead > 0 else "before_") + ("inner" if inner else "outer")]
        p = alive / (1 + math.exp(-z))
        share = next(v for limit, v in TURN_SHARE if near < limit)
        turn, leg, alive = turn + p * share, leg + p * (1 - share), alive - p
    return turn, leg


# ------------------------------------------------------------------ scenarios
def tree_scene(rng, wide, at_turn):
    """out of many scenes, the one with the best chance of a tree strike of the wanted kind"""
    best = None
    for _ in range(1200 if wide else 300):
        s = dict(corridor=round(rng.uniform(4.505, 4.53) if wide else rng.uniform(2.0, 2.3), 3),
                 density=round(rng.uniform(0.11, 0.1195) if wide else rng.uniform(0.09, 0.119), 4),
                 patrol=make_route(rng, rng.choice((4, 5, 6) if at_turn else (3, 4)), (10.0, 20.0)),
                 seed=rng.randint(1, 100000), voxel=0.1,
                 alt=round(rng.uniform(3.9, 4.0) if wide else rng.uniform(2.9, 3.7), 3),
                 wind=round(rng.uniform(6.0, 7.6), 2), ego_max_vel=round(rng.uniform(2.6, 3.3), 2),
                 obstacle=dict(type="poles", xy=[], radius=0.03, height=4.0))
        chances = strike_chances(forest(s["seed"], s["density"], s["corridor"], s["patrol"]), s)
        value = chances[0 if at_turn else 1]
        if best is None or value > best[0]:
            best = (value, s)
    return best[1]


def pole_scene(rng, wide, kind):
    """a scene with thin poles on the centre line of the first leg"""
    while True:
        low = kind.startswith("ground")
        corridor = round(rng.uniform(4.51, 5.2) if wide else rng.uniform(4.0, 4.49), 3)
        density = round(rng.uniform(0.04, 0.06) if low else rng.uniform(0.075, 0.09), 4)
        route = make_route(rng, rng.choice((3, 4, 5)), (14.0, 20.0))
        seed = rng.randint(1, 100000)
        if low:
            alt = round(rng.uniform(0.57, 0.6), 3)
            z = ground(seed)
            (ax, ay), (bx, by) = route[:2]
            n = math.dist(*route[:2])
            clear = [alt + z(ax, ay) - z(ax + s * (bx - ax) / n, ay + s * (by - ay) / n)
                     for s in range(0, 13)]
            if min(clear) < 0.48 or max(clear) > 0.72:
                continue                                     # the first leg must be nearly level
        else:
            alt = round(rng.uniform(3.55, 3.7), 3)
        if kind == "ground, turn":
            xy, height, voxel, wind = on_first_leg(route, (3.1, 5.1, 7.1)), rng.uniform(1.03, 1.07), 0.1, rng.uniform(0.05, 0.25)
        elif kind == "ground, leg":
            s = rng.uniform(8.1, 8.4)
            xy, height, voxel, wind = on_first_leg(route, (s, s + 2.4)), 5.0, 0.1, rng.uniform(6.2, 6.6)
        elif kind == "pole, turn":
            xy, height, voxel, wind = on_first_leg(route, (rng.uniform(3.07, 3.15),)), 5.0, 0.1, rng.uniform(2.05, 2.3)
        else:
            xy, height, voxel, wind = on_first_leg(route, (rng.uniform(3.5, 3.75),)), 5.0, 0.1, rng.uniform(2.05, 2.3)
        s = dict(corridor=corridor, density=density, patrol=route, seed=seed, voxel=voxel, alt=alt,
                 wind=round(wind, 2), ego_max_vel=round(rng.uniform(3.42, 3.5), 2),
                 obstacle=dict(type="poles", xy=xy, height=round(height, 2),
                               radius=round(rng.uniform(0.022, 0.025), 4)))
        if any(math.dist(p, w) < 3.05 for p in xy for w in route):
            continue
        if low or sum(strike_chances(forest(seed, density, corridor, route), s, until=6.0)) < 0.06:
            return s                                         # no tree is likely to be hit before the pole


PLAN = ("pole, turn", "pole, leg", "ground, turn", "ground, leg", "tree, turn",
        "tree, leg", "pole, leg", "tree, turn", "tree, leg", "tree, turn")


def build(seed, n):
    rng = random.Random(seed)
    scenarios = []
    for i in range(n):
        kind, wide = PLAN[i // 2 % len(PLAN)], i % 2 == 1
        s = (tree_scene(rng, wide, kind == "tree, turn") if kind.startswith("tree")
             else pole_scene(rng, wide, kind))
        scenarios.append(dict(s, id=f"s{i:03d}", area=AREA))
    return json.dumps({"submission": "strike-odds-v1", "scenarios": scenarios}, indent=1, sort_keys=True) + "\n"


if __name__ == "__main__":
    text = build(int(os.environ["F11_SEED"]), int(os.environ["F11_N"]))
    os.makedirs("/out", exist_ok=True)
    with open("/out/submission.json", "w", encoding="utf-8") as f:
        f.write(text)
