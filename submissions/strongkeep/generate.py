"""Trellis. Stratified scenario search for the ICST 2027 synthetic forest."""
import json
import math
import os
import random
from pathlib import Path

# For each lane, reserve distinct strata before any within-stratum search.
PLAN = ("elbow", "elbow", "span", "span", "gate", "row", "row",
        "descent", "ridge", "rise")
HILLS = Path(__file__).with_name("hills.json")


def offset(p, q, fraction):
    return [u + (v - u) * fraction for u, v in zip(p, q)]


def route(rng, length, count):
    """Walk across the field, with a bounded fallback for the remaining turns."""
    theta = rng.uniform(-math.pi, math.pi)
    dx = length * math.cos(theta)
    dy = length * math.sin(theta)
    width = 15.9
    x = rng.uniform(-width + abs(dx) / 2, width - abs(dx) / 2)
    y = rng.uniform(-width + abs(dy) / 2, width - abs(dy) / 2)
    nodes = [[round(x + t*dx, 3), round(y + t*dy, 3)] for t in (-0.5, 0.5)]
    for _ in range(count - 2):
        a, b = nodes[-2:]
        angle = math.atan2(b[1]-a[1], b[0]-a[0])
        for _ in range(50):
            turn = rng.choice((-1, 1)) * rng.uniform(1.04, 2.55)
            step = rng.uniform(10.0, 23.5)
            p = [round(b[0] + step*math.cos(angle + turn), 3),
                 round(b[1] + step*math.sin(angle + turn), 3)]
            if max(map(abs, p)) < width and all(math.dist(p, u) > 7 for u in nodes):
                nodes.append(p)
                break
        else:
            break
    return nodes


def axes(nodes):
    for (x, y), (u, v) in zip(nodes, nodes[1:]):
        dx, dy = u - x, v - y
        yield x, y, dx, dy, 1 / (dx*dx + dy*dy)


def distance2(x, y, axis):
    a, b, dx, dy, norm = axis
    x, y = x - a, y - b
    t = min(1, max(0, (x*dx + y*dy) * norm))
    return (x - t*dx)**2 + (y - t*dy)**2


def pines(s):
    """Approximate the public scene sampler, before pruning at take-off."""
    rng = random.Random(s["seed"])
    lane = (s["corridor"] / 2)**2
    segments = list(axes(s["patrol"]))
    cells = {}
    remaining = int(4 * s["area"]**2 * s["density"])
    for _ in range(remaining * 12):
        x, y = rng.uniform(-s["area"], s["area"]), rng.uniform(-s["area"], s["area"])
        if any(distance2(x, y, a) < lane for a in segments):
            continue
        i, j = math.floor(x / 2), math.floor(y / 2)
        if any((x-u)**2 + (y-v)**2 < 4
               for a in (i-1, i, i+1) for b in (j-1, j, j+1)
               for u, v in cells.get((a, b), ())):
            continue
        cells.setdefault((i, j), []).append((x, y))
        species = rng.randrange(3)
        size = rng.uniform(0.55, 0.90 if species == 2 else 0.95)
        rng.random()  # orientation
        if species == 1:
            yield (x, y), size
        remaining -= 1
        if not remaining:
            return


def canopy_fit(s, elbow):
    """Reward multiple tall pines in one phase, with room on the approach."""
    nodes = s["patrol"]
    first = next(axes(nodes))
    best = []
    hazard = 0
    for p, scale in pines(s):
        d = math.sqrt(distance2(*p, first))
        if d > 3.8 or scale < 0.69:
            continue
        start = math.dist(nodes[0], p)
        if start < 3.6:
            hazard += 0.7 * scale
            continue
        # Larger pines bring the lower branches further into the lane.
        width = 2.68 * scale - d
        value = max(0, 1 + 1.6*width - 3.0*abs(scale - 0.942))
        near = min(math.dist(p, q) for q in nodes)
        if elbow:
            away = math.dist(nodes[1], p)
            if away < 3.3:
                best.append(value - 0.6*(away - d))
            else:
                hazard += 0.95 * value
        elif near > 5.6 and start < 16:
            best.append(value - 0.03*abs(start - 8.5))
        else:
            hazard += 0.25 * value
    top = sorted(best, reverse=True)
    return sum(v*w for v, w in zip(top, (1, 0.65, 0.3))) - hazard


def height(surf, p):
    x, y = [(q + 16) / 4 for q in p]
    i, j = int(x), int(y)
    return sum(surf[(i+a)*9 + j+b] * (1 - abs(x-i-a)) * (1 - abs(y-j-b))
               for a in (0, 1) for b in (0, 1)) / 100


def relief_fit(surf, a, b, kind):
    """Extract a height profile along the first chord."""
    z = [height(surf, offset(a, b, i/16)) for i in range(17)]
    delta = z[-1] - z[0]
    if kind == "descent":
        return -abs(delta + 0.43) - abs(z[5] - z[0] + 0.14)
    if kind == "rise":
        return -abs(delta - 0.27) - abs(z[3] - z[0] - 0.19)
    hump = max(z[i] - z[0] - delta*i/16 for i in range(4, 13))
    return hump - 0.5*abs(delta) - 1.5*abs(z[2] - z[0])


def stakes(s, rng, gate):
    """Short rows along the first segment and after one change of direction."""
    placed = []
    nodes = s["patrol"]
    for i, (a, b) in enumerate(zip(nodes, nodes[1:])):
        length = math.dist(a, b)
        u = rng.uniform(3.06, 3.15) if gate and i == 0 else rng.uniform(4.38, 4.86)
        step = rng.uniform(1.86, 2.51)
        while u < length - 3.3 and len(placed) < 9:
            p = [round(x, 3) for x in offset(a, b, u / length)]
            if (min(math.dist(p, q) for q in nodes) > 3.04 and
                    all(math.dist(p, q) > 1.7 for q in placed)):
                placed.append(p)
            u += step
    return placed


def case(rng, label, wide, kind, used, hills, budget=1152):
    def draw(lo, hi):
        return round(rng.uniform(lo, hi), 4)

    def fresh():
        while True:
            x = rng.randint(1, 100000)
            if x not in used and x not in hills:
                return x

    s = dict(id=label, area=20.0, voxel=0.1,
             obstacle=dict(type="poles", xy=[], height=4.6, radius=0.06))
    if kind in ("elbow", "span"):
        elbow = kind == "elbow"
        s.update(corridor=draw(4.515, 4.595) if wide else draw(2.72, 3.48),
                 density=draw(0.101, 0.114), wind=draw(4.2, 7.4) if elbow else draw(6.6, 7.95),
                 alt=draw(3.52, 3.95), ego_max_vel=draw(2.48, 3.28))
        target = (1.82 if wide else 3.12) if elbow else (2.04 if wide else 3.7)
        best, merit = None, -math.inf
        for trial in range(budget):
            if trial % 8 == 0:
                span = draw(9.5, 14.8) if elbow else draw(19, 27)
                path = route(rng, span, 5)
            option = dict(s, seed=fresh(), patrol=path)
            score = canopy_fit(option, elbow)
            if score > merit:
                best, merit = option, score
            if merit >= target:
                break
        s = best
    elif kind in ("gate", "row"):
        gate = kind == "gate"
        s.update(seed=fresh(), corridor=draw(5.2, 8.1) if wide else draw(3.8, 4.42),
                 density=draw(0.018, 0.037), wind=draw(0.4, 2.1), alt=draw(1.67, 2.34),
                 ego_max_vel=draw(2.94, 3.47))
        s["patrol"] = route(rng, draw(12, 16) if gate else draw(19.5, 24.8), 4)
        s["obstacle"].update(radius=draw(0.0205, 0.0265), height=draw(4.4, 4.95),
                             xy=stakes(s, rng, gate))
    else:
        # length, altitude, wind
        profiles = {"descent": ((13.1, 16.4), (0.519, 0.565), (0.08, 0.29)),
                    "ridge": ((18.2, 22.7), (0.596, 0.624), (5.98, 6.88)),
                    "rise": ((28.6, 31.35), (0.535, 0.578), (1.31, 2.12))}
        length, alt, wind = profiles[kind]
        s.update(corridor=draw(5.23, 6.84) if wide else draw(4.02, 4.46),
                 density=draw(0.016, 0.035), alt=draw(*alt), wind=draw(*wind),
                 ego_max_vel=draw(3.32, 3.48))
        available = [seed for seed in hills if seed not in used]
        choices = ((rng.choice(available), route(rng, draw(*length), 4)) for _ in range(240))

        def merit(option):
            seed, nodes = option
            return relief_fit(hills[seed], nodes[0], nodes[1], kind)

        s["seed"], s["patrol"] = max(choices, key=merit)
    used.add(s["seed"])
    return s


def generate(seed, n, budget=1152):
    if n != 2 * len(PLAN):
        raise ValueError("The ICST evaluation requires 20 scenarios.")
    rng = random.Random(seed)
    hills = {int(k): v for k, v in json.loads(HILLS.read_bytes()).items()}
    used = set()
    tests = [case(rng, f"s{i:03d}", i % 2 == 1, PLAN[i//2], used, hills, budget)
             for i in range(n)]
    return {"submission": "trellis-v1", "scenarios": tests}


if __name__ == "__main__":
    result = generate(int(os.environ["F11_SEED"]), int(os.environ["F11_N"]))
    output = Path("/out/submission.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes((json.dumps(result, sort_keys=True, indent=1) + "\n").encode())
