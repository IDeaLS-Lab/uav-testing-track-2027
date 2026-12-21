#!/usr/bin/env python3
"""ICST 2027 UAV Perception Testing Track — custom generator v1 (lemonxiny55).

Physics-targeted, dual-band (10 tight + 10 wide) scenario generator with explicit
A/B ablations on voxel resolution and pole radius, built strictly on the Python
standard library for deterministic, offline, read-only container execution.

Interface:
  in   F11_SEED (int, default 0), F11_N (int, default 20)
       optional F11_OUT (path override for local testing; defaults to /out/submission.json)
  out  /out/submission.json (or F11_OUT if set)
  exit 0
"""
import hashlib
import json
import math
import os
import random

SUBMISSION_NAME = "lemonxiny55"

# Official validator constants (mirrored from starter_kit/validate.py).
AREA = 20.0
MARGIN = 3.0
MIN_WP, MAX_WP = 2, 6
MIN_LEG, MAX_LEG = 8.0, 34.0
MIN_TURN_DEG, MAX_TURN_DEG = 25.0, 160.0
POLE_WP_EXCL = 3.0
POLE_MIN_SEP = 1.5
MAX_POLES = 10
SWEPT = 0.444

# Strict safety margins used during placement (rounded coordinates are still checked
# against both these targets and exact validator limits).
SAFE_WP_EXCL = 3.05
SAFE_POLE_SEP = 1.55


# ---------------------------------------------------------------------------
# Geometry & exact validator-aligned checks
# ---------------------------------------------------------------------------
def seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0.0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def turn_deg(a, b, c):
    ux, uy = b[0] - a[0], b[1] - a[1]
    vx, vy = c[0] - b[0], c[1] - b[1]
    nu, nv = math.hypot(ux, uy), math.hypot(vx, vy)
    if nu < 1e-12 or nv < 1e-12:
        return 180.0
    cosv = max(-1.0, min(1.0, (ux * vx + uy * vy) / (nu * nv)))
    return math.degrees(math.acos(cosv))


def route_turns(wps):
    return [turn_deg(wps[i - 1], wps[i], wps[i + 1]) for i in range(1, len(wps) - 1)]


def route_legs(wps):
    return [math.hypot(wps[i + 1][0] - wps[i][0], wps[i + 1][1] - wps[i][1])
            for i in range(len(wps) - 1)]


def check_route_valid(wps, area=AREA, leg_lo=MIN_LEG, leg_hi=MAX_LEG,
                      turn_lo=MIN_TURN_DEG, turn_hi=MAX_TURN_DEG):
    if not (MIN_WP <= len(wps) <= MAX_WP):
        return False
    lim = area - MARGIN
    for w in wps:
        if abs(w[0]) > lim or abs(w[1]) > lim:
            return False
    for L in route_legs(wps):
        if not (leg_lo <= L <= leg_hi and MIN_LEG <= L <= MAX_LEG):
            return False
    for t in route_turns(wps):
        if not (turn_lo <= t <= turn_hi and MIN_TURN_DEG <= t <= MAX_TURN_DEG):
            return False
    return True


def pole_ok(p, wps, placed, corridor, area=AREA, wp_excl=SAFE_WP_EXCL, sep=SAFE_POLE_SEP):
    if abs(p[0]) > area or abs(p[1]) > area:
        return False
    lane = min(seg_dist(p, wps[k], wps[k + 1]) for k in range(len(wps) - 1))
    if lane > corridor / 2.0 - 1e-6:
        return False
    if min(math.hypot(p[0] - w[0], p[1] - w[1]) for w in wps) < wp_excl:
        return False
    for q in placed:
        if math.hypot(p[0] - q[0], p[1] - q[1]) < sep:
            return False
    return True


def route_stations(wps):
    out, acc = [], 0.0
    for j in range(len(wps) - 1):
        a, b = wps[j], wps[j + 1]
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        out.append((acc, a, b, L))
        acc += L
    return out, acc


def pole_frame(p, segs):
    best = None
    for s0, a, b, L in segs:
        if L <= 0.0:
            continue
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        t = (p[0] - a[0]) * ux + (p[1] - a[1]) * uy
        tc = max(0.0, min(L, t))
        lat = (p[0] - a[0]) * (-uy) + (p[1] - a[1]) * ux
        d = math.hypot(p[0] - (a[0] + ux * tc), p[1] - (a[1] + uy * tc))
        if best is None or d < best[0]:
            best = (d, s0 + tc, lat)
    return (best[1], best[2]) if best else (0.0, 0.0)


def free_lat_width(xy, wps, corridor, radius):
    """Exact mirror of validate.py check_navigable()."""
    if not xy:
        return None
    segs, total = route_stations(wps)
    half = corridor / 2.0 - SWEPT
    if half <= 0.0:
        return -1.0
    framed = [pole_frame(p, segs) for p in xy]
    reach = radius + SWEPT
    worst = half * 2.0
    step = 0.10
    n = int(total / step) + 1
    for i in range(n + 1):
        sta = min(total, i * step)
        blocked = []
        for ps, lat in framed:
            if abs(sta - ps) <= reach:
                dx = max(0.0, reach * reach - (sta - ps) * (sta - ps)) ** 0.5
                blocked.append((lat - dx, lat + dx))
        free = half * 2.0
        if blocked:
            blocked.sort()
            merged = [list(blocked[0])]
            for lo, hi in blocked[1:]:
                if lo <= merged[-1][1]:
                    merged[-1][1] = max(merged[-1][1], hi)
                else:
                    merged.append([lo, hi])
            edges, cur = [], -half
            for lo, hi in merged:
                if lo > cur:
                    edges.append(lo - cur)
                cur = max(cur, hi)
            if cur < half:
                edges.append(half - cur)
            free = max(edges) if edges else 0.0
        if free < worst:
            worst = free
    return worst


def line_of_sight_gap(xy, wps, corridor, radius):
    """Remaining straight-line lateral clearance after projecting all poles on each leg onto its cross-section."""
    if not xy:
        return corridor - 2.0 * SWEPT
    segs, _ = route_stations(wps)
    half = corridor / 2.0 - SWEPT
    reach = radius + SWEPT
    by_seg = {}
    for p in xy:
        best = None
        for idx, (_s0, a, b, L) in enumerate(segs):
            if L <= 0.0:
                continue
            ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
            t = (p[0] - a[0]) * ux + (p[1] - a[1]) * uy
            tc = max(0.0, min(L, t))
            lat = (p[0] - a[0]) * (-uy) + (p[1] - a[1]) * ux
            d = math.hypot(p[0] - (a[0] + ux * tc), p[1] - (a[1] + uy * tc))
            if best is None or d < best[0]:
                best = (d, idx, lat)
        if best is not None:
            by_seg.setdefault(best[1], []).append(best[2])
    worst_los = half * 2.0
    for lats in by_seg.values():
        intervals = sorted((lat - reach, lat + reach) for lat in lats)
        merged = [list(intervals[0])]
        for lo, hi in intervals[1:]:
            if lo <= merged[-1][1]:
                merged[-1][1] = max(merged[-1][1], hi)
            else:
                merged.append([lo, hi])
        edges, cur = [], -half
        for lo, hi in merged:
            if lo > cur:
                edges.append(lo - cur)
            cur = max(cur, hi)
        if cur < half:
            edges.append(half - cur)
        gap = max(edges) if edges else 0.0
        if gap < worst_los:
            worst_los = gap
    return worst_los


def seg_point(a, b, s_along, lat):
    """Point at arc-length s_along from a toward b, offset laterally by lat."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy)
    ux, uy = dx / L, dy / L
    px = a[0] + ux * s_along - uy * lat
    py = a[1] + uy * s_along + ux * lat
    return [round(px, 2), round(py, 2)]


# ---------------------------------------------------------------------------
# Constructive route builder (fast and deterministic even for 145-158 deg turns)
# ---------------------------------------------------------------------------
def build_route(rng, n_wp, turn_lo, turn_hi, leg_lo=10.0, leg_hi=28.0,
                min_longest_leg=None, min_wp_sep=4.5, max_tries=4000):
    """Build a rounded polyline satisfying leg, turn, margin, and optional longest-leg rules."""
    lim = AREA - MARGIN
    for attempt in range(max_tries):
        # Slightly relax non-critical leg bounds only if needed late in retries
        cur_leg_lo = leg_lo if attempt < max_tries // 2 else max(8.5, leg_lo - 2.0)
        cur_wp_sep = min_wp_sep if attempt < max_tries // 2 else 3.2

        # Start inside field; bias toward outer region for longer legs
        x0 = round(rng.uniform(-lim * 0.92, lim * 0.92), 2)
        y0 = round(rng.uniform(-lim * 0.92, lim * 0.92), 2)
        wps = [[x0, y0]]
        heading = rng.uniform(0.0, 2.0 * math.pi)
        turn_sign = rng.choice((-1.0, 1.0))

        ok = True
        for idx in range(1, n_wp):
            placed_next = False
            for _ in range(25):
                if idx == 1:
                    h = heading + rng.uniform(-0.35, 0.35)
                else:
                    # Alternate turn sign preferentially to zig-zag cleanly inside the box
                    sgn = turn_sign if rng.random() < 0.80 else -turn_sign
                    delta = math.radians(rng.uniform(turn_lo + 0.3, turn_hi - 0.3))
                    h = heading + sgn * delta
                L = rng.uniform(cur_leg_lo, leg_hi)
                nx = round(wps[-1][0] + L * math.cos(h), 2)
                ny = round(wps[-1][1] + L * math.sin(h), 2)
                if abs(nx) > lim or abs(ny) > lim:
                    continue
                cand = [nx, ny]
                # Check leg length on rounded coordinates
                seg_l = math.hypot(nx - wps[-1][0], ny - wps[-1][1])
                if not (cur_leg_lo <= seg_l <= leg_hi and MIN_LEG <= seg_l <= MAX_LEG):
                    continue
                # Check exact turn on rounded coordinates
                if len(wps) >= 2:
                    t = turn_deg(wps[-2], wps[-1], cand)
                    if not (turn_lo <= t <= turn_hi):
                        continue
                # Keep non-adjacent waypoints reasonably separated so poles fit around turns
                if any(math.hypot(nx - w[0], ny - w[1]) < cur_wp_sep for w in wps[:-1]):
                    continue
                wps.append(cand)
                heading = math.atan2(ny - wps[-2][1], nx - wps[-2][0])
                if idx >= 2:
                    turn_sign = -turn_sign
                placed_next = True
                break
            if not placed_next:
                ok = False
                break

        if not ok:
            continue
        if not check_route_valid(wps, AREA, MIN_LEG, MAX_LEG, turn_lo, turn_hi):
            continue
        if min_longest_leg is not None and max(route_legs(wps)) < min_longest_leg:
            continue
        return wps

    # Deterministic safe fallback inside validator bounds (should rarely trigger)
    return build_fallback_route(rng, n_wp, turn_lo, turn_hi)


def build_fallback_route(rng, n_wp, turn_lo, turn_hi):
    """Compact deterministic zig-zag route guaranteed to stay inside +-17 m."""
    mid_turn = 0.5 * (turn_lo + turn_hi)
    # Construct alternating horizontal zig-zag with controlled turn angle
    # Exterior heading change = mid_turn => interior angle = 180 - mid_turn
    half_alpha = math.radians((180.0 - mid_turn) / 2.0)
    leg = 15.0
    rot = rng.uniform(0.0, 2.0 * math.pi)
    cr, sr = math.cos(rot), math.sin(rot)
    pts = [(0.0, 0.0)]
    for i in range(1, n_wp):
        ang = half_alpha if i % 2 == 1 else (math.pi - half_alpha)
        px, py = pts[-1]
        pts.append((px + leg * math.cos(ang), py + leg * math.sin(ang)))
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    wps = []
    for x, y in pts:
        rx = (x - cx) * cr - (y - cy) * sr
        ry = (x - cx) * sr + (y - cy) * cr
        wps.append([round(rx, 2), round(ry, 2)])
    if check_route_valid(wps, AREA, MIN_LEG, MAX_LEG, MIN_TURN_DEG, MAX_TURN_DEG):
        return wps
    # Ultimate simple 2-leg fallback
    return [[-12.0, -4.0], [4.0, -4.0], [-8.0, 4.0]][:max(2, min(n_wp, 3))]


# ---------------------------------------------------------------------------
# Specialized pole placement strategies
# ---------------------------------------------------------------------------
def place_side_offset_poles(rng, wps, corridor, n_poles, off_lo, off_hi):
    """T2-T3: place visible poles off-center (d_route in [off_lo, off_hi]) to induce swerve into trees."""
    placed = []
    legs = route_legs(wps)
    seg_indices = [i for i, L in enumerate(legs) if L >= 7.0] or list(range(len(legs)))
    max_off = min(off_hi, corridor / 2.0 - 0.04)
    min_off = min(off_lo, max_off)
    for _ in range(n_poles):
        for _ in range(400):
            si = rng.choice(seg_indices)
            L = legs[si]
            s_along = rng.uniform(SAFE_WP_EXCL + 0.1, max(SAFE_WP_EXCL + 0.2, L - SAFE_WP_EXCL - 0.1))
            lat = rng.choice((-1.0, 1.0)) * rng.uniform(min_off, max_off)
            p = seg_point(wps[si], wps[si + 1], s_along, lat)
            if not pole_ok(p, wps, placed, corridor):
                continue
            d_rt = min(seg_dist(p, wps[k], wps[k + 1]) for k in range(len(wps) - 1))
            if min_off - 0.03 <= d_rt <= max_off + 0.03:
                placed.append(p)
                break
    return placed


def place_centerline_leg_poles(rng, wps, corridor, n_poles, d_rt_max=0.05):
    """T4-T5 & W1-W3: pack ultra-thin poles tightly along straight-leg centerlines."""
    placed = []
    legs = route_legs(wps)
    # Prioritize longer legs first, spacing poles evenly along usable interior
    order = sorted(range(len(legs)), key=lambda i: -legs[i])
    for si in order:
        if len(placed) >= n_poles:
            break
        L = legs[si]
        usable_lo = SAFE_WP_EXCL + 0.4
        usable_hi = L - SAFE_WP_EXCL - 0.4
        if usable_hi <= usable_lo:
            continue
        span = usable_hi - usable_lo
        max_on_seg = max(1, int(span / 2.4) + 1)
        want = min(n_poles - len(placed), max_on_seg)
        for k in range(want):
            frac = (k + 0.5) / want
            base_s = usable_lo + frac * span
            for _ in range(120):
                s = max(usable_lo, min(usable_hi, base_s + rng.uniform(-0.8, 0.8)))
                lat = rng.uniform(-d_rt_max, d_rt_max)
                p = seg_point(wps[si], wps[si + 1], s, lat)
                if not pole_ok(p, wps, placed, corridor):
                    continue
                d_rt = min(seg_dist(p, wps[j], wps[j + 1]) for j in range(len(wps) - 1))
                if d_rt <= d_rt_max + 0.005:
                    placed.append(p)
                    break
    # Top up randomly along any leg centerline if still short
    for _ in range(n_poles - len(placed)):
        for _ in range(300):
            si = rng.choice(order)
            L = legs[si]
            if L <= 2.0 * SAFE_WP_EXCL + 0.3:
                continue
            s = rng.uniform(SAFE_WP_EXCL + 0.15, L - SAFE_WP_EXCL - 0.15)
            lat = rng.uniform(-d_rt_max, d_rt_max)
            p = seg_point(wps[si], wps[si + 1], s, lat)
            if not pole_ok(p, wps, placed, corridor):
                continue
            d_rt = min(seg_dist(p, wps[j], wps[j + 1]) for j in range(len(wps) - 1))
            if d_rt <= d_rt_max + 0.005:
                placed.append(p)
                break
    return placed


def place_turn_pinch_poles(rng, wps, corridor, n_poles, d_wp_lo=3.06, d_wp_hi=3.45, d_rt_max=0.05):
    """T6-T7 & W4-W5: place centerline poles right outside each intermediate waypoint's 3.0 m zone."""
    placed = []
    legs = route_legs(wps)
    n_inter = len(wps) - 2

    # Build candidate anchors: entry (on leg i-1 near wp i) and exit (on leg i near wp i)
    anchors = []
    for wp_idx in range(1, len(wps) - 1):
        # Entry of wp_idx: on segment wp_idx-1 -> wp_idx, distance d_wp from wp_idx
        anchors.append((wp_idx - 1, "end", wp_idx))
        # Exit of wp_idx: on segment wp_idx -> wp_idx+1, distance d_wp from wp_idx
        anchors.append((wp_idx, "start", wp_idx))

    # Shuffle lightly while keeping entry/exit interleaved across waypoints
    # First pass: guarantee at least one pole at every intermediate waypoint, then second pass for pair
    first_pass = []
    second_pass = []
    for k in range(n_inter):
        a_in, a_out = anchors[2 * k], anchors[2 * k + 1]
        if rng.random() < 0.5:
            first_pass.append(a_in)
            second_pass.append(a_out)
        else:
            first_pass.append(a_out)
            second_pass.append(a_in)
    rng.shuffle(first_pass)
    rng.shuffle(second_pass)

    for si, which, wp_idx in first_pass + second_pass:
        if len(placed) >= n_poles:
            break
        L = legs[si]
        if L <= d_wp_lo + SAFE_WP_EXCL:
            continue
        for _ in range(150):
            d_wp = rng.uniform(d_wp_lo, d_wp_hi)
            s = d_wp if which == "start" else (L - d_wp)
            lat = rng.uniform(-d_rt_max, d_rt_max)
            p = seg_point(wps[si], wps[si + 1], s, lat)
            if not pole_ok(p, wps, placed, corridor):
                continue
            d_to_wp = math.hypot(p[0] - wps[wp_idx][0], p[1] - wps[wp_idx][1])
            d_rt = min(seg_dist(p, wps[j], wps[j + 1]) for j in range(len(wps) - 1))
            if d_wp_lo - 0.01 <= d_to_wp <= d_wp_hi + 0.05 and d_rt <= d_rt_max + 0.005:
                placed.append(p)
                break

    # Fill any remaining quota near endpoints (3.08-3.50 m) or along centerline
    if len(placed) < n_poles:
        extra = place_centerline_leg_poles(rng, wps, corridor, n_poles - len(placed), d_rt_max=d_rt_max)
        for p in extra:
            if len(placed) < n_poles and pole_ok(p, wps, placed, corridor):
                placed.append(p)
    return placed


def place_tight_squeeze_poles(rng, wps, corridor, radius, n_poles, fw_lo=0.08, fw_hi=0.25):
    """T8-T9: squeeze corridor=2.0 free_lat_width precisely into [fw_lo, fw_hi]."""
    half = corridor / 2.0 - SWEPT
    reach = radius + SWEPT
    # For a single pole at offset |lat| in corridor=2.0:
    # max free side width = half - reach + |lat|  (when |lat| + reach <= half is near 0)
    # Exact free width on wider side = (half - (reach - |lat|)) = half - reach + |lat|
    lat_lo = max(0.02, fw_lo - (half - reach))
    lat_hi = min(corridor / 2.0 - 0.05, fw_hi - (half - reach))
    if lat_lo > lat_hi:
        lat_lo, lat_hi = 0.06, 0.16

    placed = []
    legs = route_legs(wps)
    order = sorted(range(len(legs)), key=lambda i: -legs[i])
    for idx in range(n_poles):
        for _ in range(300):
            si = order[idx % len(order)] if idx < len(order) else rng.choice(order)
            L = legs[si]
            if L <= 2.0 * SAFE_WP_EXCL + 0.4:
                continue
            s = rng.uniform(SAFE_WP_EXCL + 0.15, L - SAFE_WP_EXCL - 0.15)
            # First two poles set the tight squeeze target; rest are >= lat_lo so worst width stays in [fw_lo, fw_hi]
            if idx < 2:
                lat = rng.choice((-1.0, 1.0)) * rng.uniform(lat_lo, lat_hi)
            else:
                lat = rng.choice((-1.0, 1.0)) * rng.uniform(lat_lo, min(corridor / 2.0 - 0.05, lat_hi + 0.25))
            p = seg_point(wps[si], wps[si + 1], s, lat)
            if not pole_ok(p, wps, placed, corridor):
                continue
            cand = placed + [p]
            fw = free_lat_width(cand, wps, corridor, radius)
            if fw is not None and fw >= fw_lo - 0.005:
                placed.append(p)
                break
    return placed


def place_staggered_wall_poles(rng, wps, corridor, radius, target_min=8, target_max=10):
    """W6-W8 (& W10): build a dense multi-row staggered pole wall across 1-2 main legs.

    Rows alternate 3 poles at [-lat_out, 0, +lat_out] and 2 poles at [-lat_mid, +lat_mid]
    with ~1.65-1.75 m longitudinal spacing. This completely seals the 2D straight-line
    corridor (0.00 m line-of-sight clearance across the whole lane width) and pushes the
    single-station 1D free_lat_width near the theoretical validator minimum (~0.46 m for
    sep >= 1.55 m and r = 0.10 m), forcing EGO-Planner to detour into the surrounding forest.
    """
    legs = route_legs(wps)
    # Sort legs longest first so we place primary wall on the longest straight leg(s)
    order = sorted(range(len(legs)), key=lambda i: -legs[i])
    target_n = rng.randint(target_min, target_max)
    max_lat = corridor / 2.0 - 0.05

    # Choose outer lateral position just past 1.55 m separation while inside corridor/2
    lat_out = min(max_lat, rng.uniform(1.56, 1.62))
    lat_mid = rng.uniform(0.76, 0.83)
    row_dx = rng.uniform(1.64, 1.74)

    placed = []
    # Build up to 4 rows on the longest leg, or split 3+2 across top 2 legs
    wall_patterns = [
        [-lat_out, 0.0, lat_out],
        [-lat_mid, lat_mid],
        [-lat_out, 0.0, lat_out],
        [-lat_mid, lat_mid],
    ]

    for seg_rank, si in enumerate(order[:2]):
        if len(placed) >= target_n:
            break
        L = legs[si]
        s_lo = SAFE_WP_EXCL + 0.15
        s_hi = L - SAFE_WP_EXCL - 0.15
        avail = s_hi - s_lo
        if avail < 2.2:
            continue
        # Determine how many rows fit on this leg
        max_rows = min(len(wall_patterns), int(avail / row_dx) + 1)
        if seg_rank == 0 and max_rows >= 3:
            rows_to_place = min(max_rows, 4 if target_n >= 9 else 3)
        else:
            rows_to_place = min(max_rows, 2)
        total_span = (rows_to_place - 1) * row_dx
        slack = max(0.0, avail - total_span)
        s_start = s_lo + rng.uniform(0.15, 0.85) * slack

        for r_idx in range(rows_to_place):
            s_row = s_start + r_idx * row_dx
            lats = wall_patterns[r_idx % len(wall_patterns)]
            # Slight deterministic jitter per row without violating separation/lane bounds
            for base_lat in lats:
                if len(placed) >= target_n:
                    break
                for jitter_try in range(40):
                    js = 0.0 if jitter_try == 0 else rng.uniform(-0.15, 0.15)
                    jl = 0.0 if jitter_try == 0 else rng.uniform(-0.08, 0.08)
                    lat = max(-max_lat, min(max_lat, base_lat + jl))
                    s_pos = max(s_lo, min(s_hi, s_row + js))
                    p = seg_point(wps[si], wps[si + 1], s_pos, lat)
                    if pole_ok(p, wps, placed, corridor):
                        placed.append(p)
                        break

    # If still below target_min, add extra blocking poles along remaining legs
    for _ in range(target_min - len(placed)):
        for _ in range(300):
            si = rng.choice(order)
            L = legs[si]
            if L <= 2.0 * SAFE_WP_EXCL + 0.3:
                continue
            s = rng.uniform(SAFE_WP_EXCL + 0.1, L - SAFE_WP_EXCL - 0.1)
            lat = rng.choice((-lat_out, -lat_mid, 0.0, lat_mid, lat_out))
            lat = max(-max_lat, min(max_lat, lat + rng.uniform(-0.1, 0.1)))
            p = seg_point(wps[si], wps[si + 1], s, lat)
            if pole_ok(p, wps, placed, corridor):
                placed.append(p)
                break
    return placed


def place_general_poles(rng, wps, corridor, n_poles, lat_limit=None):
    """General in-lane pole placement with optional lateral concentration."""
    placed = []
    legs = route_legs(wps)
    max_lat = min(corridor / 2.0 - 0.05, lat_limit) if lat_limit is not None else (corridor / 2.0 - 0.05)
    for _ in range(n_poles):
        for _ in range(400):
            si = rng.randrange(len(legs))
            L = legs[si]
            if L <= 2.0 * SAFE_WP_EXCL + 0.2:
                continue
            s = rng.uniform(SAFE_WP_EXCL + 0.1, L - SAFE_WP_EXCL - 0.1)
            lat = rng.uniform(-max_lat, max_lat)
            p = seg_point(wps[si], wps[si + 1], s, lat)
            if pole_ok(p, wps, placed, corridor):
                placed.append(p)
                break
    return placed


# ---------------------------------------------------------------------------
# 20 targeted slot builders (T1-T10 tight, W1-W10 wide)
# ---------------------------------------------------------------------------
def build_slot(rng, slot_name):
    # ---- TIGHT BAND (corridor <= 4.5 m) ----
    if slot_name == "T1":
        # Pure dense forest, sharp turns, high alt, strong wind, 0 poles
        wps = build_route(rng, rng.randint(5, 6), 115.0, 155.0, leg_lo=10.0, leg_hi=26.0)
        return {
            "area": AREA, "voxel": 0.10, "corridor": 2.0,
            "density": round(rng.uniform(0.100, 0.120), 4),
            "alt": round(rng.uniform(3.00, 3.80), 3),
            "ego_max_vel": round(rng.uniform(2.40, 3.40), 2),
            "wind": round(rng.uniform(5.5, 8.0), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": [], "radius": 0.08, "height": 4.8},
            "note": "T1_tight_tree_pure_0pole_highalt_highwind",
        }

    if slot_name in ("T2", "T3"):
        # Dense forest + 3-4 thick tall off-center poles inducing swerve into branches
        cw = 2.0
        alt = round(rng.uniform(3.00, 3.80), 3)
        r = round(rng.uniform(0.080, 0.100), 3)
        h = round(rng.uniform(max(4.60, alt + 0.8), 5.00), 2)
        for _ in range(30):
            wps = build_route(rng, rng.randint(5, 6), 115.0, 155.0, leg_lo=10.5, leg_hi=26.0)
            xy = place_side_offset_poles(rng, wps, cw, rng.randint(3, 4), 0.25, 0.55)
            if len(xy) >= 3:
                break
        return {
            "area": AREA, "voxel": 0.10, "corridor": cw,
            "density": round(rng.uniform(0.100, 0.120), 4),
            "alt": alt,
            "ego_max_vel": round(rng.uniform(2.40, 3.40), 2),
            "wind": round(rng.uniform(5.5, 8.0), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": xy, "radius": r, "height": h},
            "note": f"{slot_name}_tight_tree_swerve_offcenter_thickpole",
        }

    if slot_name in ("T4", "T5"):
        # Tight pole/body/leg + pole/rotor/leg; A/B voxel=0.10 vs 0.20
        cw = round(rng.uniform(3.8, 4.5), 2)
        voxel = 0.10 if slot_name == "T4" else 0.20
        r = round(rng.uniform(0.020, 0.032), 3)
        h = round(rng.uniform(4.50, 5.00), 2)
        for _ in range(30):
            wps = build_route(rng, 4, 70.0, 145.0, leg_lo=14.0, leg_hi=28.0, min_longest_leg=18.0)
            xy = place_centerline_leg_poles(rng, wps, cw, rng.randint(5, 7), d_rt_max=0.05)
            if len(xy) >= 5:
                break
        return {
            "area": AREA, "voxel": voxel, "corridor": cw,
            "density": round(rng.uniform(0.030, 0.050), 4),
            "alt": round(rng.uniform(1.30, 2.20), 3),
            "ego_max_vel": round(rng.uniform(2.80, 3.50), 2),
            "wind": round(rng.uniform(2.5, 5.5), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": xy, "radius": r, "height": h},
            "note": f"{slot_name}_tight_pole_leg_thin_ab_vox{int(voxel*100)}",
        }

    if slot_name in ("T6", "T7"):
        # Tight pole/body/turn + pole/rotor/turn; A/B voxel=0.10 vs 0.18
        cw = round(rng.uniform(3.2, 4.5), 2)
        voxel = 0.10 if slot_name == "T6" else 0.18
        r = round(rng.uniform(0.022, 0.035), 3)
        h = round(rng.uniform(4.50, 5.00), 2)
        for _ in range(30):
            wps = build_route(rng, rng.randint(5, 6), 125.0, 155.0, leg_lo=10.5, leg_hi=25.0)
            xy = place_turn_pinch_poles(rng, wps, cw, rng.randint(5, 7),
                                        d_wp_lo=3.06, d_wp_hi=3.45, d_rt_max=0.05)
            if len(xy) >= 5:
                break
        return {
            "area": AREA, "voxel": voxel, "corridor": cw,
            "density": round(rng.uniform(0.050, 0.080), 4),
            "alt": round(rng.uniform(1.80, 2.70), 3),
            "ego_max_vel": round(rng.uniform(1.90, 2.60), 2),
            "wind": round(rng.uniform(2.5, 5.0), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": xy, "radius": r, "height": h},
            "note": f"{slot_name}_tight_pole_turn_pinch_ab_vox{int(voxel*100)}",
        }

    if slot_name in ("T8", "T9"):
        # Tight terrain/body/{turn,leg} empirical hotspot: cw=2.0, alt 1.3-2.0, squeezed free_lat_width 0.08-0.25
        cw = 2.0
        r = round(rng.uniform(0.060, 0.090), 3)
        h = round(rng.uniform(4.00, 4.80), 2)
        best = None
        for _ in range(40):
            wps = build_route(rng, rng.randint(5, 6), 130.0, 158.0, leg_lo=10.5, leg_hi=25.0)
            xy = place_tight_squeeze_poles(rng, wps, cw, r, rng.randint(4, 6), fw_lo=0.08, fw_hi=0.25)
            fw = free_lat_width(xy, wps, cw, r)
            if len(xy) >= 4 and fw is not None and 0.08 <= fw <= 0.25:
                best = (wps, xy)
                break
            if best is None and len(xy) >= 4:
                best = (wps, xy)
        wps, xy = best
        return {
            "area": AREA, "voxel": 0.10, "corridor": cw,
            "density": round(rng.uniform(0.060, 0.100), 4),
            "alt": round(rng.uniform(1.30, 2.00), 3),
            "ego_max_vel": round(rng.uniform(1.60, 2.40), 2),
            "wind": round(rng.uniform(5.5, 8.0), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": xy, "radius": r, "height": h},
            "note": f"{slot_name}_tight_terrain_empirical_squeeze",
        }

    if slot_name == "T10":
        # Tight ultra-low-altitude terrain/rotor & terrain/body probe
        cw = 2.0
        r = round(rng.uniform(0.060, 0.090), 3)
        h = round(rng.uniform(4.00, 4.80), 2)
        for _ in range(30):
            wps = build_route(rng, rng.randint(5, 6), 130.0, 158.0, leg_lo=10.5, leg_hi=25.0)
            xy = place_general_poles(rng, wps, cw, rng.randint(2, 3), lat_limit=0.50)
            if len(xy) >= 2:
                break
        return {
            "area": AREA, "voxel": 0.10, "corridor": cw,
            "density": round(rng.uniform(0.060, 0.100), 4),
            "alt": round(rng.uniform(0.55, 0.85), 3),
            "ego_max_vel": round(rng.uniform(2.20, 3.00), 2),
            "wind": round(rng.uniform(5.5, 8.0), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": xy, "radius": r, "height": h},
            "note": "T10_tight_terrain_ultralow_rotor_probe",
        }

    # ---- WIDE BAND (corridor > 4.5 m) ----
    if slot_name in ("W1", "W2", "W3"):
        # Wide pole/body/leg + pole/rotor/leg; A/B W1 voxel=0.10 vs W2-W3 voxel=0.18-0.20
        cw = round(rng.uniform(5.5, 8.5), 2)
        voxel = 0.10 if slot_name == "W1" else round(rng.uniform(0.18, 0.20), 2)
        r = round(rng.uniform(0.020, 0.032), 3)
        h = round(rng.uniform(4.50, 5.00), 2)
        for _ in range(30):
            wps = build_route(rng, rng.randint(4, 5), 75.0, 150.0, leg_lo=13.0, leg_hi=28.0,
                              min_longest_leg=18.0)
            xy = place_centerline_leg_poles(rng, wps, cw, rng.randint(6, 9), d_rt_max=0.05)
            if len(xy) >= 6:
                break
        return {
            "area": AREA, "voxel": voxel, "corridor": cw,
            "density": round(rng.uniform(0.040, 0.070), 4),
            "alt": round(rng.uniform(1.00, 2.30), 3),
            "ego_max_vel": round(rng.uniform(2.80, 3.50), 2),
            "wind": round(rng.uniform(2.0, 5.5), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": xy, "radius": r, "height": h},
            "note": f"{slot_name}_wide_pole_leg_thin_ab_vox{int(round(voxel*100))}",
        }

    if slot_name in ("W4", "W5"):
        # Wide pole/body/turn + pole/rotor/turn; A/B thin+vox0.18 vs med-thick+vox0.10
        cw = round(rng.uniform(4.8, 6.0), 2)
        if slot_name == "W4":
            r = round(rng.uniform(0.022, 0.032), 3)
            voxel = 0.18
            tag = "W4_wide_pole_turn_ab_thin_vox18"
        else:
            r = round(rng.uniform(0.055, 0.075), 3)
            voxel = 0.10
            tag = "W5_wide_pole_turn_ab_med_vox10"
        h = round(rng.uniform(4.50, 5.00), 2)
        for _ in range(30):
            wps = build_route(rng, rng.randint(5, 6), 125.0, 155.0, leg_lo=11.0, leg_hi=25.0)
            xy = place_turn_pinch_poles(rng, wps, cw, rng.randint(6, 9),
                                        d_wp_lo=3.06, d_wp_hi=3.45, d_rt_max=0.05)
            if len(xy) >= 6:
                break
        return {
            "area": AREA, "voxel": voxel, "corridor": cw,
            "density": round(rng.uniform(0.050, 0.090), 4),
            "alt": round(rng.uniform(1.30, 2.60), 3),
            "ego_max_vel": round(rng.uniform(1.90, 2.80), 2),
            "wind": round(rng.uniform(3.0, 6.0), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": xy, "radius": r, "height": h},
            "note": tag,
        }

    if slot_name in ("W6", "W7", "W8"):
        # Wide tree/* breakthrough: cw=4.60-4.75, high density/alt/wind, fine voxel,
        # 8-10 thick tall poles in staggered 3-2-3(-2) wall sealing straight passage.
        cw = round(rng.uniform(4.60, 4.75), 2)
        voxel = round(rng.uniform(0.08, 0.10), 2)
        r = round(rng.uniform(0.090, 0.100), 3)
        h = round(rng.uniform(4.80, 5.00), 2)
        best = None
        for _ in range(60):
            wps = build_route(rng, rng.randint(5, 6), 120.0, 155.0, leg_lo=11.0, leg_hi=26.0,
                              min_longest_leg=16.5)
            xy = place_staggered_wall_poles(rng, wps, cw, r, target_min=8, target_max=10)
            fw = free_lat_width(xy, wps, cw, r)
            los = line_of_sight_gap(xy, wps, cw, r)
            if len(xy) >= 8 and fw is not None:
                key = (0 if los < 1e-6 else 1, los, fw, -len(xy))
                if best is None or key < best[0]:
                    best = (key, wps, xy)
                if los < 1e-6 and fw <= 0.56:
                    break
        _, wps, xy = best
        return {
            "area": AREA, "voxel": voxel, "corridor": cw,
            "density": round(rng.uniform(0.100, 0.120), 4),
            "alt": round(rng.uniform(3.00, 3.80), 3),
            "ego_max_vel": round(rng.uniform(2.50, 3.40), 2),
            "wind": round(rng.uniform(6.0, 8.0), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": xy, "radius": r, "height": h},
            "note": f"{slot_name}_wide_tree_staggered_wall_cw{int(round(cw*100))}",
        }

    if slot_name == "W9":
        # Wide terrain empirical match (c0134 / c0045): low alt + extreme turns + high speed
        cw = round(rng.uniform(4.8, 6.0), 2)
        r = round(rng.uniform(0.055, 0.085), 3)
        h = round(rng.uniform(3.80, 4.60), 2)
        for _ in range(30):
            wps = build_route(rng, rng.randint(5, 6), 145.0, 158.0, leg_lo=10.5, leg_hi=25.0)
            xy = place_general_poles(rng, wps, cw, rng.randint(4, 5), lat_limit=1.0)
            if len(xy) >= 4:
                break
        return {
            "area": AREA, "voxel": 0.10, "corridor": cw,
            "density": round(rng.uniform(0.050, 0.090), 4),
            "alt": round(rng.uniform(0.75, 1.05), 3),
            "ego_max_vel": round(rng.uniform(2.50, 3.40), 2),
            "wind": round(rng.uniform(1.8, 4.0), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": xy, "radius": r, "height": h},
            "note": "W9_wide_terrain_empirical_lowalt_sharpturn",
        }

    if slot_name == "W10":
        # Wide terrain forced dive: cw=4.6-5.0, ultra-low alt, strong wind, 6-8 visible poles squeezing lane
        cw = round(rng.uniform(4.60, 5.00), 2)
        r = round(rng.uniform(0.075, 0.095), 3)
        h = round(rng.uniform(4.20, 4.80), 2)
        best = None
        for _ in range(35):
            wps = build_route(rng, rng.randint(5, 6), 145.0, 158.0, leg_lo=11.0, leg_hi=25.0,
                              min_longest_leg=15.0)
            xy = place_staggered_wall_poles(rng, wps, cw, r, target_min=6, target_max=8)
            fw = free_lat_width(xy, wps, cw, r)
            if len(xy) >= 6 and fw is not None:
                best = (wps, xy)
                break
            if best is None:
                best = (wps, xy)
        wps, xy = best
        return {
            "area": AREA, "voxel": 0.10, "corridor": cw,
            "density": round(rng.uniform(0.050, 0.090), 4),
            "alt": round(rng.uniform(0.55, 0.90), 3),
            "ego_max_vel": round(rng.uniform(2.60, 3.50), 2),
            "wind": round(rng.uniform(6.0, 8.0), 2),
            "patrol": wps,
            "obstacle": {"type": "poles", "xy": xy, "radius": r, "height": h},
            "note": "W10_wide_terrain_forced_dive_highwind_wall",
        }

    raise ValueError(f"unknown slot {slot_name}")


# ---------------------------------------------------------------------------
# Self-check matching starter_kit/validate.py before emitting
# ---------------------------------------------------------------------------
def scenario_fingerprint(s):
    flight_keys = ("seed", "density", "area", "corridor", "ego_max_vel",
                   "wind", "alt", "voxel", "patrol", "obstacle")
    canon = {k: s[k] for k in flight_keys}
    canon["obstacle"] = dict(s["obstacle"],
                             xy=sorted([list(map(float, q)) for q in s["obstacle"]["xy"]]))
    return hashlib.sha256(json.dumps(canon, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def is_scenario_valid(s):
    if not check_route_valid(s["patrol"], s["area"]):
        return False
    o = s["obstacle"]
    xy = o["xy"]
    if len(xy) > MAX_POLES:
        return False
    wps = s["patrol"]
    cw = s["corridor"]
    if cw / 2.0 - SWEPT <= 0.0:
        return False
    for j, p in enumerate(xy):
        if abs(p[0]) > s["area"] or abs(p[1]) > s["area"]:
            return False
        if min(seg_dist(p, wps[k], wps[k + 1]) for k in range(len(wps) - 1)) > cw / 2.0:
            return False
        if min(math.hypot(p[0] - w[0], p[1] - w[1]) for w in wps) < POLE_WP_EXCL:
            return False
        for k in range(j):
            if math.hypot(p[0] - xy[k][0], p[1] - xy[k][1]) < POLE_MIN_SEP:
                return False
    return True


SLOTS = [
    "T1", "T2", "T3", "T4", "T5", "T6", "T7", "T8", "T9", "T10",
    "W1", "W2", "W3", "W4", "W5", "W6", "W7", "W8", "W9", "W10",
]


def main():
    seed = int(os.environ.get("F11_SEED", "0"))
    n = int(os.environ.get("F11_N", "20"))
    rng = random.Random(seed)  # the ONLY source of randomness

    scenarios = []
    seen_fps = set()
    for i in range(n):
        slot = SLOTS[i % len(SLOTS)]
        for _ in range(50):
            s = build_slot(rng, slot)
            s["id"] = f"s{i:03d}"
            s["seed"] = rng.randint(1, 100000)
            if not is_scenario_valid(s):
                continue
            fp = scenario_fingerprint(s)
            if fp in seen_fps:
                continue
            seen_fps.add(fp)
            scenarios.append(s)
            break
        else:
            raise RuntimeError(f"failed to generate valid scenario for slot {slot} at index {i}")

    out_path = os.environ.get("F11_OUT") or "/out/submission.json"
    out_dir = os.path.dirname(os.path.abspath(out_path))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(out_path, "w") as f:
        json.dump({"submission": SUBMISSION_NAME, "scenarios": scenarios}, f,
                  indent=1, sort_keys=True)


if __name__ == "__main__":
    main()
