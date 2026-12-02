#!/usr/bin/env python3
"""Generates the test scenario input files for the ATC report and predicts
what each one should show (aircraft count over time, conflict pairs).

Input line format: Time ID X Y Z SpeedX SpeedY SpeedZ
Run: python3 scenarios/make_scenarios.py   (writes the .txt files next to this script)
"""
import math
import os
import random

HERE = os.path.dirname(os.path.abspath(__file__))
XMAX, YMAX, ZMIN, ZMAX = 100000, 100000, 15000, 40000
CX, CY, CZ = 3000, 3000, 1000
LOOKAHEAD = 180


def axis(d, v, c):
    if abs(v) < 1e-9:
        return (-math.inf, math.inf) if abs(d) < c else (math.inf, -math.inf)
    t1, t2 = (-c - d) / v, (c - d) / v
    return min(t1, t2), max(t1, t2)


def horizontal(dx, dy, vx, vy, r):
    a, b, c = vx * vx + vy * vy, 2 * (dx * vx + dy * vy), dx * dx + dy * dy - r * r
    if a < 1e-9:
        return (-math.inf, math.inf) if c < 0 else (math.inf, -math.inf)
    disc = b * b - 4 * a * c
    if disc <= 0:
        return math.inf, -math.inf
    root = math.sqrt(disc)
    return (-b - root) / (2 * a), (-b + root) / (2 * a)


def conflict(a, b, look):
    """Same test as ComputerSystem::checkAxes: horizontal circle of radius 3000, |dz| < 1000."""
    d = [b["p"][i] - a["p"][i] for i in range(3)]
    v = [b["v"][i] - a["v"][i] for i in range(3)]
    lo, hi = 0.0, float(look)
    for l, h in (horizontal(d[0], d[1], v[0], v[1], CX), axis(d[2], v[2], CZ)):
        lo, hi = max(lo, l), min(hi, h)
    return lo <= hi


def simulate(planes, look=LOOKAHEAD):
    """Rough model: aircraft appears at its arrival time, moves v per second,
    leaves when outside the box. Returns per-second count and conflict events."""
    t, first_seen, max_n, pairs_seen, max_pairs = 0, {}, 0, set(), 0
    end = max(p["t"] for p in planes) + 2000
    while t < end:
        active = []
        for p in planes:
            if t < p["t"]:
                continue
            k = t - p["t"]
            pos = [p["p0"][i] + p["v"][i] * (k + 1) for i in range(3)]
            if not (0 <= pos[0] <= XMAX and 0 <= pos[1] <= YMAX and ZMIN <= pos[2] <= ZMAX):
                continue
            active.append({"id": p["id"], "p": pos, "v": p["v"]})
        if not active and t > max(p["t"] for p in planes):
            break
        max_n = max(max_n, len(active))
        cur = set()
        for i in range(len(active)):
            for j in range(i + 1, len(active)):
                if conflict(active[i], active[j], look):
                    pr = tuple(sorted((active[i]["id"], active[j]["id"])))
                    cur.add(pr)
                    first_seen.setdefault(pr, t)
        pairs_seen |= cur
        max_pairs = max(max_pairs, len(cur))
        t += 1
    return {"duration_s": t, "max_aircraft": max_n, "pairs_total": len(pairs_seen),
            "max_simultaneous_pairs": max_pairs, "first_seen": first_seen}


def write(name, planes, note):
    path = os.path.join(HERE, name)
    with open(path, "w") as f:
        for p in sorted(planes, key=lambda q: (q["t"], q["id"])):
            f.write("%d %d %d %d %d %d %d %d\n" % (p["t"], p["id"], *p["p0"], *p["v"]))
    r = simulate(planes)
    fs = sorted(r["first_seen"].items(), key=lambda kv: kv[1])
    print("%-24s %3d aircraft | runs ~%4d s | max in airspace %3d | conflict pairs %3d "
          "(max at once %3d) | %s" % (name, len(planes), r["duration_s"], r["max_aircraft"],
                                       r["pairs_total"], r["max_simultaneous_pairs"], note))
    if 0 < len(fs) <= 8:
        print("    first warnings: " + ", ".join("%d-%d @t=%ds" % (a, b, t) for (a, b), t in fs))


def P(t, i, x, y, z, vx, vy, vz=0):
    return {"t": t, "id": i, "p0": (x, y, z), "v": (vx, vy, vz)}


def random_load(n, seed, spacing_s=1):
    """n aircraft, one every spacing_s seconds, level flight, each staying 150-250 s."""
    rnd = random.Random(seed)
    planes = []
    for i in range(n):
        x, y = rnd.uniform(20000, 80000), rnd.uniform(20000, 80000)
        z = rnd.uniform(16000, 39000)
        ang = rnd.uniform(0, 2 * math.pi)
        dx, dy = math.cos(ang), math.sin(ang)
        tx = ((XMAX - x) / dx) if dx > 0 else (-x / dx) if dx < 0 else math.inf
        ty = ((YMAX - y) / dy) if dy > 0 else (-y / dy) if dy < 0 else math.inf
        dist = min(tx, ty)
        stay = rnd.uniform(150, 250)
        speed = dist / stay
        planes.append(P(i * spacing_s, i + 1, round(x), round(y), round(z),
                        round(speed * dx), round(speed * dy)))
    return planes


if __name__ == "__main__":
    write("s1_low_no_conflict.txt", [
        P(0, 1, 10000, 10000, 20000, 500, 400),
        P(2, 2, 90000, 20000, 30000, -500, 300),
        P(4, 3, 50000, 90000, 36000, 100, -500),
    ], "3 aircraft on separate flight levels: no warnings expected")

    write("s2_same_track.txt", [
        P(0, 1, 95750, 59850, 29950, 250, 150, 50),
        P(5, 2, 75000, 45000, 35000, 500, 100, -75),
        P(3, 3, 95750, 59850, 29950, 250, 150, 50),
        P(8, 4, 75000, 45000, 35000, 500, 100, -75),
        P(5, 5, 95750, 59850, 29950, 250, 150, 50),
        P(10, 6, 75000, 45000, 35000, 500, 100, -75),
    ], "same as group_ap_planes.txt: two streams of 3")

    write("s3_head_on.txt", [
        P(0, 1, 10000, 50000, 30000, 400, 0),
        P(0, 2, 90000, 50000, 30000, -400, 0),
        P(0, 3, 50000, 10000, 31500, 0, 400),
    ], "1-2 head-on (conflict 96-104 s ahead); 3 crosses 1500 above: no alarm")

    write("s4_medium_20.txt", random_load(20, 320), "medium load")
    write("s5_high_50.txt", random_load(50, 321), "high load")
    write("s6_overload_110.txt", random_load(110, 322), "overload: more than MAX_PLANES=100")
