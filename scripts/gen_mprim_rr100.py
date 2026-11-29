#!/usr/bin/env python3
"""
gen_mprim_rr100.py — motion primitives for sbpl_lattice_planner, RR100 (car-like).

Writes an SBPL .mprim file (format of sbpl's genmprim_unicycle.m) containing
ONLY motions the double-Ackermann RR100 can drive:
  - forward straight (short + long)
  - reverse straight (short)
  - forward arcs, +-22.5 deg heading change
  - reverse arcs, +-22.5 deg heading change
No turn-in-place primitives.

Arcs are "straight segment + circular arc" so every primitive ends exactly
on a grid cell with a discrete heading; the arc radius is checked to be
>= R_MIN for every primitive (asserted below).

Usage:
  python3 gen_mprim_rr100.py [output.mprim]
Default output: ../config/rr100_lattice.mprim (next to this script's package).
"""
import math
import os
import sys

# ---------------------------------------------------------------------------
RES = 0.05          # [DECIDED] m/cell — must equal the global costmap resolution (maps are 0.05)
N_ANG = 16          # [DECIDED] 22.5 deg heading bins (SBPL standard)
R_MIN = 0.60        # [DECIDED] m, same value as TEB min_turning_radius. Steering controller
                    #           model limit: 0.3 / tan(0.57) = 0.47 m; spec 0.50 m; +margin.
N_INTERM = 10       # intermediate poses per primitive (collision checking)
SEARCH = 20         # cells searched around the start for arc end points (1.0 m)
LONG_LEN = 0.35     # m, minimum length of the long straight primitive

# Additional cost multipliers ([TUNE]): reverse is allowed but expensive,
# so the planner reverses only when it saves a lot of forward driving.
COST_FWD = 1
COST_FWD_TURN = 2
COST_REV = 5
COST_REV_TURN = 6
# ---------------------------------------------------------------------------

DTH = 2.0 * math.pi / N_ANG


def norm(a):
    a = math.fmod(a, 2.0 * math.pi)
    return a + 2.0 * math.pi if a < 0 else a


def grid_dir(k):
    """Smallest integer cell vector closest to heading k (as in genmprim_unicycle)."""
    a = k * DTH
    best = None
    for X in range(-3, 4):
        for Y in range(-3, 4):
            if X == 0 and Y == 0:
                continue
            err = abs(math.atan2(math.sin(math.atan2(Y, X) - a), math.cos(math.atan2(Y, X) - a)))
            key = (round(err, 6), X * X + Y * Y)
            if best is None or key < best[0]:
                best = (key, X, Y)
    return best[1], best[2]


def straight(k, X, Y, cost):
    th = k * DTH
    poses = [(X * RES * i / (N_INTERM - 1), Y * RES * i / (N_INTERM - 1), norm(th))
             for i in range(N_INTERM)]
    return dict(end=(X, Y, k), cost=cost, poses=poses)


def arc(k, dk, reverse, cost):
    """Straight-then-arc primitive from heading k to heading k+dk (dk = +-1)."""
    th0 = k * DTH
    c, s = math.cos(th0), math.sin(th0)
    dth = abs(dk) * DTH
    # forward-geometry turn direction: reversing with heading change dk
    # is the x-mirror of a forward turn with heading change -dk
    sgn = -dk if reverse else dk
    best = None
    for X in range(-SEARCH, SEARCH + 1):
        for Y in range(-SEARCH, SEARCH + 1):
            wx, wy = X * RES, Y * RES
            x = wx * c + wy * s          # end point in the start frame
            y = -wx * s + wy * c
            xf = -x if reverse else x    # mirrored to forward geometry
            if xf <= 0 or y * sgn <= 1e-9:
                continue
            R = abs(y) / (1.0 - math.cos(dth))
            l = xf - R * math.sin(dth)
            if R < R_MIN - 1e-9 or l < -1e-9:
                continue
            length = l + R * dth
            if best is None or length < best[0]:
                best = (length, X, Y, R, max(l, 0.0))
    assert best is not None, "no arc end point found for k=%d dk=%d rev=%s" % (k, dk, reverse)
    _, X, Y, R, l = best

    poses = []
    total = l + R * dth
    for i in range(N_INTERM):
        d = total * i / (N_INTERM - 1)
        if d <= l:
            xf, yf, t = d, 0.0, 0.0
        else:
            phi = (d - l) / R
            xf = l + R * math.sin(phi)
            yf = sgn * R * (1.0 - math.cos(phi))
            t = sgn * phi
        if reverse:                      # mirror back: x -> -x, heading change negated
            xf, t = -xf, -t
        wx = xf * c - yf * s
        wy = xf * s + yf * c
        poses.append((wx, wy, norm(th0 + t)))
    # snap the last pose exactly onto the grid end (removes float residue)
    poses[-1] = (X * RES, Y * RES, norm((k + dk) * DTH))
    return dict(end=(X, Y, (k + dk) % N_ANG), cost=cost, poses=poses, R=R)


def build():
    prims = []
    for k in range(N_ANG):
        X, Y = grid_dir(k)
        n = max(1, int(math.ceil(LONG_LEN / (RES * math.hypot(X, Y)))))
        per = [
            straight(k, X, Y, COST_FWD),
            straight(k, n * X, n * Y, COST_FWD),
            straight(k, -X, -Y, COST_REV),
            arc(k, +1, False, COST_FWD_TURN),
            arc(k, -1, False, COST_FWD_TURN),
            arc(k, +1, True, COST_REV_TURN),
            arc(k, -1, True, COST_REV_TURN),
        ]
        prims.append(per)
    return prims


def disc(v):
    """SBPL CONTXY2DISC, with the source cell centre offset (DISCXY2CONT(0) = RES/2)."""
    v = v + 0.5 * RES
    return int(v / RES) if v >= 0 else int(v / RES) - 1


def self_check(prims):
    """Re-do the end-pose consistency check sbpl performs when loading the file."""
    for k, per in enumerate(prims):
        for p in per:
            x, y, t = p["poses"][-1]
            ex, ey, ek = p["end"]
            tk = int(norm(t + DTH / 2.0) / DTH) % N_ANG
            assert (disc(x), disc(y), tk) == (ex, ey, ek), (k, p["end"], (disc(x), disc(y), tk))
            if "R" in p:
                assert p["R"] >= R_MIN - 1e-9


def write(prims, path):
    total = sum(len(p) for p in prims)
    with open(path, "w") as f:
        f.write("resolution_m: %.6f\n" % RES)
        f.write("numberofangles: %d\n" % N_ANG)
        f.write("totalnumberofprimitives: %d\n" % total)
        for k, per in enumerate(prims):
            for pid, p in enumerate(per):
                f.write("primID: %d\n" % pid)
                f.write("startangle_c: %d\n" % k)
                f.write("endpose_c: %d %d %d\n" % p["end"])
                f.write("additionalactioncostmult: %d\n" % p["cost"])
                f.write("intermediateposes: %d\n" % len(p["poses"]))
                for x, y, t in p["poses"]:
                    f.write("%.4f %.4f %.4f\n" % (x, y, t))
    return total


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "..", "config", "rr100_lattice.mprim")
    prims = build()
    self_check(prims)
    n = write(prims, out)
    radii = [p["R"] for per in prims for p in per if "R" in p]
    print("wrote %s: %d primitives, %d headings, arc radius %.2f..%.2f m (min allowed %.2f)"
          % (out, n, N_ANG, min(radii), max(radii), R_MIN))
