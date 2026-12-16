#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Start / destination of the four basic scenarios (Section IV-A, Figure 9).

The paper does not list them, but the replay launches shipped in
``RQ1/src/type*/launch`` are the original authors' configuration for the
vulnerability videos, and every one of them carries the drone's initial state
(``simulator.xml``) together with the destination (``point0_*``).  Their world
extents identify which basic scenario each replay belongs to:

    type1  0..8   / -6..6    -> S1   init (2, 5)     goal (6.5, -5)
    type4  0..8   / -6..6    -> S1   init (1, 4.5)   goal (7, -5)
    type2  0..12  / 0..10.5  -> S2   init (6, 1)     goal (2, 9)
    type3  0..12  / 0..10.5  -> S2   init (6, 1)     goal (1.5, 9)
    type6  0..12  / 0..10.5  -> S2   init (6, 1)     goal (2, 9)
    type7  0..12  / 0..10.5  -> S2   init (6, 4)     goal (10, 8)
    type8  -2..12 / 0..12    -> S3   init (5, 11)    goal (5, 6)
    type5  0..11.9/ 0..8.9   -> S4   init (1, 3)     goal (8, 4)

The value used for each basic scenario is the one shared by most of its
replays (S1: type1, S2: type2/6, S3: type8, S4: type5).  ``type4`` and
``type7`` are single hand-tuned variants kept in ``VARIANTS`` for replaying
those specific vulnerabilities.
"""

import numpy as np

# name -> (start, goal, x-range, y-range)
SITES = {
    "S1": ((2.0, 5.0, 1.5), (6.5, -5.0, 1.5), (0.0, 8.0), (-6.0, 6.0)),
    "S2": ((6.0, 1.0, 1.5), (2.0, 9.0, 1.5), (0.0, 12.0), (0.0, 10.5)),
    "S3": ((5.0, 11.0, 1.5), (5.0, 6.0, 1.5), (-2.0, 12.0), (0.0, 12.0)),
    "S4": ((1.0, 3.0, 1.5), (8.0, 4.0, 1.5), (0.0, 12.0), (0.0, 9.0)),
}

# hand-tuned variants used by single vulnerability replays
VARIANTS = {
    "type1": ((2.0, 5.0, 1.5), (6.5, -5.0, 1.5)),
    "type2": ((6.0, 1.0, 1.5), (2.0, 9.0, 1.5)),
    "type3": ((6.0, 1.0, 1.5), (1.5, 9.0, 1.5)),
    "type4": ((1.0, 4.5, 1.5), (7.0, -5.0, 1.5)),
    "type5": ((1.0, 3.0, 1.5), (8.0, 4.0, 1.5)),
    "type6": ((6.0, 1.0, 1.5), (2.0, 9.0, 1.5)),
    "type7": ((6.0, 4.0, 1.5), (10.0, 8.0, 1.5)),
    "type8": ((5.0, 11.0, 1.5), (5.0, 6.0, 1.5)),
}


def scenario_extent(scenario):
    pts = []
    for w in scenario.boundaries:
        pts.append(w.p1[:2])
        pts.append(w.p2[:2])
    if not pts:
        return None
    pts = np.asarray(pts)
    return pts[:, 0].min(), pts[:, 0].max(), pts[:, 1].min(), pts[:, 1].max()


def detect_site(scenario, tol=0.6):
    """Return ``'S1'``..``'S4'`` from the boundary extents, or ``None``."""
    ext = scenario_extent(scenario)
    if ext is None:
        return None
    xmin, xmax, ymin, ymax = ext
    for name, (_, _, xr, yr) in SITES.items():
        if (abs(xmin - xr[0]) <= tol and abs(xmax - xr[1]) <= tol and
                abs(ymin - yr[0]) <= tol and abs(ymax - yr[1]) <= tol):
            return name
    return None


def get_site(scenario, name=None):
    """Resolve ``(start, goal)`` for a scenario, auto-detecting when needed."""
    key = name or detect_site(scenario)
    if key is None:
        return None, None, None
    if key in VARIANTS:
        start, goal = VARIANTS[key]
        return key, start, goal
    start, goal, _, _ = SITES[key]
    return key, start, goal


def swarm_formation(name, n=3, cross=3.0):
    """Head-on / crossing formations used to stress the swarm planner.

    The paper does not publish the multi-drone placement, so the first two
    drones simply swap the basic scenario's start and destination (head-on),
    and an optional third one crosses their corridor perpendicularly through
    its midpoint.  This is the standard way to trigger inter-drone conflicts.
    """
    start, goal, _, _ = SITES[name]
    a, b = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    formation = [{"init": tuple(a), "goal": tuple(b)},
                 {"init": tuple(b), "goal": tuple(a)}]
    if n >= 3:
        mid = 0.5 * (a + b)
        d = b - a
        d[2] = 0.0
        norm = np.linalg.norm(d)
        if norm > 1e-6:
            d /= norm
        perp = np.array([-d[1], d[0], 0.0])
        half = perp * (0.5 * cross)
        formation.append({"init": tuple(mid - half), "goal": tuple(mid + half)})
    return formation[:n]


if __name__ == "__main__":
    print("%-4s %-22s %-22s %s" % ("site", "start", "goal", "extent"))
    for name, (start, goal, xr, yr) in SITES.items():
        print("%-4s %-22s %-22s x[%.1f, %.1f] y[%.1f, %.1f]" % (
            name, str(start), str(goal), xr[0], xr[1], yr[0], yr[1]))
