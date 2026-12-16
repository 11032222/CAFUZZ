#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Environmental Risk Factor of DPFuzzer (Section III-E, Algorithm 2).

Risk factors of a traversed position i, with p, v, a taken from the recorded
drone status ds = <P, V, A>:

    R_reac,i  = ||v_i|| / d_vel,i                       (1)
    R_turn,i  = ||v_i|| * || a_i - v_i (a_i . v_i)/||v_i||^2 ||   (2)
    R_brake,i = ||v_i|| * (a_i . v_i) / (v_i . v_i),  a_i . v_i < 0   (3)
                0, otherwise
    R_dist,i  = 1 / d_min,i                             (4)

Each term is divided by its maximum over one round of generation (5), fused
with the Euclidean norm (6):

    PR_i  = sqrt(NR_reac^2 + NR_dist^2 + NR_brake^2 + NR_turn^2)

    ORF_j = max_i (PR_i / d_j,i)                        (7)
    GRF   = max_k mean(ORF_j for j in cluster k)        (8)
"""

import math

import numpy as np

EPS = 1e-6
MIN_DIST = 0.05           # lower bound of a surface distance, keeps ORF finite
MAX_RAY_DIST = 20.0       # no obstacle within this range along the velocity


# ----------------------------------------------------------------- ray casting
def _ray_segment(p, d, a, b):
    ax, ay = a[0] - p[0], a[1] - p[1]
    bx, by = b[0] - p[0], b[1] - p[1]
    denom = (bx - ax) * d[1] - (by - ay) * d[0]
    if abs(denom) < EPS:
        return None
    t = (ax * (by - ay) - ay * (bx - ax)) / denom
    if t <= 0.0:
        return None
    s = (ax * d[1] - ay * d[0]) / denom
    if s < 0.0 or s > 1.0:
        return None
    return t


def _ray_circle(p, d, c, r):
    ox, oy = p[0] - c[0], p[1] - c[1]
    b = 2.0 * (ox * d[0] + oy * d[1])
    cc = ox * ox + oy * oy - r * r
    disc = b * b - 4.0 * cc
    if disc < 0.0:
        return None
    sq = math.sqrt(disc)
    for t in ((-b - sq) / 2.0, (-b + sq) / 2.0):
        if t > 0.0:
            return t
    return None


def _ray_box(p, d, c, half):
    tmin, tmax = -float("inf"), float("inf")
    for k in range(2):
        lo, hi = c[k] - half, c[k] + half
        if abs(d[k]) < EPS:
            if p[k] < lo or p[k] > hi:
                return None
            continue
        t1, t2 = (lo - p[k]) / d[k], (hi - p[k]) / d[k]
        if t1 > t2:
            t1, t2 = t2, t1
        tmin, tmax = max(tmin, t1), min(tmax, t2)
        if tmin > tmax:
            return None
    if tmax < 0.0:
        return None
    return tmin if tmin > 0.0 else tmax


def distance_along_velocity(scenario, pos, vel):
    """Distance to the nearest obstacle along the extended velocity vector."""
    speed = math.sqrt(vel[0] ** 2 + vel[1] ** 2)
    if speed < 1e-3:
        return MAX_RAY_DIST
    d = (vel[0] / speed, vel[1] / speed)
    best = MAX_RAY_DIST
    for w in scenario.boundaries:
        t = _ray_segment(pos, d, w.p1, w.p2)
        if t is not None:
            best = min(best, t)
    for o in scenario.obstacles:
        if o.shape == "cylinder":
            t = _ray_circle(pos, d, o.pos, o.size)
        else:
            t = _ray_box(pos, d, o.pos, o.size)
        if t is not None:
            best = min(best, t)
    return max(best, MIN_DIST)


# ------------------------------------------------------------------ PR factors
def raw_risks(scenario, trajectory):
    """Raw (unnormalized) risk terms for every traversed position.

    ``trajectory`` is the Nx7 array ``t, px, py, pz, vx, vy, vz`` plus the
    optional acceleration columns produced by the executor (Nx10).
    """
    if len(trajectory) == 0:
        return np.zeros((0, 4))
    traj = np.asarray(trajectory, dtype=float)
    pos = traj[:, 1:4]
    vel = traj[:, 4:7]
    acc = traj[:, 7:10] if traj.shape[1] > 7 else np.zeros_like(vel)

    out = np.zeros((len(traj), 4))
    for i in range(len(traj)):
        v = vel[i]
        a = acc[i]
        speed = float(np.linalg.norm(v))
        d_vel = distance_along_velocity(scenario, pos[i], v)
        d_min = max(scenario.nearest_distance(pos[i]), MIN_DIST)

        r_reac = speed / max(d_vel, MIN_DIST)
        r_dist = 1.0 / d_min

        vv = float(v.dot(v))
        av = float(a.dot(v))
        if vv > EPS:
            a_perp = a - v * (av / vv)
            r_turn = speed * float(np.linalg.norm(a_perp))
        else:
            r_turn = 0.0
        r_brake = speed * av / vv if (av < 0.0 and vv > EPS) else 0.0

        out[i] = (r_reac, r_turn, r_brake, r_dist)
    return out


# --------------------------------------------------------------------- kmeans
def _kmeans(points, k, iters=50, seed=0):
    pts = np.asarray(points, dtype=float)
    if len(pts) <= k:
        return [np.array([i]) for i in range(len(pts))]
    rng = np.random.RandomState(seed)
    centers = pts[rng.choice(len(pts), k, replace=False)]
    labels = np.zeros(len(pts), dtype=int)
    for _ in range(iters):
        d = ((pts[:, None, :] - centers[None, :, :]) ** 2).sum(axis=2)
        labels = d.argmin(axis=1)
        moved = False
        for j in range(k):
            sel = pts[labels == j]
            if len(sel):
                new = sel.mean(axis=0)
                if np.linalg.norm(new - centers[j]) > 1e-6:
                    moved = True
                centers[j] = new
        if not moved:
            break
    return [np.where(labels == j)[0] for j in range(k)]


# ---------------------------------------------------------------- ERF assembly
class ErfCalculator(object):
    """Normalization is performed over one round of generation (paper Eq. 5)."""

    def __init__(self, clusters=2):
        self.clusters = clusters

    def evaluate(self, records):
        """``records``: list of dicts with ``scenario`` and ``trajectory``.

        Returns a list of ``(grf, orfs)`` in the same order.
        """
        raw = [raw_risks(r["scenario"], r["trajectory"]) for r in records]
        if not raw or all(len(x) == 0 for x in raw):
            return [(0.0, [0.0] * len(r["scenario"].obstacles)) for r in records]

        stacked = np.vstack([x for x in raw if len(x)]) if raw else np.zeros((0, 4))
        vmax = stacked.max(axis=0)
        vmax[vmax < EPS] = 1.0

        out = []
        for rec, risk in zip(records, raw):
            if len(risk) == 0:
                out.append((0.0, [0.0] * len(rec["scenario"].obstacles)))
                continue
            norm = risk / vmax
            pr = np.sqrt((norm ** 2).sum(axis=1))

            traj = np.asarray(rec["trajectory"], dtype=float)
            pos = traj[:, 1:4]
            orfs = []
            for o in rec["scenario"].obstacles:
                d = np.array([max(o.distance(p), MIN_DIST) for p in pos])
                orfs.append(float(np.max(pr / d)))

            grf = self._grf(rec["scenario"], orfs)
            out.append((grf, orfs))
        return out

    def _grf(self, scenario, orfs):
        if not orfs:
            return 0.0
        centers = np.array([[o.pos[0], o.pos[1]] for o in scenario.obstacles])
        k = min(self.clusters, len(orfs))
        if k <= 1:
            return float(np.mean(orfs))
        clusters = _kmeans(centers, k)
        means = [float(np.mean([orfs[i] for i in idx])) for idx in clusters if len(idx)]
        return max(means) if means else 0.0
