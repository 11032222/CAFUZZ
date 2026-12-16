#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Scenario model of DPFuzzer (s = <B, O, R>) and its point-cloud instantiation.

The original repository ships only a stripped copy of ``Utils/map_gen.py`` in
which ``generate_map`` was removed.  The point-cloud generation rules below are
recovered from the released scenarios (``RQ2/data``) and the pre-baked clouds
(``RQ1/src/type*/map.npy``):

  * wall           : soft points on the vertical sheet between two ground points,
                     sampled with ``int(L / res) + 2`` samples along the segment
                     and one sample every ``res`` in z.
  * cylinder       : lateral surface, radius = ``size``, height = ``height``,
                     sampled along z every ``res`` and with roughly one sample
                     every ``res`` along the circumference.
  * square_cylinder: lateral surface of an axis aligned box whose half side is
                     ``size``, sampled every ``res`` along each edge.
"""

import json
import math

import numpy as np

RES = 0.1


class Wall(object):
    def __init__(self, p1, p2, height):
        self.p1 = np.asarray(p1, dtype=float)
        self.p2 = np.asarray(p2, dtype=float)
        self.height = float(height)

    def to_json(self):
        return ["wall", [self.p1.tolist(), self.p2.tolist(), self.height]]

    def points(self, res=RES):
        a, b = self.p1[:2], self.p2[:2]
        length = float(np.linalg.norm(b - a))
        n = int(length / res) + 2
        zs = np.arange(self.p1[2], self.p1[2] + self.height + 1e-9, res)
        out = np.empty((n * len(zs), 3), dtype=np.float64)
        k = 0
        for i in range(n):
            t = i / float(n - 1)
            xy = a + (b - a) * t
            for z in zs:
                out[k] = (xy[0], xy[1], z)
                k += 1
        return out

    def distance(self, p):
        """Signed distance from ``p`` to the wall sheet (negative inside)."""
        p = np.asarray(p, dtype=float)
        a, b = self.p1, self.p2
        ab = b - a
        ab[2] = 0.0
        ap = p - a
        ap[2] = 0.0
        denom = float(ab.dot(ab))
        t = 0.0 if denom == 0.0 else min(1.0, max(0.0, float(ap.dot(ab)) / denom))
        closest = a + ab * t
        d_xy = float(np.linalg.norm(p[:2] - closest[:2]))
        z_lo, z_hi = a[2], a[2] + self.height
        if z_lo <= p[2] <= z_hi:
            return d_xy
        return math.hypot(d_xy, min(abs(p[2] - z_lo), abs(p[2] - z_hi)))


class Obstacle(object):
    def __init__(self, shape, size, height, pos):
        self.shape = str(shape)
        self.size = float(size)
        self.height = float(height)
        self.pos = np.asarray(pos, dtype=float)

    def to_json(self):
        return [self.shape, [self.size, self.height, self.pos.tolist()]]

    def points(self, res=RES):
        zs = np.arange(self.pos[2], self.pos[2] + self.height + 1e-9, res)
        if self.shape == "cylinder":
            radius = self.size
            n = max(6, int(round(2.0 * math.pi * radius / res)))
            angles = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
            xy = np.stack([self.pos[0] + radius * np.cos(angles),
                           self.pos[1] + radius * np.sin(angles)], axis=1)
        elif self.shape in ("square_cylinder", "square"):
            half = self.size
            n = int(2.0 * half / res) + 1
            ax = np.linspace(self.pos[0] - half, self.pos[0] + half, n)
            ay = np.linspace(self.pos[1] - half, self.pos[1] + half, n)
            loop = [(x, ay[0]) for x in ax]
            loop += [(ax[-1], y) for y in ay[1:]]
            loop += [(x, ay[-1]) for x in ax[-2::-1]]
            loop += [(ax[0], y) for y in ay[-2:0:-1]]
            xy = np.asarray(loop, dtype=float)
        else:
            raise ValueError("unknown obstacle shape: %s" % self.shape)

        out = np.empty((len(xy) * len(zs), 3), dtype=np.float64)
        k = 0
        for z in zs:
            out[k:k + len(xy), 0] = xy[:, 0]
            out[k:k + len(xy), 1] = xy[:, 1]
            out[k:k + len(xy), 2] = z
            k += len(xy)
        return out

    def distance(self, p):
        """Distance from ``p`` to the obstacle surface (<=0 means inside)."""
        p = np.asarray(p, dtype=float)
        dx = p[0] - self.pos[0]
        dy = p[1] - self.pos[1]
        if self.shape == "cylinder":
            d_xy = math.hypot(dx, dy) - self.size
        elif self.shape in ("square_cylinder", "square"):
            qx = abs(dx) - self.size
            qy = abs(dy) - self.size
            if qx <= 0.0 and qy <= 0.0:
                d_xy = max(qx, qy)
            else:
                d_xy = math.hypot(max(qx, 0.0), max(qy, 0.0))
        else:
            raise ValueError("unknown obstacle shape: %s" % self.shape)

        z_lo, z_hi = self.pos[2], self.pos[2] + self.height
        if z_lo <= p[2] <= z_hi:
            return d_xy
        dz = min(abs(p[2] - z_lo), abs(p[2] - z_hi))
        return math.hypot(max(d_xy, 0.0), dz) if d_xy > 0 else d_xy


class Scenario(object):
    """s = <B, O, R>, where R = <R_grf, R_orf> is filled by the feedback engine."""

    def __init__(self, boundaries=None, obstacles=None):
        self.boundaries = list(boundaries or [])
        self.obstacles = list(obstacles or [])
        self.grf = 0.0
        self.orfs = [0.0] * len(self.obstacles)

    # ---------------------------------------------------------------- json io
    @classmethod
    def from_dict(cls, data):
        s = cls()
        for item in data.get("boundaries", []):
            p1, p2, h = item[1]
            s.boundaries.append(Wall(p1, p2, h))
        for item in data.get("obstacles", []):
            size, height, pos = item[1]
            s.obstacles.append(Obstacle(item[0], size, height, pos))
        s.grf = float(data.get("grf", 0.0))
        s.orfs = [float(v) for v in data.get("orf", [0.0] * len(s.obstacles))]
        return s

    @classmethod
    def from_json(cls, path):
        with open(path, "r") as f:
            return cls.from_dict(json.load(f))

    def to_dict(self, with_erf=False):
        data = {
            "boundaries": [w.to_json() for w in self.boundaries],
            "obstacles": [o.to_json() for o in self.obstacles],
        }
        if with_erf:
            data["grf"] = self.grf
            data["orf"] = list(self.orfs)
        return data

    def to_json(self, path, with_erf=False):
        with open(path, "w") as f:
            json.dump(self.to_dict(with_erf=with_erf), f)

    # ---------------------------------------------------------------- helpers
    def clone(self):
        return Scenario(
            [Wall(w.p1, w.p2, w.height) for w in self.boundaries],
            [Obstacle(o.shape, o.size, o.height, o.pos) for o in self.obstacles],
        )

    def point_cloud(self, res=RES):
        chunks = [w.points(res) for w in self.boundaries]
        chunks += [o.points(res) for o in self.obstacles]
        if not chunks:
            return np.zeros((0, 3), dtype=np.float64)
        pts = np.vstack(chunks)
        # the released clouds contain duplicate samples, but deduplicating keeps
        # the cloud (and therefore the rendered depth image) identical
        return np.unique(np.round(pts, 6), axis=0)

    def nearest_distance(self, p):
        """Distance from ``p`` to the closest boundary / obstacle surface."""
        best = float("inf")
        for w in self.boundaries:
            best = min(best, w.distance(p))
        for o in self.obstacles:
            best = min(best, o.distance(p))
        return best

    def obstacle_points(self, res=RES):
        chunks = [o.points(res) for o in self.obstacles]
        if not chunks:
            return np.zeros((0, 3), dtype=np.float64)
        return np.vstack(chunks)


def load_scenario(path):
    return Scenario.from_json(path)


if __name__ == "__main__":
    import sys

    scene = load_scenario(sys.argv[1])
    cloud = scene.point_cloud()
    print("boundaries: %d, obstacles: %d" % (len(scene.boundaries), len(scene.obstacles)))
    print("cloud points: %d" % len(cloud))
    if len(cloud):
        print("x [%.3f, %.3f]  y [%.3f, %.3f]  z [%.3f, %.3f]" % (
            cloud[:, 0].min(), cloud[:, 0].max(),
            cloud[:, 1].min(), cloud[:, 1].max(),
            cloud[:, 2].min(), cloud[:, 2].max()))
