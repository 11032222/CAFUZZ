#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Evolutionary scenario generation of DPFuzzer (Algorithm 1, Section III-B3).

    S' = empty
    sort S by GRF descending, take the top M as seeds P
    while |S'| < N:
        p = random seed from P
        TFS: sort p.O by ORF descending, slightly mutate the first m obstacles
        EFS: sort p.O by ORF ascending,  heavily mutate the first m obstacles
        S'.add(p)

The paper leaves ``M``, ``m`` and the mutation magnitudes open.  Recovering the
lineage of the released scenarios (``RQ2/data``, parent search over consecutive
generations) shows that

  * every child keeps exactly 2 of its 5 obstacles untouched -> ``m = 3``;
  * slight mutations move an obstacle by ~0.3 m (p90 < 0.6 m);
  * heavy mutations move it by ~1.2 m (p90 > 3 m) and change its shape;
  * 5..8 distinct parents are used per generation -> ``M = 5``.

These values are the defaults below and can all be overridden.
"""

import math

import numpy as np

from dp_scenario import Obstacle, Scenario

SHAPES = ("cylinder", "square_cylinder")


class ScenarioGenerator(object):
    def __init__(self, population=16, seeds=5, mutated=3, obstacles=5,
                 tfs_radius=(0.05, 0.6), efs_radius=(0.5, 3.0),
                 size_range=(0.20, 0.20), margin=0.35, seed=0,
                 clear_points=None, clear_radius=0.60):
        self.population = population
        self.seeds = seeds
        self.mutated = mutated
        self.n_obstacles = obstacles
        self.tfs_radius = tfs_radius
        self.efs_radius = efs_radius
        self.size_range = size_range
        self.margin = margin
        # drone spawn / destination points: an obstacle covering them would make
        # the scenario trivially critical before the planner even takes off
        self.clear_points = [np.asarray(p, dtype=float) for p in (clear_points or [])]
        self.clear_radius = clear_radius
        # RQ2 scenarios: 1200 obstacles all have size 0.20, and the initial
        # population fills a disc of ~3.1 m around the obstacle-free trajectory
        # (marginal mean 1.33 m, p90 2.42 m, max 3.30 m).
        self.init_radius = 3.1
        self.rng = np.random.RandomState(seed)

    # ------------------------------------------------------------ helpers
    def _valid(self, scenario, pos, exclude=None, size=0.0):
        """The obstacle body (radius ``size``) must stay clear of every surface."""
        need = self.margin + size
        for cp in self.clear_points:
            if math.hypot(pos[0] - cp[0], pos[1] - cp[1]) < self.clear_radius + size:
                return False
        for w in scenario.boundaries:
            if w.distance(pos) < need:
                return False
        for i, o in enumerate(scenario.obstacles):
            if exclude is not None and i == exclude:
                continue
            if o.distance(pos) < need:
                return False
        xs = [w.p1[0] for w in scenario.boundaries] + [w.p2[0] for w in scenario.boundaries]
        ys = [w.p1[1] for w in scenario.boundaries] + [w.p2[1] for w in scenario.boundaries]
        if not xs or not ys:
            return True
        x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
        return x0 + need < pos[0] < x1 - need and \
            y0 + need < pos[1] < y1 - need

    def _random_obstacle(self, scenario, near=None, radius=1.0):
        """A random obstacle, optionally around a point of the given trajectory."""
        for _ in range(60):
            if near is None:
                xs = [w.p1[0] for w in scenario.boundaries] + [w.p2[0] for w in scenario.boundaries]
                ys = [w.p1[1] for w in scenario.boundaries] + [w.p2[1] for w in scenario.boundaries]
                cx = self.rng.uniform(min(xs), max(xs))
                cy = self.rng.uniform(min(ys), max(ys))
            else:
                ang = self.rng.uniform(0.0, 2.0 * math.pi)
                # area-uniform disc: r = R*sqrt(u).  A radial-uniform draw
                # (r = R*u) clusters obstacles around the trajectory and makes
                # the initial population far harder than the paper's.
                # With R = 3.1 this reproduces RQ2's perpendicular spread
                # (mean 1.32 vs measured 1.33, p90 2.45 vs 2.42).
                r = radius * math.sqrt(self.rng.uniform(0.0, 1.0))
                cx = near[0] + r * math.cos(ang)
                cy = near[1] + r * math.sin(ang)
            pos = (cx, cy, -0.2)
            size = float(self.rng.uniform(*self.size_range))
            if self._valid(scenario, pos, size=size):
                return Obstacle(str(self.rng.choice(SHAPES)), size, 2.2, pos)
        return None

    # ------------------------------------------------------ initial population
    def initial_population(self, base, trajectory=None):
        """Obstacles are placed around the trajectory flown without obstacles."""
        pop = []
        pts = None
        if trajectory is not None and len(trajectory):
            pts = np.asarray(trajectory)[:, 1:3]
        for _ in range(self.population):
            s = Scenario(base.boundaries, [])
            for _k in range(self.n_obstacles):
                near = pts[self.rng.randint(len(pts))] if pts is not None else None
                ob = self._random_obstacle(s, near=near, radius=self.init_radius)
                if ob is not None:
                    s.obstacles.append(ob)
            pop.append(s)
        return pop

    # ------------------------------------------------------------- mutations
    def _tfs(self, scenario, index):
        ob = scenario.obstacles[index]
        for _ in range(30):
            r = self.rng.uniform(*self.tfs_radius)
            ang = self.rng.uniform(0.0, 2.0 * math.pi)
            pos = (ob.pos[0] + r * math.cos(ang), ob.pos[1] + r * math.sin(ang), ob.pos[2])
            if self._valid(scenario, pos, exclude=index, size=ob.size):
                ob.pos = np.array(pos)
                return

    def _efs(self, scenario, index):
        ob = scenario.obstacles[index]
        for _ in range(30):
            r = self.rng.uniform(*self.efs_radius)
            ang = self.rng.uniform(0.0, 2.0 * math.pi)
            pos = (ob.pos[0] + r * math.cos(ang), ob.pos[1] + r * math.sin(ang), ob.pos[2])
            size = float(self.rng.uniform(*self.size_range))
            if self._valid(scenario, pos, exclude=index, size=size):
                ob.pos = np.array(pos)
                ob.shape = str(self.rng.choice(SHAPES))
                ob.size = size
                return

    def mutate(self, population):
        """One generation: select seeds by GRF, then produce N children."""
        order = np.argsort([-s.grf for s in population])
        seeds = [population[i] for i in order[:self.seeds]] or list(population)

        children = []
        while len(children) < self.population:
            parent = seeds[self.rng.randint(len(seeds))]
            child = parent.clone()
            child.grf = parent.grf
            child.orfs = list(parent.orfs)

            if len(child.obstacles) == 0:
                children.append(child)
                continue

            if self.rng.rand() < 0.5:      # TFS: most dangerous obstacles
                order = np.argsort([-o for o in child.orfs])
                for idx in order[:self.mutated]:
                    self._tfs(child, int(idx))
            else:                          # EFS: least dangerous obstacles
                order = np.argsort(child.orfs)
                for idx in order[:self.mutated]:
                    self._efs(child, int(idx))
            children.append(child)
        return children
