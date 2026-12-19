#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""指标与插墙的单元测试（对应 metric_spec.md §3.2、§9）。

运行：python3 test_metric.py
"""
import math
import unittest

import fuzz
from mapio import Map
from metric import INF, Params, Traj, _brake_time, _q_vis, analyze, compute_series


class FakeMap:
    """最小几何替身：轴对齐盒子 + 可选的点命中覆盖。"""

    def __init__(self, boxes=(), hit_points=()):
        self.boxes = list(boxes)
        self.hit_points = list(hit_points)

    def solid(self, x, y):
        for px, py, r in self.hit_points:
            if math.hypot(x - px, y - py) <= r:
                return True
        for x0, x1, y0, y1 in self.boxes:
            if x0 <= x <= x1 and y0 <= y <= y1:
                return True
        return False

    def los(self, p, q, step=0.05, tol=0.05):
        dx, dy = q[0] - p[0], q[1] - p[1]
        d = math.hypot(dx, dy)
        if d < 1e-9:
            return True
        ux, uy = dx / d, dy / d
        n = int(max(d - tol, 0.0) / step)
        for k in range(1, n + 1):
            t = k * step
            if self.solid(p[0] + ux * t, p[1] + uy * t):
                return False
        return True

    def lateral_free(self, q, e, side, max_r, step=0.05):
        n = int(max_r / step) + 1
        for k in range(1, n + 1):
            t = min(k * step, max_r)
            if self.solid(q[0] + e[0] * side * t, q[1] + e[1] * side * t):
                return t
        return max_r


def straight_traj(length=20.0, speed=1.5, dt=0.05):
    n = int(length / (speed * dt)) + 1
    t = [i * dt for i in range(n)]
    x = [speed * ti for ti in t]
    y = [0.0] * n
    return Traj(t, x, y)


def arc_traj(radius=3.0, speed=1.5, dt=0.05, ang0=-0.5, ang1=1.5):
    n = int((ang1 - ang0) * radius / (speed * dt)) + 1
    t, x, y = [], [], []
    for i in range(n):
        ti = i * dt
        th = ang0 + speed * ti / radius
        t.append(ti)
        x.append(radius * math.cos(th))
        y.append(radius * math.sin(th))
    return Traj(t, x, y)


class TestBrakeTime(unittest.TestCase):
    def test_branches(self):
        prm = Params()
        t, stop = _brake_time(1.0, 0.0, prm)
        self.assertEqual(t, INF)
        self.assertFalse(stop)

        # 已低于通过速度：t = d / c
        t, stop = _brake_time(1.0, 0.2, prm)
        self.assertAlmostEqual(t, 5.0)
        self.assertTrue(stop)

        # 来不及减到 v_min：t = (c - sqrt(c² - 2ad)) / a
        d, c = 0.1, 1.5
        t, stop = _brake_time(d, c, prm)
        expect = (c - math.sqrt(c * c - 2 * prm.a_max * d)) / prm.a_max
        self.assertAlmostEqual(t, expect)
        self.assertFalse(stop)

        # 来得及减到 v_min：两段式
        d, c = 1.0, 1.5
        t, stop = _brake_time(d, c, prm)
        s_brake = (c * c - prm.v_min ** 2) / (2 * prm.a_max)
        expect = (c - prm.v_min) / prm.a_max + (d - s_brake) / prm.v_min
        self.assertAlmostEqual(t, expect)
        self.assertTrue(stop)


class TestGeometry(unittest.TestCase):
    def test_q_vis_stops_at_occluder(self):
        tr = straight_traj(length=10.0)
        mp = FakeMap([(2.0, 2.1, -1.0, 1.0)])
        qj, d = _q_vis(mp, tr, 0, Params())
        self.assertIsNotNone(qj)
        self.assertLess(d, 2.5)          # 修复后会回退，不会跳到墙后 4 m

    def test_critical_width_formula(self):
        tr = straight_traj()
        # 墙在 y=±20，C_avail ≥ y_max（y_cap=20）
        mp = FakeMap([(-10.0, 60.0, 20.0, 21.0),
                      (-10.0, 60.0, -21.0, -20.0)])
        prm = Params(r_sense=4.0, l_horizon=25.0, y_cap=20.0)
        series = compute_series(mp, tr, prm)
        self.assertTrue(series)
        s = series[len(series) // 2]
        self.assertGreaterEqual(s["cav_easy"], s["ymax_easy"] - 1e-9)
        self.assertAlmostEqual(s["L_easy"], 2.0 * (s["ymax_easy"] - prm.r_s))

    def test_mirror_invariance(self):
        tr = straight_traj()
        prm = Params(r_sense=4.0, l_horizon=10.0)
        a = compute_series(FakeMap([(3.0, 6.0, 1.5, 2.0)]), tr, prm)
        b = compute_series(FakeMap([(3.0, 6.0, -2.0, -1.5)]), tr, prm)
        self.assertEqual(len(a), len(b))
        for x, y in zip(a, b):
            self.assertAlmostEqual(x["L_easy"], y["L_easy"], places=6)

    def test_monotonic_easy_side(self):
        tr = straight_traj()
        prm = Params(r_sense=4.0, l_horizon=10.0)
        prev = None
        for w in (4.0, 3.0, 2.0, 1.0, 0.5):
            mp = FakeMap([(0.0, 60.0, 0.05, 0.10),          # 封住 -y 侧
                          (0.0, 60.0, w, w + 0.10)])
            series = compute_series(mp, tr, prm)
            self.assertTrue(series)
            cur = series[0]["L_easy"]
            if prev is not None:
                self.assertLessEqual(cur, prev + 1e-9)
            prev = cur

    def test_nonpositive_flag(self):
        tr = straight_traj()
        mp = FakeMap([(0.0, 60.0, 0.10, 0.20),
                      (0.0, 60.0, -0.20, -0.10)])
        series = compute_series(mp, tr, Params(r_sense=4.0))
        self.assertTrue(series)
        s = series[0]
        self.assertLessEqual(s["L_easy"], 0.0)
        self.assertIn("NONPOSITIVE", s["flags"])
        series, _ = analyze(series, Params(r_sense=4.0))
        self.assertFalse(series[0]["valid"])

    def test_invalid_projection(self):
        tr = arc_traj()
        prm = Params(r_sense=4.0, l_horizon=10.0)
        base = compute_series(FakeMap(), tr, prm)
        self.assertTrue(base)
        cand = max(base, key=lambda s: abs(s["yperp"]))
        self.assertGreater(abs(cand["yperp"]), 0.5)
        eq = (-cand["hqy"], cand["hqx"])
        px = cand["qx"] + cand["yperp"] * eq[0]
        py = cand["qy"] + cand["yperp"] * eq[1]
        mp = FakeMap(hit_points=[(px, py, 0.03)])
        series = compute_series(mp, tr, prm)
        s = min(series, key=lambda x: abs(x["t"] - cand["t"]))
        self.assertTrue(s["invalid"])
        self.assertIn("INVALID", s["flags"])

    def test_no_nan_inf(self):
        tr = straight_traj()
        prm = Params(r_sense=4.0, l_horizon=25.0)
        series = compute_series(FakeMap([(-10, 60, 20, 21),
                                         (-10, 60, -21, -20)]), tr, prm)
        self.assertTrue(series)
        for s in series:
            for key in ("L_easy", "L_hard", "t_hit", "t_m",
                        "ymax_easy", "cav_easy", "u", "j"):
                self.assertTrue(math.isfinite(s[key]), key)


class TestInsert(unittest.TestCase):
    def test_wall_is_perpendicular_to_heading(self):
        raw = {"id": "t", "name": "t", "bounds": [0, 0, 10, 10],
               "start": [0, 0], "goal": [10, 0], "obstacles": [], "grid": None}
        mp = Map(raw)
        s = {"t": 0.0, "qx": 5.0, "qy": 5.0, "hqx": 1.0, "hqy": 0.0,
             "L_easy": 2.0, "L_hard": 2.0}
        o = fuzz._insert(mp, s, 2.0)
        self.assertAlmostEqual(o["hl"], 1.0)
        self.assertAlmostEqual(o["ht"], 0.15)
        self.assertAlmostEqual(abs(math.cos(o["angle"])), 0.0, places=6)
        self.assertTrue(mp.solid(5.0, 5.9))     # 长轴沿 y
        self.assertFalse(mp.solid(5.9, 5.0))    # 不是沿 x


if __name__ == "__main__":
    unittest.main(verbosity=2)
