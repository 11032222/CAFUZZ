#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线规划器（占位实现，用于跑通 fuzz 管线）。

说明：这不是 EGO，而是"栅格 A* + 曲率限速"的简化规划器。
     它的作用是在没有 ROS 的环境下验证指标/插墙/迭代流程；
     接真实 EGO 时替换 plan() 即可（见 RosPlanner 的接口约定）。
"""
import heapq
import math


def _astar(occ, nx, ny, x0, y0, res, start, goal):
    def to_cell(p):
        return (int((p[0] - x0) / res), int((p[1] - y0) / res))

    def to_world(c):
        return (x0 + (c[0] + 0.5) * res, y0 + (c[1] + 0.5) * res)

    def nearest_free(c):
        if 0 <= c[0] < nx and 0 <= c[1] < ny and not occ[c[1]][c[0]]:
            return c
        best, bd = None, 1e9
        for r in range(1, 40):
            for dj in range(-r, r + 1):
                for di in range(-r, r + 1):
                    i, j = c[0] + di, c[1] + dj
                    if 0 <= i < nx and 0 <= j < ny and not occ[j][i]:
                        d = di * di + dj * dj
                        if d < bd:
                            bd, best = d, (i, j)
            if best:
                return best
        return None

    s = nearest_free(to_cell(start))
    g = nearest_free(to_cell(goal))
    if s is None or g is None:
        return None

    def h(c):
        return math.hypot(c[0] - g[0], c[1] - g[1])

    openq = [(h(s), 0.0, s)]
    came, gscore = {}, {s: 0.0}
    nb = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    while openq:
        _, gs, cur = heapq.heappop(openq)
        if cur == g:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            path.reverse()
            return [to_world(c) for c in path]
        if gs > gscore.get(cur, 1e9):
            continue
        for di, dj, w in nb:
            ni, nj = cur[0] + di, cur[1] + dj
            if not (0 <= ni < nx and 0 <= nj < ny) or occ[nj][ni]:
                continue
            if di and dj and (occ[cur[1]][ni] or occ[nj][cur[0]]):
                continue                      # 不允许贴角穿越
            ng = gs + w * res
            if ng < gscore.get((ni, nj), 1e9):
                gscore[(ni, nj)] = ng
                came[(ni, nj)] = cur
                heapq.heappush(openq, (ng + h((ni, nj)) * res, ng, (ni, nj)))
    return None


def _shortcut(path, mp):
    """视线捷径：能直连就跳过中间点。"""
    if len(path) <= 2:
        return path
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not mp.los(path[i], path[j], step=0.20):
            j -= 1
        out.append(path[j])
        i = j
    return out


class Traj:
    def __init__(self, t, x, y):
        self.t, self.x, self.y = t, x, y


def _densify(path, step=0.10):
    pts = [path[0]]
    for a, b in zip(path, path[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(d / step))
        for k in range(1, n + 1):
            pts.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    return pts


def _speed_profile(pts, v_max=1.6, a_max=2.6, a_lat=1.5):
    n = len(pts)
    ds = [0.0] * n
    for i in range(1, n):
        ds[i] = math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
    # 曲率 -> 限速
    vlim = [v_max] * n
    for i in range(1, n - 1):
        ax, ay = pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]
        bx, by = pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]
        la, lb = math.hypot(ax, ay), math.hypot(bx, by)
        if la < 1e-6 or lb < 1e-6:
            continue
        cross = abs(ax * by - ay * bx) / (la * lb)
        kappa = cross / max(la, 1e-3)
        vlim[i] = min(v_max, math.sqrt(a_lat / max(kappa, 1e-3)))
    vlim[0] = 0.5          # 避免 s=0 处 v=0 造成的积分奇点
    vlim[-1] = 0.4
    v = list(vlim)
    for i in range(1, n):
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * a_max * ds[i]))
    for i in range(n - 2, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * a_max * ds[i + 1]))
    return v, ds


def plan(mp, v_max=1.6, dt=0.05, max_t=60.0):
    """返回 Traj 或 None（无可行路径）。"""
    occ, nx, ny, x0, y0, res = mp.raster(0.2, 0.35)
    path = _astar(occ, nx, ny, x0, y0, res, mp.start, mp.goal)
    if not path:
        return None
    path = _shortcut(path, mp)
    pts = _densify(path)
    v, ds = _speed_profile(pts, v_max=v_max)

    cum = [0.0]
    for d in ds[1:]:
        cum.append(cum[-1] + d)
    total = cum[-1]
    ts, xs, ys = [0.0], [pts[0][0]], [pts[0][1]]
    s, i, t = 0.0, 0, 0.0
    while s < total - 0.05 and t < max_t:
        while i < len(cum) - 2 and cum[i + 1] <= s:
            i += 1
        frac = (s - cum[i]) / max(ds[i + 1], 1e-6)
        vv = v[i] + (v[i + 1] - v[i]) * frac
        s += max(vv * dt, 1e-3)
        t += dt
        j = i
        while j < len(cum) - 2 and cum[j + 1] < s:
            j += 1
        fr = min((s - cum[j]) / max(ds[j + 1], 1e-6), 1.0)
        xs.append(pts[j][0] + (pts[j + 1][0] - pts[j][0]) * fr)
        ys.append(pts[j][1] + (pts[j + 1][1] - pts[j][1]) * fr)
        ts.append(t)
    return Traj(ts, xs, ys)
