#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""插入后的全局可行性检查：最宽路径的瓶颈间隙。

在 0.1 m 栅格上计算每个点到最近 OBB 障碍的距离，再用最大瓶颈路径
（Dijkstra，路径值取沿途最小间隙）求起点到终点的最大可通过间隙。
返回值是无人机中心到障碍的最小允许距离（米）：≥ r_s 才存在物理可行路径。

点云栅格地图（mp.grid）暂不参与：OBB 距离会把栅格障碍当自由空间，
返回 None 表示"不做判定"。
"""
import heapq

import numpy as np


def _clearance(mp, res):
    x0, y0, x1, y1 = mp.bounds
    nx = int(round((x1 - x0) / res)) + 1
    ny = int(round((y1 - y0) / res)) + 1
    xs = x0 + np.arange(nx) * res
    ys = y0 + np.arange(ny) * res
    X, Y = np.meshgrid(xs, ys)
    clear = np.full(X.shape, np.inf)
    for cx, cy, c, s, hl, ht in mp._obb:
        dx, dy = X - cx, Y - cy
        u = dx * c + dy * s
        v = -dx * s + dy * c
        du = np.abs(u) - hl
        dv = np.abs(v) - ht
        d = (np.hypot(np.maximum(du, 0.0), np.maximum(dv, 0.0))
             + np.minimum(np.maximum(du, dv), 0.0))
        np.minimum(clear, d, out=clear)
    return xs, ys, clear


def bottleneck_clearance(mp, res=0.1, start=None, goal=None):
    """起点到终点的最大瓶颈间隙（米）；不支持的地图返回 None。

    集群地图默认对每架无人机的 start→goal 各算一次，取最小值（因为任意
    一架失败都算 oracle，插入动作空间也必须对所有无人机可行）。
    """
    if getattr(mp, "grid", None):
        return None
    drones = getattr(mp, "drones", None) or []
    if start is None and goal is None and len(drones) > 1:
        vals = []
        for d in drones:
            v = bottleneck_clearance(mp, res=res, start=d["start"][:2], goal=d["goal"][:2])
            if v is None:
                return None
            vals.append(v)
        return min(vals)
    if start is None:
        start = getattr(mp, "start", None)
    if goal is None:
        goal = getattr(mp, "goal", None)
    if start is None or goal is None:
        return None
    xs, ys, clear = _clearance(mp, res)

    def cell(p):
        i = int(round((p[0] - xs[0]) / res))
        j = int(round((p[1] - ys[0]) / res))
        return (max(0, min(len(xs) - 1, i)),
                max(0, min(len(ys) - 1, j)))

    si, sj = cell(start)
    gi, gj = cell(goal)
    if clear[sj, si] <= 0 or clear[gj, gi] <= 0:
        return 0.0
    ny, nx = clear.shape
    best = np.full((ny, nx), -1.0)
    best[sj, si] = clear[sj, si]
    heap = [(-best[sj, si], sj, si)]
    while heap:
        nb, j, i = heapq.heappop(heap)
        cur = -nb
        if cur < best[j, i] - 1e-9:
            continue
        if (j, i) == (gj, gi):
            return float(cur)
        for dj, di in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nj, ni = j + dj, i + di
            if 0 <= nj < ny and 0 <= ni < nx:
                nv = min(cur, float(clear[nj, ni]))
                if nv > best[nj, ni] + 1e-9:
                    best[nj, ni] = nv
                    heapq.heappush(heap, (-nv, nj, ni))
    return 0.0
