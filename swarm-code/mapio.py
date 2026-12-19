#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地图读取与几何查询：OBB 障碍 + 栅格地图统一接口。"""
import json
import math
import os

MAP_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "map-swarm"))
INDEX = os.path.join(MAP_DIR, "index.json")


def list_maps():
    with open(INDEX, encoding="utf-8") as f:
        return json.load(f)


def load_map(map_id):
    with open(os.path.join(MAP_DIR, map_id + ".json"), encoding="utf-8") as f:
        return Map(json.load(f))


class Map:
    def __init__(self, raw):
        self.raw = raw
        self.id = raw["id"]
        self.name = raw["name"]
        self.bounds = raw["bounds"]          # xmin,ymin,xmax,ymax
        self.start = tuple(raw["start"])
        self.goal = tuple(raw["goal"])
        # 集群：每架无人机的起终点（2D 或 3D 均可，取前两维）
        self.drones = []
        raw_drones = raw.get("drones") or []
        if raw_drones:
            for i, d in enumerate(raw_drones):
                self.drones.append({
                    "id": int(d.get("id", i)),
                    "start": tuple(float(v) for v in d["start"]),
                    "goal": tuple(float(v) for v in d["goal"]),
                })
        else:
            self.drones.append({"id": 0, "start": self.start, "goal": self.goal})
        self.swarm = dict(raw.get("swarm") or {})
        self.obstacles = list(raw["obstacles"])   # OBB 列表（可追加插入墙）
        self.grid = raw.get("grid")
        # 预编译 OBB 三角函数
        self._obb = []
        for o in self.obstacles:
            self._obb.append((o["cx"], o["cy"], math.cos(o["angle"]),
                              math.sin(o["angle"]), o["hl"], o["ht"]))
        if self.grid:
            self._gx0 = self.grid["x0"]
            self._gy0 = self.grid["y0"]
            self._res = self.grid["res"]
            self._nx = self.grid["nx"]
            self._ny = self.grid["ny"]
            self._rows = self.grid["rows"]

    # ---------- 基础查询 ----------
    def add_obstacle(self, cx, cy, angle, hl, ht):
        o = {"cx": float(cx), "cy": float(cy), "angle": float(angle),
             "hl": float(hl), "ht": float(ht)}
        self.obstacles.append(o)
        self._obb.append((o["cx"], o["cy"], math.cos(o["angle"]),
                          math.sin(o["angle"]), o["hl"], o["ht"]))
        return o

    def solid(self, x, y):
        for cx, cy, c, s, hl, ht in self._obb:
            dx, dy = x - cx, y - cy
            u = dx * c + dy * s
            v = -dx * s + dy * c
            if abs(u) <= hl and abs(v) <= ht:
                return True
        if self.grid:
            i = int((x - self._gx0) / self._res)
            j = int((y - self._gy0) / self._res)
            if 0 <= i < self._nx and 0 <= j < self._ny:
                return self._rows[j][i] == "1"
        return False

    def inside_bounds(self, x, y, margin=0.0):
        x0, y0, x1, y1 = self.bounds
        return x0 + margin <= x <= x1 - margin and y0 + margin <= y <= y1 - margin

    # ---------- 射线 ----------
    def ray(self, px, py, dx, dy, max_d, step=0.08):
        """返回沿方向 (dx,dy) 到首个障碍的距离；无命中返回 max_d。"""
        n = int(max_d / step) + 1
        for k in range(1, n + 1):
            t = min(k * step, max_d)
            if self.solid(px + dx * t, py + dy * t):
                return t
        return max_d

    def los(self, p, q, step=0.10, tol=0.10):
        """p→q 视线是否通畅（末端留 tol 容差，避免 q 贴墙时误判）。"""
        dx, dy = q[0] - p[0], q[1] - p[1]
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return True
        dx, dy = dx / d, dy / d
        n = int(max(d - tol, 0) / step)
        for k in range(1, n + 1):
            t = k * step
            if self.solid(p[0] + dx * t, p[1] + dy * t):
                return False
        return True

    def lateral_free(self, q, e, side, max_r, step=0.08):
        """从 q 沿 side*e 方向到最近障碍的横向距离。"""
        dx, dy = e[0] * side, e[1] * side
        n = int(max_r / step) + 1
        for k in range(1, n + 1):
            t = min(k * step, max_r)
            if self.solid(q[0] + dx * t, q[1] + dy * t):
                return t
        return max_r

    # ---------- 栅格化（给 A* 用） ----------
    def raster(self, res=0.2, inflate=0.35):
        x0, y0, x1, y1 = self.bounds
        nx = max(2, int(math.ceil((x1 - x0) / res)))
        ny = max(2, int(math.ceil((y1 - y0) / res)))
        # 用环形采样近似膨胀，OBB 与栅格地图通用
        ring = [(inflate * math.cos(2 * math.pi * k / 12),
                 inflate * math.sin(2 * math.pi * k / 12)) for k in range(12)]
        ring.append((0.0, 0.0))
        occ = [[False] * nx for _ in range(ny)]
        for j in range(ny):
            y = y0 + (j + 0.5) * res
            for i in range(nx):
                x = x0 + (i + 0.5) * res
                if not self.inside_bounds(x, y, max(inflate * 0.5, res)):
                    occ[j][i] = True
                    continue
                for dx, dy in ring:
                    if self.solid(x + dx, y + dy):
                        occ[j][i] = True
                        break
        return occ, nx, ny, x0, y0, res
