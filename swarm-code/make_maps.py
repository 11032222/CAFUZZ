#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成 CAFUZZ/map 下的三张地图。

统一格式（JSON）：
{
  "id", "name", "desc",
  "bounds": [xmin, ymin, xmax, ymax],
  "start": [x, y], "goal": [x, y],
  "obstacles": [{"cx","cy","angle","hl","ht"}],   # OBB：angle 为长轴方向，hl 半长，ht 半厚
  "grid": null | {"res","x0","y0","nx","ny","rows":[str,...]}
}

用法：python3 make_maps.py
"""
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_DIR = os.path.abspath(os.path.join(HERE, "..", "map"))
MAZE_NPY = "/home/b110322/dpfuzzer_repo/RQ1/src/type1/map.npy"


def obb(cx, cy, angle, hl, ht):
    return {"cx": float(cx), "cy": float(cy),
            "angle": float(angle), "hl": float(hl), "ht": float(ht)}


def border(x0, y0, x1, y1, t=0.10):
    """四条边框墙（中心线贴边界，厚度 t）。"""
    w, h = x1 - x0, y1 - y0
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    return [
        obb(cx, y0, 0.0, w / 2, t),      # 下
        obb(cx, y1, 0.0, w / 2, t),      # 上
        obb(x0, cy, math.pi / 2, h / 2, t),  # 左
        obb(x1, cy, math.pi / 2, h / 2, t),  # 右
    ]


def map_empty():
    b = [0.0, 0.0, 20.0, 10.0]
    return {
        "id": "map1_empty",
        "name": "空旷矩形地图",
        "desc": "仅四周边界，起点在左侧中点，终点在右侧中点；用于验证直线基线与感知半径。",
        "bounds": b,
        "start": [2.0, 5.0],
        "goal": [18.0, 5.0],
        "obstacles": border(*b),
        "grid": None,
    }


def map_walls():
    b = [0.0, 0.0, 20.0, 10.0]
    obs = border(*b)
    # 上方悬墙：从顶边垂到 y=2.6
    obs.append(obb(5.34, (2.6 + 10.0) / 2, math.pi / 2, (10.0 - 2.6) / 2, 0.15))
    # 下方立墙：从底边升到 y=6.85
    obs.append(obb(13.4, (0.0 + 6.85) / 2, math.pi / 2, 6.85 / 2, 0.15))
    return {
        "id": "map2_walls",
        "name": "简单墙体地图",
        "desc": "左上起点、右下终点，两段交错竖墙构成一次绕行；用于中等复杂度与选侧测试。",
        "bounds": b,
        "start": [2.3, 8.2],
        "goal": [16.9, 1.9],
        "obstacles": obs,
        "grid": None,
    }


def map_maze():
    pts = np.load(MAZE_NPY)
    xy = pts[:, :2]
    x0, y0 = xy.min(axis=0) - 0.5
    x1, y1 = xy.max(axis=0) + 0.5
    res = 0.1
    nx = int(math.ceil((x1 - x0) / res))
    ny = int(math.ceil((y1 - y0) / res))
    occ = np.zeros((ny, nx), dtype=np.uint8)
    ix = np.clip(((xy[:, 0] - x0) / res).astype(int), 0, nx - 1)
    iy = np.clip(((xy[:, 1] - y0) / res).astype(int), 0, ny - 1)
    occ[iy, ix] = 1
    rows = ["".join("1" if c else "0" for c in row) for row in occ]
    return {
        "id": "map3_maze",
        "name": "DPFuzzer 复杂迷宫",
        "desc": "取自 DPFuzzer RQ1 type1 的 22196 点点云，0.1 m 栅格化；起点 (2,5)，终点 (6.5,-5)。",
        "bounds": [float(x0), float(y0), float(x1), float(y1)],
        "start": [2.0, 5.0],
        "goal": [6.5, -5.0],
        "obstacles": [],
        "grid": {"res": res, "x0": float(x0), "y0": float(y0),
                 "nx": nx, "ny": ny, "rows": rows},
    }


def main():
    os.makedirs(MAP_DIR, exist_ok=True)
    maps = [map_empty(), map_walls(), map_maze()]
    index = []
    for m in maps:
        path = os.path.join(MAP_DIR, m["id"] + ".json")
        with open(path, "w", encoding="utf-8") as f:
            json.dump(m, f, ensure_ascii=False)
        index.append({"id": m["id"], "name": m["name"], "desc": m["desc"],
                      "bounds": m["bounds"], "start": m["start"], "goal": m["goal"]})
        n_obs = len(m["obstacles"])
        n_grid = 0 if not m["grid"] else int(sum(r.count("1") for r in m["grid"]["rows"]))
        print(f"[map] {m['id']:12s} bounds={m['bounds']} obb={n_obs} grid_cells={n_grid} "
              f"-> {os.path.relpath(path, HERE)}")
    with open(os.path.join(MAP_DIR, "index.json"), "w", encoding="utf-8") as f:
        json.dump(index, f, ensure_ascii=False, indent=2)


if __name__ == "__main__":
    main()
