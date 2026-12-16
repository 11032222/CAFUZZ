#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""EGO 单 episode 桥接（子进程入口）。

CAFUZZ 的一轮迭代 = 一张地图 + 一组插入墙上的完整 EGO episode：
  发布点云 -> 起仿真 -> 等深度相机建图 -> 起规划器 -> 记录 odom -> oracle 判定。

必须作为子进程运行：EGO 的 occupancy buffer 有状态，rospy/roslaunch 也是单例。
父进程见 ego_adapter.py；本脚本只做几何采样与结果落盘，不做指标计算。

用法（需先 source ROS / ego-planner / dpfuzzer 环境）：
  python3 ego_episode.py --cloud type1/map.npy --walls walls.json --out /tmp/ep0
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DPFUZZER_SCRIPTS = os.path.expanduser("~/dpfuzzer_ws/src/dpfuzzer/scripts")
if DPFUZZER_SCRIPTS not in sys.path:
    sys.path.insert(0, DPFUZZER_SCRIPTS)

from dp_executor import EgoPlannerExecutor  # noqa: E402  (依赖 ROS 环境)

RES = 0.1            # 点云采样分辨率，与 dp_scenario.RES 一致
Z0, Z1 = -0.2, 3.0   # 墙的竖直范围，与 RQ1 type1 点云一致


def wall_points(w, res=RES):
    """把 OBB 插入墙采样成竖直薄板点云（矩形四边 + 全高度）。

    CAFUZZ 的插入墙是有 0.3 m 厚度的 OBB，所以采样四条边而不是单张纸片；
    深度相机只会看到近侧表面，与真实遮挡一致。
    """
    cx, cy = float(w["cx"]), float(w["cy"])
    ang = float(w["angle"])
    hl, ht = float(w["hl"]), float(w["ht"])
    c, s = math.cos(ang), math.sin(ang)
    corners = [(-hl, -ht), (hl, -ht), (hl, ht), (-hl, ht)]
    xy = []
    for k in range(4):
        u0, v0 = corners[k]
        u1, v1 = corners[(k + 1) % 4]
        n = max(2, int(math.hypot(u1 - u0, v1 - v0) / res) + 1)
        for i in range(n):
            t = i / float(n - 1)
            u = u0 + (u1 - u0) * t
            v = v0 + (v1 - v0) * t
            xy.append((cx + u * c - v * s, cy + u * s + v * c))
    xy = np.unique(np.round(np.asarray(xy, dtype=np.float64), 6), axis=0)

    zs = np.arange(Z0, Z1 + 1e-9, res)
    out = np.empty((len(xy) * len(zs), 3), dtype=np.float64)
    for i, z in enumerate(zs):
        out[i * len(xy):(i + 1) * len(xy), :2] = xy
        out[i * len(xy):(i + 1) * len(xy), 2] = z
    return out


def obb_distance(w, p, c=None, s=None):
    """点到 OBB 的带符号距离（内部为负），z 超出墙高时并入竖直分量。"""
    cx, cy = float(w["cx"]), float(w["cy"])
    hl, ht = float(w["hl"]), float(w["ht"])
    c = math.cos(float(w["angle"])) if c is None else c
    s = math.sin(float(w["angle"])) if s is None else s
    dx, dy = p[0] - cx, p[1] - cy
    u = dx * c + dy * s
    v = -dx * s + dy * c
    qu = abs(u) - hl
    qv = abs(v) - ht
    if qu <= 0.0 and qv <= 0.0:
        d = max(qu, qv)
    else:
        d = math.hypot(max(qu, 0.0), max(qv, 0.0))

    z = p[2]
    if z < Z0:
        dz = Z0 - z
    elif z > Z1:
        dz = z - Z1
    else:
        dz = 0.0
    return math.hypot(max(d, 0.0), dz) if d > 0.0 else d


class CloudScenario(object):
    """EgoPlannerExecutor 需要的最小场景接口：point_cloud / nearest_distance。"""

    def __init__(self, cloud, walls=()):
        cloud = np.asarray(cloud, dtype=np.float32).reshape(-1, 3)
        self.cloud = cloud
        self.walls = []
        for w in walls:
            w = {k: float(w[k]) for k in ("cx", "cy", "angle", "hl", "ht")}
            self.walls.append(w)
        chunks = [cloud.astype(np.float64)]
        for w in self.walls:
            chunks.append(wall_points(w))
        self._cloud = np.vstack([ch for ch in chunks if len(ch)])

    def point_cloud(self):
        return self._cloud

    def nearest_distance(self, p):
        best = float("inf")
        if len(self.cloud):
            dx = self.cloud[:, 0] - p[0]
            dy = self.cloud[:, 1] - p[1]
            dz = self.cloud[:, 2] - p[2]
            best = math.sqrt(float((dx * dx + dy * dy + dz * dz).min()))
        for w in self.walls:
            d = obb_distance(w, p)
            if d < best:
                best = d
        return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cloud", default=None, help="基础点云 .npy（Nx3）；纯 OBB 场景可省略")
    ap.add_argument("--walls", default=None, help="插入墙 OBB 列表 json")
    ap.add_argument("--init", nargs=3, type=float, default=[2.0, 5.0, 1.5])
    ap.add_argument("--goal", nargs=3, type=float, default=[6.5, -5.0, 1.5])
    ap.add_argument("--map-size", nargs=3, type=float, default=[40.0, 24.0, 2.0])
    ap.add_argument("--timeout", type=float, default=25.0)
    ap.add_argument("--warmup", type=float, default=4.0)
    ap.add_argument("--odom-topic", default="visual_slam/odom0")
    ap.add_argument("--log-dir", default="/tmp/cafuzz_ego")
    ap.add_argument("--out", required=True, help="本 episode 的输出目录")
    args = ap.parse_args()

    if args.cloud:
        raw = np.load(args.cloud)
        cloud = raw.reshape(-1, 3) if raw.ndim != 2 else raw[:, :3]
    else:
        cloud = np.zeros((0, 3))
    walls = []
    if args.walls and os.path.exists(args.walls):
        with open(args.walls, "r") as f:
            walls = json.load(f)

    scenario = CloudScenario(cloud, walls)
    os.makedirs(args.out, exist_ok=True)
    log_dir = os.path.join(args.log_dir, os.path.basename(os.path.abspath(args.out)))

    ex = EgoPlannerExecutor(
        scenario, goal=tuple(args.goal), init=tuple(args.init),
        timeout=args.timeout, map_size=tuple(args.map_size),
        odom_topic=args.odom_topic, log_dir=log_dir, warmup=args.warmup,
    )
    res = ex.run()

    arr = np.asarray(res["trajectory"], dtype=np.float64)
    np.savez(os.path.join(args.out, "trajectory.npz"), trajectory=arr)
    meta = {k: res[k] for k in ("result", "reason", "duration",
                                "min_distance", "goal", "init")}
    meta["n_samples"] = int(len(arr))
    meta["n_cloud"] = int(len(scenario.point_cloud()))
    meta["n_walls"] = len(scenario.walls)
    with open(os.path.join(args.out, "result.json"), "w") as f:
        json.dump(meta, f)

    print("EPISODE result=%s reason=%s duration=%.3f min_distance=%.3f n=%d walls=%d"
          % (meta["result"], meta["reason"], meta["duration"],
             meta["min_distance"], meta["n_samples"], meta["n_walls"]))


if __name__ == "__main__":
    main()
