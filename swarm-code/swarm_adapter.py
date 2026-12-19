#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""EGO-Swarm 规划器适配（父进程）。

每轮 fuzz = 一次完整 3 机 swarm episode（子进程 swarm_episode.py）。
父进程只做：
  mp.obstacles(OBB) + mp.drones(起终点) -> 子进程 -> trajectories.npz / result.json
不 import rospy，保持纯 Python。
"""
import json
import os
import shlex
import signal
import subprocess
import time

import numpy as np

from metric import Traj

HERE = os.path.dirname(os.path.abspath(__file__))
EPISODE = os.path.join(HERE, "swarm_episode.py")
ROS_SETUPS = [
    "/opt/ros/noetic/setup.bash",
    os.path.expanduser("~/ego-planner-swarm/devel/setup.bash"),
    os.path.expanduser("~/dpfuzzer_ws/devel/setup.bash --extend"),
]


def _source_prefix():
    scripts = []
    for s in ROS_SETUPS:
        path = os.path.expanduser(s.split(" ")[0])
        if os.path.exists(path):
            scripts.append("source " + os.path.expanduser(s))
    return " && ".join(scripts)


class SwarmPlanner(object):
    """planner 接口：plan(mp) -> [Traj, ...]（每机一条，按 mp.drones 顺序）。"""

    def __init__(self, cloud=None, timeout=90.0, warmup=4.0, z=1.5,
                 map_size=(40.0, 24.0, 3.0), clearance=0.30,
                 log_root="/tmp/cafuzz_swarm", python="python3"):
        self.cloud = os.path.abspath(cloud) if cloud else None
        self.timeout = float(timeout)
        self.warmup = float(warmup)
        self.z = float(z)
        self.map_size = tuple(map_size)
        self.clearance = float(clearance)
        self.log_root = log_root
        self.python = python
        self._seq = 0
        self.last = None
        self.last_status = None
        self.last_result = None
        self.last_oracle_kind = None
        self.last_drones = []
        self.last_failed = []
        self.last_swarm_distance = None

    def _cmd(self, out, walls_path, formation_path):
        args = [
            self.python, "-u", EPISODE,
            "--walls", walls_path,
            "--formation", formation_path,
            "--out", out,
            "--timeout", "%.1f" % self.timeout,
            "--warmup", "%.1f" % self.warmup,
            "--map-size", "%.1f" % self.map_size[0],
            "%.1f" % self.map_size[1], "%.1f" % self.map_size[2],
            "--clearance", "%.2f" % self.clearance,
            "--log-dir", self.log_root,
        ]
        if self.cloud:
            args += ["--cloud", self.cloud]
        return ["bash", "-c",
                _source_prefix() + " && exec " + " ".join(shlex.quote(a) for a in args)]

    def plan(self, mp, walls=None, tag=None):
        if walls is None:
            walls = mp.obstacles
        if self.cloud and not os.path.exists(self.cloud):
            raise RuntimeError("点云文件不存在：%s" % self.cloud)
        drones = getattr(mp, "drones", None) or [
            {"id": 0, "start": mp.start, "goal": mp.goal}]
        if not drones:
            raise RuntimeError("地图没有定义无人机起终点")

        self._seq += 1
        tag = tag or "%s_%02d" % (time.strftime("%Y%m%d_%H%M%S"), self._seq)
        out = os.path.join(self.log_root, tag)
        os.makedirs(out, exist_ok=True)

        walls_path = os.path.join(out, "walls.json")
        with open(walls_path, "w") as f:
            json.dump([{k: float(w[k]) for k in ("cx", "cy", "angle", "hl", "ht")}
                       for w in walls], f)
        formation = []
        for i, d in enumerate(drones):
            s = d["start"]
            g = d["goal"]
            formation.append({
                "id": i,
                "init": [float(s[0]), float(s[1]), self.z],
                "goal": [float(g[0]), float(g[1]), self.z],
            })
        formation_path = os.path.join(out, "formation.json")
        with open(formation_path, "w") as f:
            json.dump(formation, f)

        cmd = self._cmd(out, walls_path, formation_path)
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True, start_new_session=True, cwd=HERE)
        timed_out = False
        try:
            txt, _ = p.communicate(timeout=self.timeout + 180.0)
        except subprocess.TimeoutExpired:
            timed_out = True
            p.send_signal(signal.SIGINT)
            try:
                txt, _ = p.communicate(timeout=30.0)
            except subprocess.TimeoutExpired:
                p.kill()
                txt, _ = p.communicate()

        rjson = os.path.join(out, "result.json")
        tfile = os.path.join(out, "trajectories.npz")
        self.last = {"tag": tag, "dir": out, "returncode": p.returncode,
                     "timed_out": timed_out, "stdout": txt, "walls": list(walls)}
        if p.returncode != 0 or not os.path.exists(rjson) or not os.path.exists(tfile):
            raise RuntimeError("Swarm episode 失败（%s，rc=%s）：\n%s"
                               % (tag, p.returncode, txt[-2000:]))

        with open(rjson, "r") as f:
            self.last_result = json.load(f)
        self.last_status = self.last_result.get("result")
        self.last_oracle_kind = self.last_result.get("oracle_kind")
        self.last_drones = self.last_result.get("drones") or []
        self.last_failed = self.last_result.get("failed_drones") or []
        self.last_swarm_distance = self.last_result.get("min_swarm_distance")

        arrs = np.load(tfile)
        trajs = []
        for i in range(len(formation)):
            key = "drone_%d" % i
            arr = arrs[key] if key in arrs.files else np.zeros((0, 10))
            if len(arr) < 3:
                trajs.append(None)
                continue
            tr = Traj(arr[:, 0], arr[:, 1], arr[:, 2])
            if arr.shape[1] >= 9:
                tr.vx = [float(v) for v in arr[:, 4]]
                tr.vy = [float(v) for v in arr[:, 5]]
                tr.ax = [float(v) for v in arr[:, 7]]
                tr.ay = [float(v) for v in arr[:, 8]]
            trajs.append(tr)
        if all(t is None for t in trajs):
            return None
        return trajs
