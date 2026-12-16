#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""EGO 规划器适配（父进程）：把 CAFUZZ 的 plan(mp) 接口接到真实 EGO episode。

一轮 fuzz 迭代 = 一次完整 episode（见 ego_episode.py 子进程），因为
EGO 的 occupancy buffer 有状态、rospy/roslaunch 是单例。本模块只做：
  mp.obstacles(OBB) -> 插入墙参数 -> 子进程 -> 解析结果 -> metric.Traj。
不 import rospy，父进程保持纯 Python。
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
EPISODE = os.path.join(HERE, "ego_episode.py")
DEFAULT_CLOUD = os.path.expanduser("~/dpfuzzer_repo/RQ1/src/type1/map.npy")
ROS_SETUPS = [
    "/opt/ros/noetic/setup.bash",
    os.path.expanduser("~/ego-planner/devel/setup.bash"),
    os.path.expanduser("~/dpfuzzer_ws/devel/setup.bash --extend"),
]


def _source_prefix():
    scripts = []
    for s in ROS_SETUPS:
        path = os.path.expanduser(s.split(" ")[0])
        if os.path.exists(path):
            scripts.append("source " + os.path.expanduser(s))
    return " && ".join(scripts)


class EgoPlanner(object):
    """planner 接口：plan(mp) -> metric.Traj 或 None。

    mp 需提供 start/goal/obstacles（mapio.Map）。插入墙由 mp.obstacles 提供，
    也可用 walls 显式覆盖。基础设施失败（roscore/仿真起不来）抛 RuntimeError，
    规划器自身行为（碰撞/停滞/超时）通过 last_status 暴露，不当成异常。
    """

    def __init__(self, cloud=None, timeout=25.0, warmup=4.0, z=1.5,
                 map_size=(40.0, 24.0, 2.0), odom_topic="visual_slam/odom0",
                 log_root="/tmp/cafuzz_ego", python="python3"):
        # cloud=None 表示纯 OBB 场景（点云完全由 mp.obstacles 生成）
        self.cloud = os.path.abspath(cloud) if cloud else None
        self.timeout = float(timeout)
        self.warmup = float(warmup)
        self.z = float(z)
        self.map_size = tuple(map_size)
        self.odom_topic = odom_topic
        self.log_root = log_root
        self.python = python
        self._seq = 0
        self.last = None            # 最近一次 episode 的原始信息
        self.last_status = None     # reached / collision / immobility / timeout / error
        self.last_result = None     # result.json 内容

    def _cmd(self, out, walls_path, init, goal):
        args = [
            self.python, "-u", EPISODE,
            "--walls", walls_path,
            "--init", "%.3f" % init[0], "%.3f" % init[1], "%.3f" % init[2],
            "--goal", "%.3f" % goal[0], "%.3f" % goal[1], "%.3f" % goal[2],
            "--map-size", "%.1f" % self.map_size[0], "%.1f" % self.map_size[1],
            "%.1f" % self.map_size[2],
            "--timeout", "%.1f" % self.timeout,
            "--warmup", "%.1f" % self.warmup,
            "--odom-topic", self.odom_topic,
            "--log-dir", self.log_root,
            "--out", out,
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

        self._seq += 1
        tag = tag or "%s_%02d" % (time.strftime("%Y%m%d_%H%M%S"), self._seq)
        out = os.path.join(self.log_root, tag)
        os.makedirs(out, exist_ok=True)
        walls_path = os.path.join(out, "walls.json")
        with open(walls_path, "w") as f:
            json.dump([{k: float(w[k]) for k in ("cx", "cy", "angle", "hl", "ht")}
                       for w in walls], f)

        init = (float(mp.start[0]), float(mp.start[1]), self.z)
        goal = (float(mp.goal[0]), float(mp.goal[1]), self.z)
        cmd = self._cmd(out, walls_path, init, goal)

        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True, start_new_session=True, cwd=HERE)
        timed_out = False
        try:
            txt, _ = p.communicate(timeout=self.timeout + 180.0)
        except subprocess.TimeoutExpired:
            # SIGINT 让 executor 的 finally 清理 roscore/sim/planner
            timed_out = True
            p.send_signal(signal.SIGINT)
            try:
                txt, _ = p.communicate(timeout=30.0)
            except subprocess.TimeoutExpired:
                p.kill()
                txt, _ = p.communicate()

        rjson = os.path.join(out, "result.json")
        tfile = os.path.join(out, "trajectory.npz")
        self.last = {"tag": tag, "dir": out, "returncode": p.returncode,
                     "timed_out": timed_out, "stdout": txt, "walls": list(walls)}
        if p.returncode != 0 or not os.path.exists(rjson) or not os.path.exists(tfile):
            raise RuntimeError("EGO episode 失败（%s，rc=%s）：\n%s"
                               % (tag, p.returncode, txt[-2000:]))

        with open(rjson, "r") as f:
            self.last_result = json.load(f)
        self.last_status = self.last_result.get("result")
        arr = np.load(tfile)["trajectory"]
        if len(arr) < 3:
            return None

        tr = Traj(arr[:, 0], arr[:, 1], arr[:, 2])
        # 用 odom 直接给出的 v/a，避免差分噪声
        tr.vx = [float(v) for v in arr[:, 4]]
        tr.vy = [float(v) for v in arr[:, 5]]
        tr.ax = [float(v) for v in arr[:, 7]]
        tr.ay = [float(v) for v in arr[:, 8]]
        return tr
