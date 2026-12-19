#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""集群离线占位规划器：对每架无人机分别调用单机 planner_stub。

只用于不启动 ROS 时验证 swarm_fuzz 的选点/插墙/回退流程；真实实验必须用
swarm_adapter.SwarmPlanner。
"""
import planner_stub


def plan(mp):
    old_start, old_goal = mp.start, mp.goal
    out = []
    for d in mp.drones:
        mp.start = tuple(d["start"][:2])
        mp.goal = tuple(d["goal"][:2])
        out.append(planner_stub.plan(mp))
    mp.start, mp.goal = old_start, old_goal
    return out
