#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 type1（map3_maze）上跑 EGO 无障碍 baseline，检查 episode 复现性。

用法：python3 run_ego_case.py --runs 3
结果：../result/<id>.json（同时进入 result/index.json）
"""
import argparse
import time

import resultio
from ego_adapter import DEFAULT_CLOUD, EgoPlanner
from mapio import load_map


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--map", default="map3_maze")
    ap.add_argument("--cloud", default=DEFAULT_CLOUD, help="默认用 RQ1 type1/map.npy")
    ap.add_argument("--timeout", type=float, default=25.0)
    ap.add_argument("--warmup", type=float, default=4.0)
    args = ap.parse_args()

    mp = load_map(args.map)
    planner = EgoPlanner(cloud=args.cloud, timeout=args.timeout, warmup=args.warmup)
    session = time.strftime("%Y%m%d_%H%M%S")   # 避免不同批次互相覆盖 episode 目录
    runs = []
    for k in range(args.runs):
        t0 = time.time()
        traj = planner.plan(mp, tag="%s_baseline_%02d" % (session, k + 1))
        meta = planner.last_result or {}
        rec = {
            "run": k + 1,
            "result": meta.get("result"),
            "reason": meta.get("reason"),
            "duration": meta.get("duration"),
            "min_distance": meta.get("min_distance"),
            "n_points": 0 if traj is None else len(traj),
            "wall_clock": round(time.time() - t0, 2),
            "dir": planner.last["dir"],
        }
        runs.append(rec)
        print("[ego] run %d/%d result=%s duration=%.3f min_distance=%.3f n=%d (%.1fs)"
              % (rec["run"], args.runs, rec["result"], rec["duration"] or 0.0,
                 rec["min_distance"], rec["n_points"], rec["wall_clock"]))

    reached = sum(1 for r in runs if r["result"] == "reached")
    durs = [r["duration"] for r in runs if r["duration"]]
    spread = (max(durs) - min(durs)) if durs else None
    bundle = {
        "map": mp.id,
        "session": session,
        "cloud": planner.cloud,
        "goal": [mp.goal[0], mp.goal[1], planner.z],
        "init": [mp.start[0], mp.start[1], planner.z],
        "timeout": planner.timeout,
        "warmup": planner.warmup,
        "runs": runs,
        "reached": reached,
        "duration_spread": spread,
        "stable": reached == args.runs,
    }
    print("[ego] %d/%d reached, duration spread=%s"
          % (reached, args.runs, "n/a" if spread is None else "%.3f" % spread))
    rid = resultio.save_run("ego_baseline", args.map, bundle)
    print("[ego] -> result/%s.json" % rid)


if __name__ == "__main__":
    main()
