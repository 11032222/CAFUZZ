#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Run one scenario with Ego-Planner-Swarm."""

import argparse
import json
import os
import os.path as osp
import sys

import numpy as np

sys.path.insert(0, osp.dirname(osp.abspath(__file__)))

from dp_scenario import Scenario
from dp_sites import detect_site, swarm_formation
from dp_swarm_executor import SwarmExecutor


def main():
    os.environ.setdefault("ROS_HOME", "/tmp/dpfuzzer_ros_home")
    os.makedirs(os.environ["ROS_HOME"], exist_ok=True)
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--out", default="results_swarm")
    ap.add_argument("--site", default=None)
    ap.add_argument("--drones", type=int, default=3)
    ap.add_argument("--timeout", type=float, default=25.0)
    ap.add_argument("--warmup", type=float, default=4.0)
    ap.add_argument("--clearance", type=float, default=0.30)
    ap.add_argument("--map-size", type=float, nargs=3, default=(40.0, 24.0, 3.0))
    args = ap.parse_args()

    scenario = Scenario.from_json(args.scenario)
    site = args.site or detect_site(scenario)
    if site is None:
        ap.error("cannot infer the basic scenario, pass --site")
    formation = swarm_formation(site, n=args.drones)
    os.makedirs(args.out, exist_ok=True)

    executor = SwarmExecutor(scenario, formation, timeout=args.timeout,
                             map_size=args.map_size, clearance=args.clearance,
                             warmup=args.warmup, log_dir=osp.join(args.out, "logs"))
    result = executor.run()

    np.savez_compressed(osp.join(args.out, "trajectory.npz"),
                        trajectory=result["trajectory"],
                        **{"drone_%d" % i: t for i, t in enumerate(result["trajectories"])})
    summary = {k: v for k, v in result.items() if k not in ("trajectory", "trajectories")}
    summary["site"] = site
    summary["scenario"] = osp.abspath(args.scenario)
    summary["samples"] = int(len(result["trajectory"]))
    for key in ("min_distance", "min_swarm_distance"):
        if not np.isfinite(summary[key]):
            summary[key] = None
    with open(osp.join(args.out, "result.json"), "w") as f:
        json.dump(summary, f, indent=2)
    print(json.dumps({k: summary[k] for k in
                      ("site", "result", "reason", "duration", "min_distance",
                       "min_swarm_distance")}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
