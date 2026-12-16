#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Run a single scenario end-to-end and store the flight log.

Example:
    source /opt/ros/noetic/setup.bash
    source ~/ego-planner/devel/setup.bash
    source ~/dpfuzzer_ws/devel/setup.bash
    python3 dp_run_case.py --scenario cx.json --out results/run1
"""

import argparse
import json
import os
import os.path as osp
import sys

import numpy as np

sys.path.insert(0, osp.dirname(osp.abspath(__file__)))

from dp_executor import EgoPlannerExecutor
from dp_scenario import Scenario
from dp_sites import detect_site, get_site


def main():
    os.environ.setdefault("ROS_HOME", "/tmp/dpfuzzer_ros_home")
    os.makedirs(os.environ["ROS_HOME"], exist_ok=True)
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", required=True, help="scenario json")
    ap.add_argument("--planner", choices=("ego", "swarm", "fuel"), default="ego")
    ap.add_argument("--out", default="results", help="output directory")
    ap.add_argument("--timeout", type=float, default=25.0, help="timeout oracle (s)")
    ap.add_argument("--site", default=None,
                    help="basic scenario S1..S4 (default: detect from boundaries)")
    ap.add_argument("--goal", type=float, nargs=3, default=None)
    ap.add_argument("--init", type=float, nargs=3, default=None)
    ap.add_argument("--map-size", type=float, nargs=3, default=None,
                    help="map dimensions (default: ego 40 24 2, fuel 40 24 3)")
    ap.add_argument("--warmup", type=float, default=4.0,
                    help="seconds the depth camera builds the map before takeoff")
    ap.add_argument("--odom-topic", default="visual_slam/odom0")
    ap.add_argument("--launch-pkg", default="dpfuzzer")
    ap.add_argument("--launch-file", default="run_in_sim.launch")
    args = ap.parse_args()

    scenario = Scenario.from_json(args.scenario)
    os.makedirs(args.out, exist_ok=True)

    if args.planner == "swarm":
        cmd = [sys.executable,
               osp.join(osp.dirname(osp.abspath(__file__)), "dp_run_swarm.py"),
               "--scenario", args.scenario, "--out", args.out,
               "--timeout", str(args.timeout), "--warmup", str(args.warmup)]
        if args.site:
            cmd += ["--site", args.site]
        if args.map_size:
            cmd += ["--map-size"] + [str(v) for v in args.map_size]
        os.execv(sys.executable, cmd)

    site, site_init, site_goal = get_site(scenario, args.site)
    init = tuple(args.init) if args.init else site_init
    goal = tuple(args.goal) if args.goal else site_goal

    if args.planner == "fuel":
        from dp_fuel_executor import FuelExecutor
        if init is None:
            ap.error("cannot infer the initial position, pass --site S1..S4 or --init")
        executor = FuelExecutor(
            scenario,
            init=init,
            timeout=args.timeout,
            map_size=args.map_size or (40.0, 24.0, 3.0),
            log_dir=osp.join(args.out, "logs"),
            warmup=args.warmup,
        )
    else:
        if init is None or goal is None:
            ap.error("cannot infer the basic scenario, pass --site S1..S4 or --init/--goal")
        executor = EgoPlannerExecutor(
            scenario,
            goal=goal,
            init=init,
            timeout=args.timeout,
            map_size=args.map_size or (40.0, 24.0, 2.0),
            launch_pkg=args.launch_pkg,
            launch_file=args.launch_file,
            odom_topic=args.odom_topic,
            log_dir=osp.join(args.out, "logs"),
            warmup=args.warmup,
        )
    result = executor.run()

    np.savez_compressed(osp.join(args.out, "trajectory.npz"),
                        trajectory=result["trajectory"])
    summary = {
        "scenario": osp.abspath(args.scenario),
        "site": site,
        "result": result["result"],
        "reason": result["reason"],
        "duration": result["duration"],
        "min_distance": result["min_distance"],
        "samples": int(len(result["trajectory"])),
        "goal": list(result["goal"]) if result.get("goal") is not None else None,
        "init": list(result["init"]),
    }
    with open(osp.join(args.out, "result.json"), "w") as f:
        json.dump(summary, f, indent=2)
    scenario.to_json(osp.join(args.out, "scenario.json"))

    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
