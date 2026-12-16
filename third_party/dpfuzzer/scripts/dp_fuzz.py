#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DPFuzzer main loop (Algorithm 1 + Algorithm 2).

    generation 1 : initial population, obstacles scattered around the
                   trajectory of the obstacle-free flight
    generation g : execute every scenario, detect misbehaviors, assess ERF,
                   then mutate the top-M seeds into the next population

Directory layout follows the released dataset::

    <out>/scenarios/<gen>/<idx>.json        generated scenario (with GRF/ORF)
    <out>/records/<gen>/<idx>/result.json   detection result + flight log
    <out>/misbehaviour/<gen>/<type>/<idx>.json
    <out>/summary.json

Each scenario runs in its own process because rospy allows one node per
process; ROS masters are isolated by port, so ``--jobs`` is safe.
"""

import argparse
import json
import os
import os.path as osp
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np

sys.path.insert(0, osp.dirname(osp.abspath(__file__)))

from dp_erf import ErfCalculator
from dp_generator import ScenarioGenerator
from dp_scenario import Scenario
from dp_sites import detect_site, get_site

HERE = osp.dirname(osp.abspath(__file__))
RUN_CASE = osp.join(HERE, "dp_run_case.py")
RUN_SWARM = osp.join(HERE, "dp_run_swarm.py")


def _case_command(planner, scenario_path, record_dir, args, site):
    if planner == "swarm":
        cmd = [sys.executable, RUN_SWARM]
    else:
        cmd = [sys.executable, RUN_CASE]
        if planner != "ego":
            cmd += ["--planner", planner]
    cmd += ["--scenario", scenario_path,
            "--out", record_dir,
            "--timeout", str(args.timeout),
            "--warmup", str(args.warmup)]
    if site:
        cmd += ["--site", site]
    if planner == "swarm":
        cmd += ["--drones", str(args.drones)]
    return cmd


def _clear_previous_summary(out_dir):
    path = osp.join(out_dir, "summary.json")
    if osp.exists(path):
        return
    with open(path, "w") as f:
        json.dump({}, f)


def _run_case(scenario_path, record_dir, args, site):
    cmd = _case_command(args.planner, scenario_path, record_dir, args, site)
    log = open(osp.join(record_dir, "case.log"), "w")
    env = os.environ.copy()
    env["PYTHONPATH"] = HERE + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    subprocess.call(cmd, stdout=log, stderr=subprocess.STDOUT, env=env)
    log.close()
    info = {"result": "error", "duration": 0.0, "min_distance": float("inf")}
    res_path = osp.join(record_dir, "result.json")
    if osp.exists(res_path):
        with open(res_path) as f:
            info = json.load(f)
    traj = np.zeros((0, 10))
    traj_path = osp.join(record_dir, "trajectory.npz")
    if osp.exists(traj_path):
        traj = np.load(traj_path)["trajectory"]
    return info, traj


def _load_population(directory, size):
    import glob
    files = sorted(glob.glob(osp.join(directory, "*.json")),
                   key=lambda f: int(osp.basename(f).split(".")[0]))
    if not files:
        raise ValueError("no scenarios found in %s" % directory)
    population = [Scenario.from_json(f) for f in files[:size]]
    while len(population) < size:
        population.append(Scenario.from_json(files[len(population) % len(files)]))
    return population


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--init-from", default=None,
                        help="directory with the initial population (RQ2 scenarios)")
    ap.add_argument("--replay-from", default=None,
                    help="RQ2 scenarios directory; replay every generation without mutation")
    ap.add_argument("--ref", required=True,
                    help="scenario json providing the immutable boundaries")
    ap.add_argument("--out", default="results/run1")
    ap.add_argument("--planner", choices=("ego", "swarm", "fuel"), default="ego")
    ap.add_argument("--drones", type=int, default=3, help="swarm size")
    ap.add_argument("--site", default=None, help="S1..S4 (default: auto detect)")
    ap.add_argument("--generations", type=int, default=16)
    ap.add_argument("--population", type=int, default=16)
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--mutated", type=int, default=3)
    ap.add_argument("--obstacles", type=int, default=5)
    ap.add_argument("--timeout", type=float, default=25.0)
    ap.add_argument("--warmup", type=float, default=4.0)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--clusters", type=int, default=2, help="k of GRF clustering")
    args = ap.parse_args()
    if args.init_from and args.replay_from:
        ap.error("--init-from and --replay-from are mutually exclusive")

    base = Scenario.from_json(args.ref)
    base.obstacles = []
    site, init, goal = get_site(base, args.site)
    if site is None and args.site is None:
        site = detect_site(base)
    os.makedirs(args.out, exist_ok=True)
    _clear_previous_summary(args.out)

    clear_points = []
    if args.planner == "swarm":
        from dp_sites import swarm_formation
        for d in swarm_formation(site, n=args.drones):
            clear_points += [d["init"], d["goal"]]
    else:
        if init is not None:
            clear_points.append(init)
        if goal is not None and args.planner == "ego":
            clear_points.append(goal)

    gen = ScenarioGenerator(population=args.population, seeds=args.seeds,
                            mutated=args.mutated, obstacles=args.obstacles,
                            clear_points=clear_points)
    erf = ErfCalculator(clusters=args.clusters)

    # ---- the obstacle-free flight drives the initial obstacle placement
    empty_dir = osp.join(args.out, "records", "0", "0")
    os.makedirs(empty_dir, exist_ok=True)
    empty_path = osp.join(args.out, "scenarios", "0", "0.json")
    os.makedirs(osp.dirname(empty_path), exist_ok=True)
    base.to_json(empty_path)
    print("[gen 0] obstacle-free flight ...")
    info, free_traj = _run_case(empty_path, empty_dir, args, site)
    print("        -> %s in %.1fs" % (info["result"], info.get("duration", 0.0)))

    if args.replay_from:
        population = _load_population(osp.join(args.replay_from, "1"), args.population)
        print("[replay] loaded %d scenarios from generation 1" % len(population))
    elif args.init_from:
        # Use the authors' own initial population (RQ2 released scenarios).
        # The paper initializes every compared algorithm with the same scenario
        # pool, so replaying that pool is more faithful than re-deriving the
        # sampling distribution.
        population = _load_population(args.init_from, args.population)
        print("[init] loaded %d scenarios from %s" % (len(population), args.init_from))
    else:
        population = gen.initial_population(base, free_traj)
    summary = {"site": site, "init": init, "goal": goal,
               "config": vars(args), "generations": []}

    for g in range(1, args.generations + 1):
        scen_dir = osp.join(args.out, "scenarios", str(g))
        rec_dir = osp.join(args.out, "records", str(g))
        os.makedirs(scen_dir, exist_ok=True)
        os.makedirs(rec_dir, exist_ok=True)

        paths = []
        for i, s in enumerate(population):
            p = osp.join(scen_dir, "%d.json" % i)
            s.to_json(p)
            paths.append(p)

        print("[gen %d] executing %d scenarios ..." % (g, len(paths)))

        def work(item):
            idx, path = item
            d = osp.join(rec_dir, str(idx))
            os.makedirs(d, exist_ok=True)
            return idx, _run_case(path, d, args, site)

        with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
            results = list(pool.map(work, list(enumerate(paths))))

        # ---- ERF over the whole generation (normalization is per round)
        records = [{"scenario": population[i], "trajectory": traj}
                   for i, (info, traj) in results]
        erfs = erf.evaluate(records)

        n_critical = 0
        kinds = {}
        for (i, (info, traj)), (grf, orfs) in zip(results, erfs):
            s = population[i]
            s.grf = grf
            s.orfs = orfs
            s.to_json(paths[i], with_erf=True)

            kind = info.get("result", "error")
            kinds[kind] = kinds.get(kind, 0) + 1
            if kind in ("collision", "immobility", "timeout"):
                n_critical += 1
                dst = osp.join(args.out, "misbehaviour", str(g), kind, "%d.json" % i)
                os.makedirs(osp.dirname(dst), exist_ok=True)
                s.to_json(dst, with_erf=True)

        summary["generations"].append({
            "generation": g,
            "critical": n_critical,
            "results": kinds,
            "mean_grf": float(np.mean([e[0] for e in erfs])) if erfs else 0.0,
            "max_grf": float(np.max([e[0] for e in erfs])) if erfs else 0.0,
        })
        with open(osp.join(args.out, "summary.json"), "w") as f:
            json.dump(summary, f, indent=2)
        print("        %d critical | %s | GRF mean %.3f max %.3f" % (
            n_critical, kinds,
            summary["generations"][-1]["mean_grf"],
            summary["generations"][-1]["max_grf"]))

        if g < args.generations:
            if args.replay_from:
                population = _load_population(osp.join(args.replay_from, str(g + 1)),
                                              args.population)
            else:
                population = gen.mutate(population)

    print("done -> %s" % osp.abspath(args.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
