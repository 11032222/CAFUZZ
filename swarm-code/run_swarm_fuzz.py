#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用真实 EGO-Swarm（3 机）跑 CAFUZZ 集群迭代；结果保存到 ../result-swarm/。

  python3 run_swarm_fuzz.py --map map2_walls_s3 --calibrate 10
  python3 run_swarm_fuzz.py --map map2_walls_s3 --seed 0 --backtrack 2
"""
import argparse
import time

import resultio
import swarm_fuzz
from mapio import load_map
from swarm_adapter import SwarmPlanner

CALIB_TIMEOUT = 120.0
DEFAULT_TIMEOUT = 120.0


def calibrate(map_id, runs, cloud, clearance):
    mp = load_map(map_id)
    planner = SwarmPlanner(cloud=cloud, timeout=CALIB_TIMEOUT, clearance=clearance)
    session = time.strftime("%H%M%S")
    durs, fails, minswarm = [], [], []
    for i in range(runs):
        t0 = time.time()
        planner.plan(mp, tag="%s_calib_%02d" % (session, i + 1))
        r = planner.last_result or {}
        st = planner.last_status
        dur = r.get("duration")
        print("[calib] %d/%d %s kind=%s dur=%.1f min_dist=%s min_swarm=%s (%.1fs)"
              % (i + 1, runs, st, r.get("oracle_kind"), dur or 0.0,
                 r.get("min_distance"), r.get("min_swarm_distance"),
                 time.time() - t0))
        if st == "reached" and dur:
            durs.append(float(dur))
            if r.get("min_swarm_distance") is not None:
                minswarm.append(float(r["min_swarm_distance"]))
        else:
            fails.append(st)
        if i == 0:
            print("[calib] drones:", r.get("drones"))
    mean = sum(durs) / len(durs) if durs else None
    out = {"created_at": time.strftime("%Y-%m-%d %H:%M:%S"), "map": map_id,
           "swarm_size": len(mp.drones),
           "runs": runs, "reached": len(durs), "durations": durs,
           "fails": fails, "mean": mean,
           "min_swarm_distance": min(minswarm) if minswarm else None,
           "timeout": 2.0 * mean if mean else None}
    path = resultio.save_baseline(map_id, out)
    resultio.save_run("swarm_calib", map_id, out)
    print("[calib] reached %d/%d mean=%s timeout=%s -> %s"
          % (len(durs), runs, "n/a" if mean is None else "%.1fs" % mean,
             "n/a" if mean is None else "%.1fs" % (2 * mean), path))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="map2_walls_s3")
    ap.add_argument("--calibrate", type=int, default=0)
    ap.add_argument("--iters", type=int, default=30)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--l0", type=float, default=2.0)
    ap.add_argument("--beta", type=float, default=0.85)
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--max-obstacles", type=int, default=None)
    ap.add_argument("--stag-rounds", type=int, default=3)
    ap.add_argument("--stag-eps", type=float, default=0.05)
    ap.add_argument("--baseline-retries", type=int, default=2)
    ap.add_argument("--timeout", type=float, default=0.0)
    ap.add_argument("--cloud", default=None)
    ap.add_argument("--clearance", type=float, default=0.30,
                    help="机间碰撞阈值（两机中心距，m）")
    ap.add_argument("--pos-policy", choices=["metric", "random"], default="metric")
    ap.add_argument("--len-policy", choices=["metric", "fixed"], default="metric")
    ap.add_argument("--l-fix", type=float, default=1.0)
    ap.add_argument("--fallback-candidates", type=int, default=0)
    ap.add_argument("--backtrack", type=int, default=2,
                    help="A~ 回退次数上限（默认 2）")
    args = ap.parse_args()

    if args.calibrate > 0:
        calibrate(args.map, args.calibrate, args.cloud, args.clearance)
        return

    calib = resultio.load_baseline(args.map)
    timeout = args.timeout or (calib or {}).get("timeout") or DEFAULT_TIMEOUT
    if calib and calib.get("mean"):
        print("[swarm] 标定: reached %s/%s mean=%.1fs -> timeout=%.1fs"
              % (calib.get("reached"), calib.get("runs"), calib["mean"], timeout))
    else:
        print("[swarm] 未找到标定，使用 timeout=%.1fs" % timeout)

    planner = SwarmPlanner(cloud=args.cloud, timeout=timeout,
                           clearance=args.clearance)
    b = swarm_fuzz.run_map(args.map, iters=args.iters, seed=args.seed,
                           l0=args.l0, beta=args.beta, n=args.n, planner=planner,
                           max_obstacles=args.max_obstacles,
                           stag_rounds=args.stag_rounds, stag_eps=args.stag_eps,
                           baseline_retries=args.baseline_retries,
                           pos_policy=args.pos_policy, len_policy=args.len_policy,
                           l_fix=args.l_fix,
                           fallback_candidates=args.fallback_candidates,
                           backtrack=args.backtrack)
    b["baseline_calib"] = calib
    if b.get("error"):
        print("[swarm] error:", b["error"])
    for it in b["iterations"]:
        w = it.get("insert_after")
        print("[swarm] k=%s status=%s planner=%s kind=%s obs=%d min_L=%s sel=%s(d%s) insert=%s"
              % (it["k"], it["status"], it.get("planner_status"),
                 it.get("oracle_kind"), it.get("n_obs"), it.get("min_L"),
                 it.get("info", {}).get("selected_t"),
                 it.get("info", {}).get("selected_drone"),
                 bool(w)))
        if w:
            print("[swarm]   wall L=%.2f at (%.2f,%.2f) angle=%.2f drone=%s rank=%s"
                  % (w["L"], w["cx"], w["cy"], w["angle"],
                     w.get("drone"), w.get("rank")))
    print("[swarm] stop=%s at k=%s" % (b.get("stop_reason"), b.get("stop_k")))

    seed_info = {"seed": args.seed, "l0": args.l0, "beta": args.beta, "n": args.n,
                 "timeout": timeout, "stag_rounds": args.stag_rounds,
                 "stag_eps": args.stag_eps, "max_obstacles": args.max_obstacles,
                 "pos_policy": args.pos_policy, "len_policy": args.len_policy,
                 "l_fix": args.l_fix,
                 "fallback_candidates": args.fallback_candidates,
                 "backtrack": args.backtrack,
                 "swarm_size": 3, "clearance": args.clearance,
                 "d_sep": 1.0, "need_swarm": 1.0,
                 "baseline_mean": (calib or {}).get("mean")}
    rid = resultio.save_run("swarm_fuzz", args.map, b, seed=seed_info)
    print("[swarm] -> result-swarm/%s.json" % rid)


if __name__ == "__main__":
    main()
