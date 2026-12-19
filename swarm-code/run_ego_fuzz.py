#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用真实 EGO 跑 CAFUZZ 迭代；结果统一保存到 ../result/。

流程：
  1) 标定：`--calibrate 10` 跑 10 次清洁地图，取平均完成时间 T̄，超时 = 2·T̄；
     标定写 result/baseline_<map>.json，并作为一条历史记录。
  2) campaign：python3 run_ego_fuzz.py --map map2_walls
     出现即判定：任一轮重规划失败即确认为检出（v1.1 起取消同图重放复核）。
"""
import argparse
import time

import fuzz
import resultio
from ego_adapter import EgoPlanner
from mapio import load_map

CALIB_TIMEOUT = 90.0       # 标定时给足时间，避免把“慢”误记为失败


def calibrate(map_id, runs, cloud):
    """跑 N 次清洁地图，统计平均完成时间；返回并落盘标定结果。"""
    mp = load_map(map_id)
    planner = EgoPlanner(cloud=cloud, timeout=CALIB_TIMEOUT)
    session = time.strftime("%H%M%S")
    durs, fails = [], []
    for i in range(runs):
        t0 = time.time()
        planner.plan(mp, tag="%s_calib_%02d" % (session, i + 1))
        r = planner.last_result or {}
        st = planner.last_status
        dur = r.get("duration")
        print("[calib] %d/%d %s dur=%.1f min_distance=%.3f (%.1fs)"
              % (i + 1, runs, st, dur or 0.0, r.get("min_distance") or 0.0,
                 time.time() - t0))
        if st == "reached" and dur:
            durs.append(float(dur))
        else:
            fails.append(st)
    mean = sum(durs) / len(durs) if durs else None
    out = {"created_at": time.strftime("%Y-%m-%d %H:%M:%S"), "map": map_id,
           "runs": runs, "reached": len(durs), "durations": durs,
           "fails": fails, "mean": mean, "timeout": 2.0 * mean if mean else None}
    path = resultio.save_baseline(map_id, out)
    resultio.save_run("ego_calib", map_id, out)
    print("[calib] reached %d/%d mean=%s timeout=%s -> %s"
          % (len(durs), runs, "n/a" if mean is None else "%.1fs" % mean,
             "n/a" if mean is None else "%.1fs" % (2 * mean), path))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="map2_walls")
    ap.add_argument("--calibrate", type=int, default=0,
                    help="先跑 N 次清洁地图，记录平均完成时间并令超时=2×均值，然后退出")
    ap.add_argument("--iters", type=int, default=30, help="轮次安全上限，不是研究判据")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--l0", type=float, default=2.0)
    ap.add_argument("--beta", type=float, default=0.85)
    ap.add_argument("--n", type=int, default=30,
                    help="修正项窗口（帧数，30 Hz 下 30 帧 ≈ 1.0 s）")
    ap.add_argument("--max-obstacles", type=int, default=None,
                    help="障碍总数预算；默认不设，只靠 oracle 和 L* 停滞停止")
    ap.add_argument("--stag-rounds", type=int, default=3,
                    help="min L* 连续多少轮不降判收敛")
    ap.add_argument("--stag-eps", type=float, default=0.05,
                    help="min L* 下降小于该值视为未下降")
    ap.add_argument("--baseline-retries", type=int, default=2,
                    help="清洁地图 episode 失败时重试次数（保证 campaign 有有效基线）")
    ap.add_argument("--timeout", type=float, default=0.0,
                    help="episode 判定超时；0 = 用标定值的 2×，没有标定则 40 s")
    ap.add_argument("--cloud", default=None, help="点云地图才需要（如 map3_maze）")
    ap.add_argument("--pos-policy", choices=["metric", "random"], default="metric",
                    help="选点策略：metric=L_easy 最小/局部极小；random=弧长均匀")
    ap.add_argument("--len-policy", choices=["metric", "fixed"], default="metric",
                    help="墙长策略：metric=beta*L_easy；fixed=l_fix")
    ap.add_argument("--l-fix", type=float, default=1.0, help="len-policy=fixed 时的墙长")
    ap.add_argument("--fallback-candidates", type=int, default=0,
                    help="最窄候选插不进去时，依次尝试次优候选的个数（0=关闭）")
    ap.add_argument("--backtrack", type=int, default=0,
                    help="无候选时撤销上一面墙并改插次优候选的次数上限（0=关闭）")
    args = ap.parse_args()

    if args.calibrate > 0:
        calibrate(args.map, args.calibrate, args.cloud)
        return

    calib = resultio.load_baseline(args.map)
    timeout = args.timeout or (calib or {}).get("timeout") or 40.0
    if calib and calib.get("mean"):
        print("[fuzz] 标定: reached %s/%s mean=%.1fs -> timeout=%.1fs"
              % (calib.get("reached"), calib.get("runs"), calib["mean"], timeout))
    else:
        print("[fuzz] 未找到标定，使用 timeout=%.1fs" % timeout)

    planner = EgoPlanner(cloud=args.cloud, timeout=timeout)
    b = fuzz.run_map(args.map, iters=args.iters, seed=args.seed,
                     l0=args.l0, beta=args.beta, n=args.n, planner=planner,
                     max_obstacles=args.max_obstacles,
                     stag_rounds=args.stag_rounds, stag_eps=args.stag_eps,
                     baseline_retries=args.baseline_retries,
                     pos_policy=args.pos_policy, len_policy=args.len_policy,
                     l_fix=args.l_fix, fallback_candidates=args.fallback_candidates,
                     backtrack=args.backtrack)
    b["baseline_calib"] = calib
    if b.get("error"):
        print("[fuzz] error:", b["error"])
    if b.get("stop_reason") == "baseline_failed":
        print("[fuzz] baseline:", b.get("baseline_attempts"))
    for it in b["iterations"]:
        w = it["insert_after"]
        print("[fuzz] k=%d status=%s planner=%s obs=%d series=%d min_L=%s stag=%s sel=%s insert=%s"
              % (it["k"], it["status"], it.get("planner_status"), it["n_obs"],
                 len(it["series"]), it.get("min_L"), it.get("stag"),
                 it["info"].get("selected_t"), bool(w)))
        if w:
            print("[fuzz]   wall L=%.2f at (%.2f,%.2f) angle=%.2f%s"
                  % (w["L"], w["cx"], w["cy"], w["angle"],
                     "" if not w.get("rank") else " 回退#%d" % w["rank"]))
    print("[fuzz] stop=%s at k=%s" % (b.get("stop_reason"), b.get("stop_k")))

    seed_info = {"seed": args.seed, "l0": args.l0, "beta": args.beta, "n": args.n,
                 "timeout": timeout, "stag_rounds": args.stag_rounds,
                 "stag_eps": args.stag_eps,
                 "max_obstacles": args.max_obstacles,
                 "pos_policy": args.pos_policy, "len_policy": args.len_policy,
                 "l_fix": args.l_fix,
                 "fallback_candidates": args.fallback_candidates,
                 "backtrack": args.backtrack,
                 "baseline_mean": (calib or {}).get("mean")}
    rid = resultio.save_run("ego_fuzz", args.map, b, seed=seed_info)
    print("[fuzz] -> result/%s.json" % rid)


if __name__ == "__main__":
    main()
