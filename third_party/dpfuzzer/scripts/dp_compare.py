#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Compare a finished run with DPFuzzer's Table II and the released RQ2 data."""

import argparse
import collections
import glob
import json
import os.path as osp

REF = osp.join(osp.dirname(osp.abspath(__file__)), "..", "..", "..", "..",
               "Documents/Trae-CN/default/dpfuzzer_runs/paper_reference.json")
RQ2 = "/home/b110322/dpfuzzer_repo/RQ2/data/Ours"
PLANNERS = {"ego": "Ego-Planner", "swarm": "Ego-Planner-Swarm", "fuel": "fuel"}


def rq2_stats(planner, runs=("1", "2")):
    out = {}
    for r in runs:
        files = glob.glob(osp.join(RQ2, PLANNERS[planner], "S1", r,
                                   "misbehaviour", "*", "*", "*.json"))
        kinds = collections.Counter(f.split("/")[-2] for f in files)
        generations = collections.Counter(int(f.split("/")[-3]) for f in files)
        out[r] = {"critical": len(files), "types": dict(kinds),
                  "per_generation": [generations[g] for g in range(1, 16)]}
    return out


def replay_stats(run, summary):
    replay = summary.get("config", {}).get("replay_from")
    if not replay:
        return None
    run_root = osp.dirname(osp.abspath(replay))
    expected = {}
    pattern = osp.join(run_root, "misbehaviour", "*", "*", "*.json")
    for f in glob.glob(pattern):
        expected[(int(f.split("/")[-3]), int(f.split("/")[-1][:-5]))] = f.split("/")[-2]

    critical_types = ("collision", "immobility", "timeout")
    counts = collections.Counter()
    for f in glob.glob(osp.join(run, "records", "*", "*", "result.json")):
        gen, idx = int(f.split("/")[-3]), int(f.split("/")[-2])
        if gen == 0:
            continue
        actual = json.load(open(f)).get("result", "error")
        reference = expected.get((gen, idx), "reached")
        a_crit, r_crit = actual in critical_types, reference in critical_types
        counts["cases"] += 1
        counts["binary_agreement"] += int(a_crit == r_crit)
        counts["exact_label_agreement"] += int(actual == reference)
        counts["tp"] += int(a_crit and r_crit)
        counts["fp"] += int(a_crit and not r_crit)
        counts["fn"] += int(not a_crit and r_crit)
        counts["tn"] += int(not a_crit and not r_crit)
        counts["critical_type_agreement"] += int(a_crit and r_crit and actual == reference)
    result = dict(counts)
    for key in ("binary_agreement", "exact_label_agreement"):
        result[key + "_rate"] = counts[key] / max(counts["cases"], 1)
    result["critical_type_agreement_rate"] = counts["critical_type_agreement"] / max(counts["tp"], 1)
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", help="run directory")
    ap.add_argument("--planner", choices=("ego", "swarm", "fuel"), required=True)
    ap.add_argument("--reference", default=REF)
    ap.add_argument("--json", default=None)
    args = ap.parse_args()

    summary = json.load(open(osp.join(args.run, "summary.json")))
    gens = summary["generations"]
    total = sum(sum(g["results"].values()) for g in gens)
    kinds = collections.Counter()
    for g in gens:
        kinds.update(g["results"])
    critical = sum(v for k, v in kinds.items()
                   if k in ("collision", "immobility", "timeout"))

    ref = json.load(open(args.reference))["S1"][args.planner]
    rq2 = rq2_stats(args.planner)
    replay = replay_stats(args.run, summary)

    print("run: %s   planner: %s" % (args.run, PLANNERS[args.planner]))
    print("generations: %d   test cases: %d" % (len(gens), total))
    print()
    print("%-22s %8s %8s" % ("", "critical", "rate"))
    print("%-22s %8d %7.1f%%" % ("this run", critical, 100.0 * critical / max(total, 1)))
    print("%-22s %8.1f %7.1f%%" % ("paper DPFuzzer (avg5)", ref["avg"], 100.0 * ref["rate"]))
    print("%-22s %8s" % ("paper runs R1..R5", str(ref["runs"])))
    print("%-22s %8.1f %7.1f%%" % ("paper D-GA (ablation)", ref["dga_avg"],
                                   100.0 * ref["dga_avg"] / 240))
    print("%-22s %8.1f %7.1f%%" % ("paper Rand", ref["rand_avg"],
                                   100.0 * ref["rand_avg"] / 240))
    print()
    print("misbehavior types (this run): %s" % dict(kinds))
    for r, s in rq2.items():
        print("RQ2 released run %s: %d critical %s" % (r, s["critical"], s["types"]))
    print()
    print("per-generation critical: %s" % [g["critical"] for g in gens])
    print("RQ2 run1 per-generation: %s" % rq2["1"]["per_generation"])
    print("GRF mean by generation:  %s" % [round(g["mean_grf"], 2) for g in gens])
    if replay:
        print("replay binary agreement: %d/%d (%.1f%%)" % (
            replay["binary_agreement"], replay["cases"],
            100.0 * replay["binary_agreement_rate"]))
        print("replay TP/FP/FN/TN: %(tp)d/%(fp)d/%(fn)d/%(tn)d" % replay)
        print("replay exact labels:   %d/%d" % (
            replay["exact_label_agreement"], replay["cases"]))

    if args.json:
        report = {"planner": args.planner, "cases": total, "critical": critical,
                  "rate": critical / max(total, 1), "types": dict(kinds),
                  "paper": ref, "rq2": rq2, "replay": replay,
                  "per_generation": [g["critical"] for g in gens],
                  "grf": [g["mean_grf"] for g in gens]}
        with open(args.json, "w") as f:
            json.dump(report, f, indent=2)
        print("report -> %s" % args.json)


if __name__ == "__main__":
    main()
