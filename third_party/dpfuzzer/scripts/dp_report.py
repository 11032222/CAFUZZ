#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Summarize a DPFuzzer run: GRF curve, critical rate and vulnerability types."""

import argparse
import collections
import json
import os.path as osp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", help="run directory produced by dp_fuzz.py")
    ap.add_argument("--json", default=None, help="also dump the report as json")
    args = ap.parse_args()

    with open(osp.join(args.out, "summary.json")) as f:
        summary = json.load(f)

    gens = summary.get("generations", [])
    total = sum(sum(g["results"].values()) for g in gens)
    kinds = collections.Counter()
    for g in gens:
        for k, v in g["results"].items():
            kinds[k] += v
    critical = sum(v for k, v in kinds.items() if k in ("collision", "immobility", "timeout"))

    print("site: %s   generations: %d   scenarios: %d" % (
        summary.get("site"), len(gens), total))
    print()
    print("%-4s %-9s %s" % ("gen", "critical", "GRF mean / max"))
    for g in gens:
        print("%-4d %-9s %.3f / %.3f" % (
            g["generation"], "%d/%d" % (g["critical"], sum(g["results"].values())),
            g["mean_grf"], g["max_grf"]))

    print()
    print("vulnerability types:")
    for k, v in kinds.most_common():
        print("  %-11s %4d  %5.1f%%" % (k, v, 100.0 * v / max(total, 1)))
    print()
    print("critical rate: %.1f%% (%d/%d)" % (100.0 * critical / max(total, 1), critical, total))

    if args.json:
        report = {
            "site": summary.get("site"),
            "scenarios": total,
            "critical": critical,
            "critical_rate": critical / max(total, 1),
            "types": dict(kinds),
            "generations": gens,
        }
        with open(args.json, "w") as f:
            json.dump(report, f, indent=2)
        print("report -> %s" % args.json)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
