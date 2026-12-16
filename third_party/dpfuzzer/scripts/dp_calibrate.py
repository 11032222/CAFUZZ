#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Replay released RQ2 scenarios and compare with their labels.

This is the executor calibration: the released dataset tells us which scenarios
were critical for the original authors, so a faithful executor must reproduce
that split before we compare whole fuzzing runs with Table II.
"""

import glob
import json
import os
import os.path as osp
import subprocess
import sys

HERE = osp.dirname(osp.abspath(__file__))
ROOT = "/home/b110322/dpfuzzer_repo/RQ2/data/Ours"


def labeled(planner, site="S1", run="1"):
    crit = {}
    for f in glob.glob(osp.join(ROOT, planner, site, run, "misbehaviour", "*", "*", "*.json")):
        gen = int(f.split("/")[-3])
        kind = f.split("/")[-2]
        idx = int(f.split("/")[-1].replace(".json", ""))
        crit[(gen, idx)] = kind
    return crit


def main():
    planner = sys.argv[1] if len(sys.argv) > 1 else "Ego-Planner"
    n_crit = int(sys.argv[2]) if len(sys.argv) > 2 else 4
    n_ok = int(sys.argv[3]) if len(sys.argv) > 3 else 4
    out = sys.argv[4] if len(sys.argv) > 4 else "/tmp/dp_calib"
    cli = {"Ego-Planner": "ego", "Ego-Planner-Swarm": "swarm", "fuel": "fuel"}[planner]
    timeout = {"ego": 25, "swarm": 30, "fuel": 60}[cli]

    crit = labeled(planner)
    keys = sorted(crit)
    step = max(1, len(keys) // n_crit)
    cases = [(g, i, crit[(g, i)]) for g, i in keys[::step][:n_crit]]

    ok = []
    for f in sorted(glob.glob(osp.join(ROOT, planner, "S1", "1", "scenarios", "*", "*.json"))):
        gen = int(f.split("/")[-2])
        idx = int(f.split("/")[-1].replace(".json", ""))
        if (gen, idx) not in crit and gen > 0:
            ok.append((gen, idx))
    step = max(1, len(ok) // n_ok)
    cases += [(g, i, "reached") for g, i in ok[::step][:n_ok]]

    print("planner=%s  cases=%d" % (planner, len(cases)))
    agree = 0
    for gen, idx, expect in cases:
        src = osp.join(ROOT, planner, "S1", "1", "scenarios", str(gen), "%d.json" % idx)
        dst = osp.join(out, "%d_%d" % (gen, idx))
        os.makedirs(dst, exist_ok=True)
        cmd = [sys.executable, osp.join(HERE, "dp_run_case.py"), "--planner", cli,
               "--scenario", src, "--out", dst, "--timeout", str(timeout)]
        env = os.environ.copy()
        env["PYTHONPATH"] = HERE + os.pathsep + env.get("PYTHONPATH", "")
        subprocess.call(cmd, stdout=open(osp.join(dst, "case.log"), "w"),
                        stderr=subprocess.STDOUT, env=env)
        got = "error"
        try:
            got = json.load(open(osp.join(dst, "result.json")))["result"]
        except Exception:
            pass
        same = (got == expect) or (expect != "reached" and got in
                                   ("collision", "immobility", "timeout"))
        agree += int(same)
        print("gen %-3d idx %-3d expected %-11s got %-11s %s" % (
            gen, idx, expect, got, "OK" if same else "DIFF"))
    print("agreement: %d/%d (critical vs non-critical)" % (agree, len(cases)))


if __name__ == "__main__":
    main()
