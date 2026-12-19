#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""构建控制台的三张示例地图（ControlPannel/data/demo.json + map*.json）。

测试结果不再写这里：结果统一保存在 ../result/，前端运行时 fetch 读取。
用法：
  python3 run_demo.py            # 复用已有地图数据（秒级）
  python3 run_demo.py --rebuild  # 重跑三张地图的 stub fuzz
"""
import argparse
import json
import os
import time

import fuzz
from mapio import list_maps

HERE = os.path.dirname(os.path.abspath(__file__))


def _console_dir():
    """控制台目录：优先 ControlPannel（改名后），兼容旧的 控制台。"""
    for name in ("ControlPannel", "控制台"):
        path = os.path.abspath(os.path.join(HERE, "..", name))
        if os.path.isdir(path):
            return path
    return os.path.abspath(os.path.join(HERE, "..", "ControlPannel"))


OUT_DIR = os.path.join(_console_dir(), "data")


def _map_bundle(m, beta, iters, seed, rebuild):
    path = os.path.join(OUT_DIR, m["id"] + ".json")
    if not rebuild and os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            b = json.load(f)
        if b.get("iterations"):
            return b
    b = fuzz.run_map(m["id"], iters=iters, seed=seed, beta=beta)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(b, f, ensure_ascii=False, separators=(",", ":"))
    return b


def build(beta=0.85, iters=4, seed=7, rebuild=False):
    os.makedirs(OUT_DIR, exist_ok=True)
    items = []
    for m in list_maps():
        b = _map_bundle(m, beta, iters, seed, rebuild)
        items.append({"id": m["id"], "name": m["name"], "desc": m["desc"],
                      "file": m["id"] + ".json"})
        stats = " | ".join(f"k{it['k']}:{it['status']}"
                           f"{'' if it['info'].get('selected_t') is None else '@%.1fs' % it['info']['selected_t']}"
                           for it in b["iterations"])
        print(f"[demo] {m['id']:12s} {stats}")
    manifest = {"built_at": time.strftime("%Y-%m-%d %H:%M:%S"), "items": items}
    with open(os.path.join(OUT_DIR, "demo.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, ensure_ascii=False)
    print("[demo] %d 张示例地图 -> %s" % (len(items), os.path.join(OUT_DIR, "demo.json")))
    return items


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--beta", type=float, default=0.85,
                    help="插入长度比例（1.0 = 恰好临界，演示用 0.85 留一点余量）")
    ap.add_argument("--iters", type=int, default=4)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--rebuild", action="store_true", help="重跑三张地图的 stub fuzz")
    args = ap.parse_args()
    build(args.beta, args.iters, args.seed, args.rebuild)


if __name__ == "__main__":
    main()
