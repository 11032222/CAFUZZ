#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""测试结果的保存与索引。

目录约定：
  result/<id>.json            每次运行的完整结果（前端按需 fetch）
  result/seed/<id>.json       该次运行的随机种子与参数
  result/baseline_<map>.json  campaign 使用的标定（不进入索引）
  result/index.json           前端读取的清单（每次保存后重建）
"""
import glob
import json
import os
import time

from feasibility import bottleneck_clearance
from mapio import Map

HERE = os.path.dirname(os.path.abspath(__file__))
RESULT_DIR = os.path.abspath(os.path.join(HERE, "..", "result-swarm"))
SEED_DIR = os.path.join(RESULT_DIR, "seed")
INDEX = os.path.join(RESULT_DIR, "index.json")

STATUS = {"reached": "到达", "failed": "失败", "flaky": "抖动", "stuck": "卡死",
          "blocked": "不可行", "no_candidate": "无候选", "timeout": "超时"}
STOP = {"oracle": "触发oracle", "converged": "L*停滞", "no_candidate": "无候选",
        "budget": "障碍预算", "max_iters": "轮次上限", "stuck": "规划失败",
        "blocked": "不可行", "baseline_failed": "基线失败"}


def ensure_dirs():
    os.makedirs(SEED_DIR, exist_ok=True)


def _fit_dt(traj, duration, dt=0.05):
    """控制台按 DT=0.05 索引；早期 EGO bundle 是 odom 原始频率，这里按 duration 重采样。"""
    n = len(traj)
    if n < 2 or not duration:
        return traj
    target = int(round(duration / dt)) + 1
    if abs(target - n) <= 2:
        return traj
    out = []
    for k in range(target):
        pos = k * (n - 1) / float(target - 1)
        i = min(int(pos), n - 2)
        fr = pos - i
        out.append([round(traj[i][0] + (traj[i + 1][0] - traj[i][0]) * fr, 2),
                    round(traj[i][1] + (traj[i + 1][1] - traj[i][1]) * fr, 2)])
    return out


def _normalize(kind, map_id, rid, payload):
    """让结果文件可以被前端直接渲染（轨迹重采样、地图带 id/name/desc）。"""
    if kind != "ego_fuzz":
        return payload
    p = dict(payload)
    for it in p.get("iterations") or []:
        it["traj"] = _fit_dt(it.get("traj") or [], it.get("duration") or 0.0)
    mp = dict(p.get("map") or {})
    mp["id"] = rid
    mp["name"] = "EGO · " + mp.get("name", map_id)
    mp["desc"] = "真实 EGO episode：" + mp.get("desc", "")
    p["map"] = mp
    return p


def summary(kind, payload):
    if kind in ("ego_fuzz", "swarm_fuzz"):
        if kind == "swarm_fuzz":
            its = payload.get("iterations") or []
            text = " ".join("k%s:%s" % (it["k"], STATUS.get(it["status"], it["status"]))
                            for it in its)
            sr = payload.get("stop_reason")
            return "3机 " + text + ("" if not sr else " · " + STOP.get(sr, sr))
        its = payload.get("iterations") or []
        its = payload.get("iterations") or []
        text = " ".join("k%s:%s" % (it["k"], STATUS.get(it["status"], it["status"]))
                        for it in its)
        n = (payload.get("params") or {}).get("n")
        if n is not None:
            text += " · n=%s" % n
        sr = payload.get("stop_reason")
        return text + ("" if not sr else " · " + STOP.get(sr, sr))
    if kind == "ego_baseline":
        runs = payload.get("runs") or []
        durs = [r.get("duration") for r in runs if r.get("duration")]
        text = "%s/%d 到达" % (payload.get("reached", 0), len(runs))
        return text + ("" if not durs else " · %.1f-%.1fs" % (min(durs), max(durs)))
    if kind == "ego_calib":
        m, t = payload.get("mean"), payload.get("timeout")
        text = "到达 %s/%s" % (payload.get("reached"), payload.get("runs"))
        return text + ("" if not m else " · 均值 %.1fs · 超时 %.1fs" % (m, t))
    return ""


def _loadable(kind, payload):
    if kind not in ("ego_fuzz", "swarm_fuzz"):
        return False
    if payload.get("stop_reason") == "baseline_failed":
        return False
    return bool(payload.get("iterations"))


def outcome(kind, payload):
    """campaign 级结果标签，供前端历史列表显示徽标。

    非 ego_fuzz 返回 None；ego_fuzz 直接用 stop_reason，前端再映射成中文+颜色。
    """
    if kind not in ("ego_fuzz", "swarm_fuzz"):
        return None
    return payload.get("stop_reason")


BASE_MARGIN = 0.10      # 判定"收窄"所需的最小间隙下降（米）
_BASE_CLEAR = {}        # 原始地图瓶颈缓存，避免每次重建索引都跑 Dijkstra


def _base_clearance(mp_raw):
    """原始地图（未插墙）的瓶颈间隙；缓存按地图内容特征。"""
    if not mp_raw or mp_raw.get("grid"):
        return None
    obs = mp_raw.get("obstacles") or []
    if not obs:
        return None
    key = (mp_raw.get("name"), len(obs), tuple(mp_raw.get("bounds") or ()),
           round(sum(o["cx"] + o["cy"] + o["hl"] for o in obs), 2))
    if key in _BASE_CLEAR:
        return _BASE_CLEAR[key]
    try:
        bl = bottleneck_clearance(Map(dict(mp_raw)))
    except (KeyError, TypeError, ValueError):
        bl = None
    _BASE_CLEAR[key] = bl
    return bl


def congestion(kind, payload):
    """判定 oracle 用例是否由"插墙收窄全局走廊"触发。

    返回 (congested, base_clearance, fail_clearance)：
      - 仅 stop_reason == "oracle" 时给布尔判定，其余返回 None；
      - congested = 失败轮瓶颈 ≤ 原图瓶颈 − BASE_MARGIN。
    原图瓶颈取自 payload.map（保存时是未插墙的原始地图）。
    """
    if kind not in ("ego_fuzz", "swarm_fuzz") or payload.get("stop_reason") != "oracle":
        return None, None, None
    fail = None
    for it in payload.get("iterations") or []:
        if it.get("clearance") is not None:
            fail = it
    if fail is None:
        return None, None, None
    fc = float(fail["clearance"])
    base = _base_clearance(payload.get("map") or {})
    if base is None:
        return None, None, fc
    return (fc <= float(base) - BASE_MARGIN + 1e-9), float(base), fc


def _unique(path):
    base, ext = os.path.splitext(path)
    k = 1
    while os.path.exists(path):
        path = "%s_%d%s" % (base, k, ext)
        k += 1
    return path


def save_run(kind, map_id, payload, seed=None):
    """保存一次运行并重建索引；返回 run id。"""
    ensure_dirs()
    now = time.time()
    created = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now))
    stem = "%s_%s_%s" % (time.strftime("%Y%m%d_%H%M%S", time.localtime(now)), kind, map_id)
    rid = stem
    k = 1
    while os.path.exists(os.path.join(RESULT_DIR, rid + ".json")):
        rid = "%s_%d" % (stem, k)
        k += 1

    rec = {"id": rid, "created_at": created, "kind": kind, "map": map_id,
           "seed": seed, "payload": _normalize(kind, map_id, rid, payload)}
    with open(os.path.join(RESULT_DIR, rid + ".json"), "w", encoding="utf-8") as f:
        json.dump(rec, f, ensure_ascii=False, separators=(",", ":"))
    if seed:
        with open(os.path.join(SEED_DIR, rid + ".json"), "w", encoding="utf-8") as f:
            json.dump({"id": rid, "created_at": created, "map": map_id, **seed},
                      f, ensure_ascii=False, separators=(",", ":"))
    rebuild_index()
    return rid


def save_baseline(map_id, data):
    """标定结果同时写一份固定名文件，供 campaign 直接读取。"""
    ensure_dirs()
    path = os.path.join(RESULT_DIR, "baseline_%s.json" % map_id)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    return path


def load_baseline(map_id):
    path = os.path.join(RESULT_DIR, "baseline_%s.json" % map_id)
    if not os.path.exists(path):
        return None
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def rebuild_index():
    """扫描 result/*.json，生成前端清单。"""
    ensure_dirs()
    items = []
    for path in glob.glob(os.path.join(RESULT_DIR, "*.json")):
        name = os.path.basename(path)
        if name == "index.json" or name.startswith("baseline_"):
            continue
        try:
            with open(path, encoding="utf-8") as f:
                rec = json.load(f)
        except (OSError, ValueError):
            continue
        payload = rec.get("payload") or {}
        kind = rec.get("kind", "")
        created = rec.get("created_at", "")
        seed = rec.get("seed") or {}
        seed_file = os.path.join(SEED_DIR, rec.get("id", "") + ".json")
        cong, base_cl, fail_cl = congestion(kind, payload)
        pp = payload.get("pos_policy") or seed.get("pos_policy") or "metric"
        lp = payload.get("len_policy") or seed.get("len_policy") or "metric"
        arm = ({"metric": {"metric": "A", "fixed": "C"},
                "random": {"metric": "B", "fixed": "D"}}.get(pp, {}).get(lp)
               if kind in ("ego_fuzz", "swarm_fuzz") else None)
        fb = payload.get("fallback_candidates") or seed.get("fallback_candidates") or 0
        bt = payload.get("backtrack") or seed.get("backtrack") or 0
        if arm and fb:
            arm = arm + "+"
        if arm and bt:
            arm = arm + "~"
        items.append({
            "id": rec.get("id") or os.path.splitext(name)[0],
            "file": name,
            "kind": kind,
            "map": rec.get("map"),
            "created_at": created,
            "time": created[5:16],
            "summary": summary(kind, payload),
            "outcome": outcome(kind, payload),
            "congestion": cong,
            "base_clearance": round(base_cl, 2) if base_cl is not None else None,
            "fail_clearance": fail_cl,
            "arm": arm, "pos_policy": pp if kind in ("ego_fuzz", "swarm_fuzz") else None,
            "len_policy": lp if kind in ("ego_fuzz", "swarm_fuzz") else None,
            "l_fix": payload.get("l_fix") if kind in ("ego_fuzz", "swarm_fuzz") else None,
            "fallback": fb if kind in ("ego_fuzz", "swarm_fuzz") else None,
            "backtrack": bt if kind in ("ego_fuzz", "swarm_fuzz") else None,
            "loadable": _loadable(kind, payload),
            "seed": os.path.basename(seed_file) if os.path.exists(seed_file) else None,
            "seed_value": seed.get("seed"),
        })
    items.sort(key=lambda x: x["created_at"], reverse=True)
    index = {"built_at": time.strftime("%Y-%m-%d %H:%M:%S"), "items": items}
    with open(INDEX, "w", encoding="utf-8") as f:
        json.dump(index, f, ensure_ascii=False)
    return index
