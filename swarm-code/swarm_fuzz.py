#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""集群 Fuzz 主循环（3 机）：每机一条 L*(t) 序列 -> 联合排序 -> 插墙 -> 重规划。

与单机 fuzz.py 的差别：
  * 每轮记录每架无人机的 series；候选池 = 三机 valid 样本并集；
  * 排序 key = (是否局部极小优先, L_easy, drone_id, t, 原始索引)；
  * 插入可行性门限 = need_swarm = r_s + g_min + (n_abreast-1)*d_sep/2
    （默认 n_abreast=2, d_sep=1.0 -> 1.0 m）；
  * 回退 A~：无候选时撤销上一面墙，复用上一轮三机序列重新排序，从 rank+1
    扫描下一个可行候选；若撤销的是 k=0 随机墙，则重抽随机墙；
  * 任意一架失败即 oracle（失败类型由 planner.last_oracle_kind 给出）；
  * 到达的无人机悬停并继续参与机间距离检查（由 swarm_episode 完成）。
"""
import math
import random

from feasibility import bottleneck_clearance
from mapio import load_map
from metric import Params, Traj, analyze, compute_series, select_samples


def _insert(mp, s, L):
    ang = math.atan2(s["hqy"], s["hqx"]) + math.pi / 2.0
    o = mp.add_obstacle(s["qx"], s["qy"], ang, max(L, 0.2) / 2.0, 0.15)
    return {"cx": o["cx"], "cy": o["cy"], "angle": o["angle"],
            "hl": o["hl"], "ht": o["ht"], "L": L,
            "t": s["t"], "qx": s["qx"], "qy": s["qy"],
            "L_easy": s["L_easy"], "L_hard": s["L_hard"]}


def _insert_feasible(mp, s, L, prm, tol=0.05):
    """插入后集群全局可行（瓶颈 >= need_swarm）的最大墙长。"""
    need = prm.need_swarm

    def trial(l):
        _insert(mp, s, l)
        bl = bottleneck_clearance(mp)
        mp.obstacles.pop()
        mp._obb.pop()
        return bl

    bl = trial(L)
    if bl is None or bl >= need:
        return _insert(mp, s, L), bl
    lo = prm.l_min
    if L <= lo + 1e-9:
        return None, None
    a, b, best = lo, L, None
    for _ in range(10):
        if b - a < tol:
            break
        mid = 0.5 * (a + b)
        bl2 = trial(mid)
        if bl2 is None or bl2 >= need:
            a, best = mid, mid
        else:
            b = mid
    if best is None:
        return None, None
    o = _insert(mp, s, best)
    return o, bottleneck_clearance(mp)


def _arc_cum(traj):
    cum = [0.0] * len(traj)
    for i in range(1, len(traj)):
        cum[i] = cum[i - 1] + math.hypot(traj.x[i] - traj.x[i - 1],
                                        traj.y[i] - traj.y[i - 1])
    return cum


def _r(v, n=3):
    if v is None:
        return None
    return round(float(v), n)


def _metric_traj(tr):
    if tr is None:
        return None
    if hasattr(tr, "vx") and hasattr(tr, "ax"):
        return tr
    return Traj(tr.t, tr.x, tr.y)


def _pack_traj(t, x, y, dt=0.05):
    n = len(t)
    if n == 0:
        return []
    if n == 1:
        return [[_r(x[0], 2), _r(y[0], 2)]]
    out, j, k = [], 0, 0
    while k * dt <= t[-1] + 1e-9:
        tk = k * dt
        while j + 2 < n and t[j + 1] < tk:
            j += 1
        span = t[j + 1] - t[j]
        fr = 0.0 if span < 1e-9 else min(max((tk - t[j]) / span, 0.0), 1.0)
        out.append([_r(x[j] + (x[j + 1] - x[j]) * fr, 2),
                    _r(y[j] + (y[j + 1] - y[j]) * fr, 2)])
        k += 1
    return out


def _pack_dense(series):
    return [{"t": _r(s["t"]), "L_easy": _r(s["L_easy"]), "L_hard": _r(s["L_hard"])}
            for s in series]


def _pack_series(series, sel_t=None, selected=False):
    out = []
    for s in series:
        out.append({
            "t": _r(s["t"]), "x": _r(s["x"]), "y": _r(s["y"]),
            "qx": _r(s["qx"]), "qy": _r(s["qy"]),
            "hqx": _r(s["hqx"], 4), "hqy": _r(s["hqy"], 4),
            "L_easy": _r(s["L_easy"]), "L_hard": _r(s["L_hard"]),
            "d": _r(s["d"]), "t_hit": _r(s["t_hit"]), "t_m": _r(s["t_m"]),
            "theta": _r(s["theta"]), "v": _r(s["v"]),
            "valid": bool(s["valid"]), "local_min": bool(s["local_min"]),
            "bind": bool(s["bind"]), "prom": _r(s["prom"]),
            "invalid": bool(s.get("invalid", False)),
            "stoppable": bool(s.get("stoppable", False)),
            "flags": list(s.get("flags", [])),
            "tau_local": _r(s["tau_local"]),
            "u": _r(s["u"], 3), "j": _r(s["j"], 3), "tau_eff": _r(s["tau_eff"]),
            "win": [[_r(p[0]), _r(p[1]), _r(p[2])] for p in s.get("win", [])],
            "selected": bool(selected and sel_t is not None
                             and abs(s["t"] - sel_t) < 1e-9),
        })
    return out


def _analyze_drones(mp, mtrajs, prm):
    per = []
    for mt in mtrajs:
        if mt is None:
            per.append({"series": [], "info": {"mode": "fallback_argmin",
                                               "tau_scene": 0.0, "eps": 0.0,
                                               "n_valid": 0, "n_total": 0},
                        "dense": []})
            continue
        idx = select_samples(mt, prm)
        ser = compute_series(mp, mt, prm, idx=idx)
        ser, info = analyze(ser, prm)
        dense, last_t = [], -1e9
        for s in ser:
            if s["t"] - last_t >= prm.dense_dt - 1e-9:
                dense.append(s)
                last_t = s["t"]
        per.append({"series": ser, "info": info, "dense": dense})
    return per


def run_map(map_id, iters=30, seed=0, l0=2.0, beta=None, n=None, planner=None,
            max_obstacles=None, stag_rounds=3, stag_eps=0.05, baseline_retries=2,
            pos_policy="metric", len_policy="metric", l_fix=1.0,
            fallback_candidates=0, backtrack=2):
    """集群 campaign：一轮 = 一个 3 机 episode。"""
    mp = load_map(map_id)
    prm = Params()
    sw = getattr(mp, "swarm", {}) or {}
    if sw:
        prm.swarm_size = int(sw.get("size", len(mp.drones)))
        prm.d_sep = float(sw.get("d_sep", prm.d_sep))
        prm.n_abreast = int(sw.get("n_abreast", prm.n_abreast))
    if beta is not None:
        prm.beta = beta
    if n is not None:
        prm.n = int(n)
    n_drones = len(mp.drones)
    rng = random.Random(seed)
    if planner is not None:
        plan = planner.plan
    else:
        import swarm_planner_stub
        plan = swarm_planner_stub.plan

    trajs = plan(mp)
    bundle = {"map": mp.raw, "params": dict(prm.dict(), need_swarm=prm.need_swarm,
                                            swarm_size=n_drones),
              "iterations": [], "inserted": [], "seed": seed,
              "pos_policy": pos_policy, "len_policy": len_policy, "l_fix": l_fix,
              "fallback_candidates": fallback_candidates, "backtrack": backtrack,
              "backtracks": [], "stop_reason": None, "stop_k": None}

    def _pl_status():
        if planner is None:
            return None
        return getattr(planner, "last_status", None)

    baseline_attempts = []
    if planner is not None:
        attempt = 0
        while True:
            lr = getattr(planner, "last_result", None) or {}
            baseline_attempts.append({
                "result": getattr(planner, "last_status", None),
                "oracle_kind": getattr(planner, "last_oracle_kind", None),
                "duration": lr.get("duration"),
                "min_distance": lr.get("min_distance"),
                "min_swarm_distance": lr.get("min_swarm_distance"),
                "drones": getattr(planner, "last_drones", []),
            })
            ok = baseline_attempts[-1]["result"] == "reached" and trajs is not None
            if ok or attempt >= baseline_retries:
                break
            attempt += 1
            trajs = plan(mp)
    bundle["baseline_attempts"] = baseline_attempts

    if trajs is None or (planner is not None and baseline_attempts
                         and baseline_attempts[-1]["result"] != "reached"):
        bundle["error"] = "初始无障碍集群规划失败"
        if baseline_attempts:
            bundle["stop_reason"] = "baseline_failed"
            bundle["stop_k"] = 0
        return bundle

    used = []

    def usable(s):
        for d in mp.drones:
            gx, gy = d["goal"][0], d["goal"][1]
            if math.hypot(s["qx"] - gx, s["qy"] - gy) <= 1.5:
                return False
        return all(math.hypot(s["qx"] - ux, s["qy"] - uy) >= 1.5
                   for ux, uy in used)

    best_min, stag = None, 0
    bt_left = max(0, int(backtrack))
    fb_limit = 1 + (max(0, int(fallback_candidates)) if pos_policy == "metric" else 0)

    def _len_of(cand):
        if len_policy == "fixed":
            return max(prm.l_min, min(prm.l_max, l_fix))
        return max(prm.l_min, min(prm.l_max, prm.beta * cand["L_easy"]))

    def _rank_union(per):
        entries = []
        for i, p in enumerate(per):
            for s in p["series"]:
                if s.get("valid") and usable(s):
                    entries.append((i, s, bool(p["info"].get("mode") == "local_min"
                                               and s.get("local_min"))))
        entries.sort(key=lambda it: (0 if it[2] else 1, it[1]["L_easy"],
                                     it[0], it[1]["t"], it[1].get("i", 0)))
        return [(it[0], it[1]) for it in entries]

    def _try_cands(entries, start=0):
        for r in range(start, min(len(entries), start + fb_limit)):
            di, cand = entries[r]
            w, b = _insert_feasible(mp, cand, _len_of(cand), prm)
            if w is not None:
                w["drone"] = di
                return w, b, r, (di, cand)
        return None, None, None, None

    def _random_first_wall(mtrajs, L0):
        """k=0 随机墙：均匀选一架、弧长 [15%,85%] 均匀取点；
        若该点过不了 need_swarm，则继续重抽（最多 40 次），直到插入成功。"""
        alive = [i for i, t in enumerate(mtrajs) if t is not None and len(t) > 3]
        if not alive:
            return None
        for _ in range(40):
            di = rng.choice(alive)
            mt = mtrajs[di]
            cum = _arc_cum(mt)
            total = cum[-1] if cum else 0.0
            if total <= 1e-9:
                continue
            target = rng.uniform(0.15, 0.85) * total
            i = min(range(len(cum)), key=lambda j: abs(cum[j] - target))
            got = compute_series(mp, mt, prm, idx=[i])
            if not got or got[0]["invalid"]:
                continue
            s0 = got[0]
            ok = True
            for d in mp.drones:
                for p in (d["start"][:2], d["goal"][:2]):
                    if math.hypot(s0["qx"] - p[0], s0["qy"] - p[1]) <= 1.0:
                        ok = False
                        break
                if not ok:
                    break
            if not ok:
                continue
            wall, bl = _insert_feasible(mp, s0, L0, prm)
            if wall is not None:
                return di, s0, wall, bl
        return None

    ctx_by_k = {}
    for k in range(iters):
        mtrajs = [_metric_traj(t) for t in trajs]
        per = _analyze_drones(mp, mtrajs, prm)

        ranked = _rank_union(per) if pos_policy != "random" else []

        sel, sel_drone, sel_t = None, None, None
        entries = []
        if pos_policy == "random":
            # 随机臂：k>=1 从联合 valid 池按弧长随机（仅作消融占位）
            pool = [(i, s) for i, p in enumerate(per) for s in p["series"]
                    if s.get("valid") and usable(s)]
            if k >= 1 and pool and mtrajs:
                # 近似：随机选 drone 再在其候选里随机
                cand_by = {}
                for i, s in pool:
                    cand_by.setdefault(i, []).append(s)
                alive = [i for i in cand_by if mtrajs[i] is not None]
                if alive:
                    di = rng.choice(alive)
                    sel = rng.choice(cand_by[di])
                    sel_drone, sel_t = di, sel["t"]
                    entries = [(di, sel)]
        else:
            entries = ranked
            if entries:
                sel_drone, sel = entries[0]
                sel_t = sel["t"]

        min_L_per = []
        for p in per:
            vals = [s["L_easy"] for s in p["series"] if s.get("valid")]
            min_L_per.append(min(vals) if vals else None)
        valid_min = [v for v in min_L_per if v is not None]
        min_L = min(valid_min) if valid_min else None

        planner_status = _pl_status()
        if planner_status is not None:
            status = "reached" if planner_status == "reached" else "failed"
        else:
            reached_all = True
            for i, d in enumerate(mp.drones):
                t = trajs[i] if i < len(trajs) else None
                if t is None or not len(t.t):
                    reached_all = False
                    break
                gx, gy = d["goal"][0], d["goal"][1]
                if math.hypot(t.x[-1] - gx, t.y[-1] - gy) >= 0.6:
                    reached_all = False
                    break
            status = "reached" if reached_all else "timeout"

        clearance = bottleneck_clearance(mp)
        stop = None
        if planner_status is not None and planner_status != "reached":
            if clearance is not None and clearance < prm.r_s + prm.g_min:
                status, stop = "blocked", "blocked"
            else:
                stop = "oracle"

        # 停滞只在正常完成轮次累积
        if planner_status is None or planner_status == "reached":
            if min_L is not None:
                if best_min is None:
                    best_min, stag = min_L, 0
                elif min_L < best_min - stag_eps:
                    best_min, stag = min_L, 0
                else:
                    stag += 1
                    if stag >= stag_rounds and stop is None:
                        stop = "converged"

        def _pack_drone_traj(i):
            t = trajs[i] if i < len(trajs) else None
            if t is None:
                return []
            return _pack_traj(t.t, t.x, t.y)

        max_dur = 0.0
        for t in trajs:
            if t is not None and len(t.t):
                max_dur = max(max_dur, float(t.t[-1]))
        dense = [p.get("dense") or [] for p in per]
        rec = {
            "k": k,
            "status": status,
            "planner_status": planner_status,
            "oracle_kind": getattr(planner, "last_oracle_kind", None)
            if planner is not None else None,
            "failed_drones": list(getattr(planner, "last_failed", []))
            if planner is not None else [],
            "drones_meta": list(getattr(planner, "last_drones", []))
            if planner is not None else [],
            "n_obs": len(mp.obstacles),
            "duration": _r(max_dur),
            "clearance": _r(clearance) if clearance is not None else None,
            "trajs": [_pack_drone_traj(i) for i in range(n_drones)],
            "series": [_pack_series(per[i]["series"],
                                    sel_t if i == sel_drone else None,
                                    i == sel_drone)
                       for i in range(n_drones)],
            "dense": [[{"t": _r(s["t"]), "L_easy": _r(s["L_easy"]),
                        "L_hard": _r(s["L_hard"])} for s in dense[i]]
                      for i in range(n_drones)],
            "info": {
                "mode": ("local_min" if any(p["info"].get("mode") == "local_min"
                                            for p in per) else "fallback_argmin"),
                "n_valid": sum(int(p["info"].get("n_valid", 0)) for p in per),
                "n_total": sum(int(p["info"].get("n_total", 0)) for p in per),
                "selected_t": _r(sel_t) if sel_t is not None else None,
                "selected_drone": sel_drone,
                "drones": [{
                    "mode": per[i]["info"].get("mode"),
                    "tau_scene": _r(per[i]["info"].get("tau_scene")),
                    "eps": _r(per[i]["info"].get("eps")),
                    "n_valid": int(per[i]["info"].get("n_valid", 0)),
                    "n_total": int(per[i]["info"].get("n_total", 0)),
                    "min_L": _r(min_L_per[i]) if min_L_per[i] is not None else None,
                } for i in range(n_drones)],
            },
            "min_L": _r(min_L) if min_L is not None else None,
            "stag": stag,
            "stop_reason": stop,
            "insert_after": None,
        }

        # ---- 未停止才继续插墙 ----
        if stop is None:
            if k == 0:
                L0 = l0 if len_policy == "metric" else l_fix
                pick = _random_first_wall(mtrajs, L0)
                if pick is not None:
                    di, s0, wall, bl = pick
                    wall["drone"] = di
                    rec["insert_after"] = wall
                    rec["insert_after"]["clearance"] = _r(bl) if bl is not None else None
                    rec["insert_after"]["gap"] = _r(
                        (s0["L_easy"] - wall["L"]) / 2.0 + prm.r_s)
                    rec["insert_after"]["rank"] = 0
                    rec["insert_after"]["drone"] = di
                    rec["info"]["selected_drone"] = di
                    rec["info"]["selected_t"] = _r(s0["t"])
                    rec["series"] = [
                        _pack_series(per[i]["series"],
                                     s0["t"] if i == di else None, i == di)
                        for i in range(n_drones)]
                else:
                    status, stop = "no_candidate", "no_candidate"
                    rec["status"], rec["stop_reason"] = status, stop
            else:
                wall, bl, rank, used_entry = (_try_cands(entries)
                                              if entries else (None, None, None, None))
                if (wall is None and bt_left > 0 and bundle["inserted"]):
                    prev = None
                    for r in reversed(bundle["iterations"]):
                        if r.get("insert_after"):
                            prev = r
                            break
                    prev_k = prev["k"] if prev is not None else None
                    popped = bundle["inserted"].pop()
                    mp.obstacles.pop()
                    mp._obb.pop()
                    used.pop()
                    w2, bl2, r2, e2 = None, None, None, None
                    if prev is not None and prev_k == 0:
                        # k=0 随机墙被撤：重抽随机墙（使用 clean-map 的三机序列/轨迹）
                        ctx0 = ctx_by_k.get(0) or {}
                        ptrajs = ctx0.get("mtrajs") or mtrajs
                        L0 = l0 if len_policy == "metric" else l_fix
                        pick = _random_first_wall(ptrajs, L0)
                        if pick is not None:
                            d2, s2, w2, bl2 = pick
                            w2["drone"] = d2
                            r2 = 0
                            e2 = (d2, s2)
                    elif prev is not None:
                        ctxp = ctx_by_k.get(prev_k) or {}
                        pper = ctxp.get("per")
                        if pper:
                            pranked = _rank_union(pper)
                            old_rank = (prev.get("insert_after") or {}).get("rank")
                            start_rank = (int(old_rank) + 1) if old_rank is not None else 1
                            w2, bl2, r2, e2 = _try_cands(pranked, start=start_rank)
                    if w2 is not None:
                        d2, s2 = e2
                        prev["insert_after"] = dict(w2)
                        prev["insert_after"]["k"] = prev_k + 1
                        prev["insert_after"]["bt"] = 1
                        prev["insert_after"]["clearance"] = _r(bl2) if bl2 is not None else None
                        prev["insert_after"]["gap"] = _r(
                            (s2["L_easy"] - w2["L"]) / 2.0 + prm.r_s)
                        prev["insert_after"]["rank"] = r2
                        prev["insert_after"]["drone"] = d2
                        prev["bt"] = 1
                        bundle["inserted"].append(prev["insert_after"])
                        used.append((w2["cx"], w2["cy"]))
                        bundle["backtracks"].append({
                            "k": k, "prev_k": prev_k, "rank": r2, "drone": d2,
                            "old_L": _r(popped.get("L")), "new_L": _r(w2["L"])})
                        bt_left -= 1
                        best_min, stag = None, 0
                        nxt = plan(mp)
                        if nxt is None:
                            bundle["iterations"].append(
                                {"k": k, "status": "stuck", "stop_reason": "stuck"})
                            bundle["stop_reason"] = "stuck"
                            bundle["stop_k"] = k
                            break
                        trajs = nxt
                        ctx_by_k[k] = {"per": per, "mtrajs": mtrajs,
                                       "ranked": ranked}
                        continue
                    # 回退失败：恢复原墙
                    mp.add_obstacle(popped["cx"], popped["cy"], popped["angle"],
                                    popped["hl"], popped["ht"])
                    bundle["inserted"].append(popped)
                    used.append((popped["cx"], popped["cy"]))
                if wall is not None:
                    di2, s_used = used_entry
                    if s_used is not sel:
                        sel_drone, sel_t = di2, s_used["t"]
                        rec["series"] = [
                            _pack_series(per[i]["series"],
                                         sel_t if i == sel_drone else None,
                                         i == sel_drone)
                            for i in range(n_drones)]
                        rec["info"]["selected_drone"] = sel_drone
                        rec["info"]["selected_t"] = _r(sel_t)
                    rec["insert_after"] = wall
                    rec["insert_after"]["clearance"] = _r(bl) if bl is not None else None
                    rec["insert_after"]["gap"] = _r(
                        (s_used["L_easy"] - wall["L"]) / 2.0 + prm.r_s)
                    rec["insert_after"]["rank"] = rank
                    rec["insert_after"]["drone"] = di2
                    rec["info"]["fallback_rank"] = rank
                    rec["info"]["selected_drone"] = di2
                else:
                    status, stop = "no_candidate", "no_candidate"
                    rec["status"], rec["stop_reason"] = status, stop

            if rec["insert_after"]:
                rec["insert_after"]["k"] = k + 1
                bundle["inserted"].append(rec["insert_after"])
                used.append((rec["insert_after"]["cx"], rec["insert_after"]["cy"]))
            elif k == 0:
                rec["stop_reason"] = "no_candidate"
                stop = "no_candidate"

        bundle["iterations"].append(rec)
        ctx_by_k[k] = {"per": per, "mtrajs": mtrajs, "ranked": ranked}
        if stop is not None:
            bundle["stop_reason"] = stop
            bundle["stop_k"] = k
            break
        if k + 1 >= iters:
            bundle["stop_reason"] = "max_iters"
            bundle["stop_k"] = k
            break
        nxt = plan(mp)
        if nxt is None:
            bundle["iterations"].append({
                "k": k + 1, "status": "stuck", "n_obs": len(mp.obstacles),
                "duration": 0.0, "trajs": [], "series": [], "info": {},
                "insert_after": None})
            bundle["stop_reason"] = "stuck"
            bundle["stop_k"] = k + 1
            break
        trajs = nxt
    return bundle
