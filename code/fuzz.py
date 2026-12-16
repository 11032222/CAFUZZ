#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Fuzz 主循环：轨迹 -> 指标序列 -> 选点 -> 插墙 -> 重规划 -> 迭代。

规划器通过 plan() 接口注入：
  - planner=None        -> planner_stub.plan(mp)（栅格 A* + 曲率限速）
  - planner=EgoPlanner  -> 每轮一次完整 EGO episode（ego_adapter.py）
轨迹只需带 t/x/y；若还带 vx/ax（EGO 用 odom 直给），指标直接采用，不再差分。

停止条件（metric_spec §5.5）：
  - oracle 触发（碰撞/停滞/超时）：记录本轮用例后结束，不在同一序列上继续叠加；
  - min L* 连续 stag_rounds 轮下降不足 stag_eps：判定收敛；
  - 无候选 / 障碍预算 / 轮次安全上限。
"""
import math
import random

import planner_stub
from feasibility import bottleneck_clearance
from mapio import load_map
from metric import Params, Traj, analyze, compute_series, select_samples


def _insert(mp, s, L):
    """在 q 处插墙：法向 = 轨迹切向，半长 L/2，厚 0.3 m。

    OBB 的 angle 是长轴方向；墙的长轴沿 e_q = rot90(h_q)，所以要在切向角上 +90°。
    """
    ang = math.atan2(s["hqy"], s["hqx"]) + math.pi / 2.0
    o = mp.add_obstacle(s["qx"], s["qy"], ang, max(L, 0.2) / 2.0, 0.15)
    return {"cx": o["cx"], "cy": o["cy"], "angle": o["angle"],
            "hl": o["hl"], "ht": o["ht"], "L": L,
            "t": s["t"], "qx": s["qx"], "qy": s["qy"],
            "L_easy": s["L_easy"], "L_hard": s["L_hard"]}


def _insert_feasible(mp, s, L, prm, lo=0.2, tol=0.05):
    """插入后仍全局可行（瓶颈 ≥ r_s+g_min）的最大墙长。

    直接以可行性检查为准：先试 L，不行就二分缩短，直到留出可通行间隙。
    返回 (wall, clearance)；该位置即便最短墙也不可行时返回 (None, None)。
    """
    need = prm.r_s + prm.g_min

    def trial(l):
        _insert(mp, s, l)
        bl = bottleneck_clearance(mp)
        mp.obstacles.pop()
        mp._obb.pop()
        return bl

    bl = trial(L)
    if bl is None or bl >= need:
        return _insert(mp, s, L), bl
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
    """轨迹累积弧长。"""
    cum = [0.0] * len(traj)
    for i in range(1, len(traj)):
        cum[i] = cum[i - 1] + math.hypot(traj.x[i] - traj.x[i - 1],
                                        traj.y[i] - traj.y[i - 1])
    return cum


def _pick_by_arc(traj, cand, rng, lo=0.15, hi=0.85):
    """按弧长分数在 [lo,hi] 内均匀取一个候选（兜底用）。"""
    if not cand:
        return None
    cum = _arc_cum(traj)
    total = cum[-1] if cum else 0.0
    if total <= 1e-9:
        return cand[len(cand) // 2]
    target = rng.uniform(lo, hi) * total
    return min(cand, key=lambda s: abs(cum[s["i"]] - target))


def _r(v, n=3):
    return round(float(v), n)


def _metric_traj(tr):
    """规划器输出 -> 指标轨迹；已带 v/a 的轨迹（EGO）原样使用。"""
    if hasattr(tr, "vx") and hasattr(tr, "ax"):
        return tr
    return Traj(tr.t, tr.x, tr.y)


def _pack_traj(t, x, y, dt=0.05):
    """按固定 dt 重采样轨迹点，控制台按 DT=0.05 索引播放。"""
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
    """稠密序列只保留曲线需要的字段。"""
    return [{"t": _r(s["t"]), "L_easy": _r(s["L_easy"]), "L_hard": _r(s["L_hard"])}
            for s in series]


def _pack_series(series, sel_t, info):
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
            "selected": sel_t is not None and abs(s["t"] - sel_t) < 1e-9,
        })
    return out


def run_map(map_id, iters=4, seed=0, l0=2.0, beta=None, n=None, planner=None,
            max_obstacles=None, stag_rounds=3, stag_eps=0.05, baseline_retries=2,
            pos_policy="metric", len_policy="metric", l_fix=1.0,
            fallback_candidates=0, backtrack=0):
    """一轮 fuzz campaign：插墙 -> 重规划 -> 指标，直到 §5.5 的停止条件。

    max_obstacles=None 表示不设障碍预算；iters 只是防止死循环的安全上限。
    baseline_retries：清洁地图 episode 失败时重试几次（EGO 有随机性，
    基线不成立时插墙产生的失败无法归因到插入障碍）。

    判定口径：**出现即判定**——任一轮重规划失败即视为检出（直接 oracle），
    不再做同图重放复核（v1.1 起取消，省下每轮 3 次重放 episode）。

    消融因子（2x2）：
      pos_policy: "metric" = L_easy 最小/局部极小选点；"random" = 弧长均匀选点。
      len_policy: "metric" = L = beta*L_easy；"fixed" = L = l_fix。
      k0 首轮位置两臂一致（弧长均匀），长度 metric 臂用 l0、fixed 臂用 l_fix。
      random 臂在 k=0 不做随机选点，保证与 metric 臂的 k0 随机序列完全对齐。
    """
    mp = load_map(map_id)
    prm = Params()
    if beta is not None:
        prm.beta = beta
    if n is not None:
        prm.n = int(n)
    rng = random.Random(seed)
    plan = planner.plan if planner is not None else planner_stub.plan
    traj = plan(mp)
    bundle = {"map": mp.raw, "params": prm.dict(), "iterations": [],
              "inserted": [], "seed": seed,
              "pos_policy": pos_policy, "len_policy": len_policy, "l_fix": l_fix,
              "fallback_candidates": fallback_candidates,
              "backtrack": backtrack, "backtracks": [],
              "stop_reason": None, "stop_k": None}

    baseline_attempts = []
    if planner is not None:
        attempt = 0
        while True:
            lr = getattr(planner, "last_result", None) or {}
            baseline_attempts.append({"result": getattr(planner, "last_status", None),
                                      "duration": lr.get("duration"),
                                      "min_distance": lr.get("min_distance")})
            ok = baseline_attempts[-1]["result"] == "reached" and traj is not None
            if ok or attempt >= baseline_retries:
                break
            attempt += 1
            traj = plan(mp)
    bundle["baseline_attempts"] = baseline_attempts

    if traj is None:
        bundle["error"] = "初始无障碍路径规划失败"
        if baseline_attempts:
            bundle["stop_reason"] = "baseline_failed"
            bundle["stop_k"] = 0
        return bundle
    if baseline_attempts and baseline_attempts[-1]["result"] != "reached":
        bundle["stop_reason"] = "baseline_failed"
        bundle["stop_k"] = 0
        return bundle

    used = []

    def usable(s):
        # 目标附近不再插入；与已插入点沿轨迹错开 ≥1.5 m
        if math.hypot(s["qx"] - mp.goal[0], s["qy"] - mp.goal[1]) <= 1.5:
            return False
        return all(math.hypot(s["qx"] - ux, s["qy"] - uy) >= 1.5 for ux, uy in used)

    best_min, stag = None, 0
    bt_left = max(0, int(backtrack))
    fb_limit = 1 + (max(0, int(fallback_candidates)) if pos_policy == "metric" else 0)

    def _len_of(cand):
        if len_policy == "fixed":
            return max(prm.l_min, min(prm.l_max, l_fix))
        return max(prm.l_min, min(prm.l_max, prm.beta * cand["L_easy"]))

    def _try_cands(clist, start=0):
        # 依次尝试候选，返回 (wall, clearance, rank, 原始候选)
        for r in range(start, min(len(clist), start + fb_limit)):
            cand = clist[r]
            w, b = _insert_feasible(mp, cand, _len_of(cand), prm)
            if w is not None:
                return w, b, r, cand
        return None, None, None, None

    def _rank_from(ser, mode):
        p = [q for q in ser if q.get("valid") and usable(q)]
        rk = sorted(p, key=lambda q: q["L_easy"])
        if mode == "local_min":
            loc = [q for q in rk if q.get("local_min")]
            rk = loc + [q for q in rk if not q.get("local_min")]
        return rk

    for k in range(iters):
        mtraj = _metric_traj(traj)
        idx_ev = select_samples(mtraj, prm)
        series, info = analyze(compute_series(mp, mtraj, prm, idx=idx_ev), prm)
        # 稠密曲线仅用于前端展示：从均匀序列按 dense_dt 二次抽样，不重复算指标
        dense, last_t = [], -1e9
        for s in series:
            if s["t"] - last_t >= prm.dense_dt - 1e-9:
                dense.append(s)
                last_t = s["t"]
        pool = [s for s in series if s["valid"] and usable(s)]
        sel, cands = None, []
        if pos_policy == "random":
            # 随机臂：k>=1 在候选池内按弧长均匀取点；k=0 不取，保持与 metric 臂同随机序列
            if k >= 1 and pool:
                sel = _pick_by_arc(mtraj, pool, rng)
                cands = [sel]
        elif pool:
            # 变异策略：按 L_easy 升序排队，最窄的优先，插入失败时依次回退
            ranked = sorted(pool, key=lambda s: s["L_easy"])
            if info["mode"] == "local_min":
                loc = [s for s in ranked if s["local_min"]]
                cands = loc + [s for s in ranked if not s["local_min"]]
            else:
                cands = ranked
            sel = cands[0]
        sel_t = sel["t"] if sel else None
        min_L = min((s["L_easy"] for s in series if s["valid"]), default=None)

        reached = math.hypot(traj.x[-1] - mp.goal[0], traj.y[-1] - mp.goal[1]) < 0.6
        planner_status = getattr(planner, "last_status", None) if planner is not None else None
        if planner_status is not None:      # EGO 用自带 oracle 的判定
            status = "reached" if planner_status == "reached" else "failed"
        else:
            status = "reached" if reached else "timeout"

        # 停滞只在正常完成的轮次上累积（失败轨迹是噪声，不参与收敛判据）
        if planner_status is None or planner_status == "reached":
            if min_L is not None:
                if best_min is None:
                    best_min, stag = min_L, 0
                elif min_L < best_min - stag_eps:
                    best_min, stag = min_L, 0
                else:
                    stag += 1

        # ---- 出现即判定：单次失败即视为检出，不做同图重放复核 ----
        # ---- 全局可行性：插墙后是否还存在一条物理可通行路径 ----
        clearance = None

        # ---- §5.5 停止条件（先判停止，再决定是否插墙）----
        stop = None
        if planner_status is not None and planner_status != "reached":
            clearance = bottleneck_clearance(mp)
            if clearance is not None and clearance < prm.r_s + prm.g_min:
                status, stop = "blocked", "blocked"   # 无路可走，不算规划失败
            else:
                stop = "oracle"      # 单次失败即确认检出
        elif sel is None and k >= 1 and bt_left <= 0:
            status, stop = "no_candidate", "no_candidate"
        elif max_obstacles is not None and len(mp.obstacles) >= max_obstacles:
            stop = "budget"
        elif stag >= stag_rounds:
            stop = "converged"

        rec = {
            "k": k,
            "status": status,
            "planner_status": planner_status,
            "n_obs": len(mp.obstacles),
            "duration": _r(traj.t[-1]),
            "traj": _pack_traj(traj.t, traj.x, traj.y),
            "series": _pack_series(series, sel_t, info),
            "dense": _pack_dense(dense),
            "info": {"mode": info["mode"], "tau_scene": _r(info["tau_scene"]),
                     "eps": _r(info["eps"]), "n_valid": len(pool),
                     "n_total": info["n_total"], "n_events": len(idx_ev),
                     "n_dense": len(dense),
                     "selected_t": _r(sel_t) if sel_t else None},
            "min_L": _r(min_L) if min_L is not None else None,
            "clearance": _r(clearance) if clearance is not None else None,
            "stag": stag,
            "stop_reason": stop,
            "insert_after": None,
        }

        # ---- 未停止才继续插墙 ----
        if stop is None:
            if k == 0:
                # 第 1 轮：按规范在轨迹的随机时刻插固定障碍。
                # 直接在弧长上均匀取一个时刻并现算该点指标，不受事件密度影响。
                cum = _arc_cum(mtraj)
                total = cum[-1] if cum else 0.0
                pick = None
                if total > 1e-9:
                    for _ in range(20):
                        target = rng.uniform(0.15, 0.85) * total
                        i = min(range(len(cum)), key=lambda j: abs(cum[j] - target))
                        got = compute_series(mp, mtraj, prm, idx=[i])
                        if not got or got[0]["invalid"]:
                            continue
                        s0 = got[0]
                        if math.hypot(s0["qx"] - mp.goal[0],
                                      s0["qy"] - mp.goal[1]) <= 1.5:
                            continue
                        pick = s0
                        break
                if pick is None:
                    cand0 = [s for s in series if not s["invalid"] and usable(s)]
                    pick = _pick_by_arc(mtraj, cand0, rng) if cand0 else None
                if pick is not None:
                    L0 = l0 if len_policy == "metric" else l_fix
                    wall, bl = _insert_feasible(mp, pick, L0, prm)
                    if wall is not None:
                        rec["insert_after"] = wall
                        rec["insert_after"]["clearance"] = _r(bl) if bl is not None else None
                        rec["insert_after"]["gap"] = _r(
                            (pick["L_easy"] - wall["L"]) / 2.0 + prm.r_s)
                    else:
                        status, stop = "no_candidate", "no_candidate"
            else:
                wall, bl, rank, used_s = (_try_cands(cands) if cands
                                          else (None, None, 0, None))
                if wall is None and bt_left > 0 and bundle["inserted"]:
                    # 回退重放：撤销上一面墙，改用上一轮的次优候选重插
                    prev = None
                    for r in reversed(bundle["iterations"]):
                        if r.get("insert_after"):
                            prev = r
                            break
                    popped = bundle["inserted"].pop()
                    mp.obstacles.pop()
                    mp._obb.pop()
                    used.pop()
                    pcands = _rank_from((prev or {}).get("series") or [],
                                        ((prev or {}).get("info") or {}).get("mode"))
                    w2, bl2, r2, s2 = _try_cands(pcands, start=1)
                    if w2 is not None:
                        prev["insert_after"] = dict(w2)
                        prev["insert_after"]["clearance"] = _r(bl2) if bl2 is not None else None
                        prev["insert_after"]["gap"] = _r(
                            (s2["L_easy"] - w2["L"]) / 2.0 + prm.r_s)
                        prev["insert_after"]["rank"] = r2
                        prev["bt"] = 1
                        bundle["inserted"].append(prev["insert_after"])
                        used.append((w2["cx"], w2["cy"]))
                        bundle["backtracks"].append({
                            "k": k, "rank": r2,
                            "old_L": _r(popped.get("L")), "new_L": w2["L"]})
                        bt_left -= 1
                        best_min, stag = None, 0   # 撤墙可能让 L* 回升，重置停滞
                        traj = plan(mp)
                        if traj is None:
                            bundle["iterations"].append(
                                {"k": k, "status": "stuck", "stop_reason": "stuck"})
                            bundle["stop_reason"] = "stuck"
                            bundle["stop_k"] = k
                            break
                        continue
                    # 回退失败：恢复原墙
                    mp.add_obstacle(popped["cx"], popped["cy"], popped["angle"],
                                    popped["hl"], popped["ht"])
                    bundle["inserted"].append(popped)
                    used.append((popped["cx"], popped["cy"]))
                if wall is not None:
                    if used_s is not sel:      # 回退到了次优候选，需同步选中标记
                        sel, sel_t = used_s, used_s["t"]
                        rec["series"] = _pack_series(series, sel_t, info)
                        rec["info"]["selected_t"] = _r(sel_t)
                    rec["insert_after"] = wall
                    rec["insert_after"]["clearance"] = _r(bl) if bl is not None else None
                    rec["insert_after"]["gap"] = _r(
                        (used_s["L_easy"] - wall["L"]) / 2.0 + prm.r_s)
                    rec["insert_after"]["rank"] = rank
                    rec["info"]["fallback_rank"] = rank
                else:
                    status, stop = "no_candidate", "no_candidate"
                    rec["status"] = "no_candidate"

            if rec["insert_after"]:
                rec["insert_after"]["k"] = k + 1
                bundle["inserted"].append(rec["insert_after"])
                used.append((rec["insert_after"]["cx"], rec["insert_after"]["cy"]))
            elif k == 0:
                rec["stop_reason"] = "no_candidate"
                stop = "no_candidate"

        bundle["iterations"].append(rec)
        if stop is not None:
            bundle["stop_reason"] = stop
            bundle["stop_k"] = k
            break

        if k + 1 >= iters:
            bundle["stop_reason"] = "max_iters"    # 安全上限，不是研究判据
            bundle["stop_k"] = k
            break
        nxt = plan(mp)
        if nxt is None:
            bundle["iterations"].append({"k": k + 1, "status": "stuck", "n_obs": len(mp.obstacles),
                                         "duration": 0.0, "traj": [], "series": [],
                                         "info": {}, "insert_after": None})
            bundle["stop_reason"] = "stuck"
            bundle["stop_k"] = k + 1
            break
        traj = nxt
    return bundle


if __name__ == "__main__":
    b = run_map("map2_walls", iters=4)
    for it in b["iterations"]:
        print(it["k"], it["status"], "obs=", it["n_obs"], "series=", len(it["series"]),
              "sel=", it["info"].get("selected_t"), "insert=", bool(it["insert_after"]))
    print("stop:", b.get("stop_reason"), "at k=", b.get("stop_k"))
