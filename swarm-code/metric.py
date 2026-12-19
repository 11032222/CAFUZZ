#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""指标实现（对应 metric_spec.md v1.1）。

一次评估 = 轨迹上某一时刻 t 的临界宽度 L*(t)：
  q    <- 当前可见段最远点（三约束：弧长、航向变化≤90°、视线不遮挡）
  墙帧 <- h_q 为 q 处切向，e_q = rot90(h_q)
  t_hit<- 允许减速到 v_min 的到达时间
  y_max<- 扣掉反应延迟后的最大横向位移
  L*_s <- 2·(min(y_max(s), C_avail(s)-u_s) + u_s - r_s)
  L*   <- max_s L*_s（易侧），min_s 为难侧
"""
import math
from dataclasses import dataclass, asdict

INF = float("inf")


@dataclass
class Params:
    r_sense: float = 4.0      # 感知半径
    r_s: float = 0.30         # 安全半径
    a_max: float = 2.6        # 加速度上限
    v_min: float = 0.3        # 最低通过速度
    tau: float = 1.2          # 基础反应延迟
    n: int = 30               # 修正项窗口（帧数；30 Hz 下 30 帧 ≈ 1.0 s，等价旧的 3 个重规划事件）
    a1: float = 0.5           # 反应延迟对 u 的敏感度
    a2: float = 0.5           # 反应延迟对 j 的敏感度
    jerk_max: float = 5.0     # 归一化用
    t_cap: float = 10.0       # t_hit 上限
    y_cap: float = 20.0       # y_max 上限
    l_horizon: float = 5.0    # 自由空间视界
    l_max: float = 8.0        # 插入长度上限
    l_min: float = 0.5
    g_min: float = 0.20       # 插入后单侧保留的最小间隙
    beta: float = 1.0
    p_quantile: float = 0.15
    k_mad: float = 2.5
    w_local: float = 3.0
    t_min_react: float = 0.3
    sense_rate: float = 30.0  # 感知/里程计频率（Hz）；均匀采样步长 = 1/sense_rate
    dense_dt: float = 0.10    # 稠密曲线抽样间隔（仅前端展示，从均匀序列二次抽样）
    # 集群参数
    swarm_size: int = 3
    n_abreast: int = 2        # 设计上需要同时通过的无人机数（不要求 3 机并排）
    d_sep: float = 1.0        # ego-swarm swarm_clearance*2 = 1.0 m（机间中心距目标）

    @property
    def need_swarm(self):
        """插入后全局瓶颈至少需保留的半宽（m）。"""
        return self.r_s + self.g_min + (self.n_abreast - 1) * self.d_sep / 2.0

    def dict(self):
        return asdict(self)


class Traj:
    """位姿序列；a 由中心差分得到。"""

    def __init__(self, t, x, y):
        self.t = list(map(float, t))
        self.x = list(map(float, x))
        self.y = list(map(float, y))
        n = len(t)
        self.vx = [0.0] * n
        self.vy = [0.0] * n
        self.ax = [0.0] * n
        self.ay = [0.0] * n
        for i in range(1, n):
            dt = max(self.t[i] - self.t[i - 1], 1e-6)
            self.vx[i] = (self.x[i] - self.x[i - 1]) / dt
            self.vy[i] = (self.y[i] - self.y[i - 1]) / dt
        if n > 1:
            self.vx[0], self.vy[0] = self.vx[1], self.vy[1]
        for i in range(1, n):
            dt = max(self.t[i] - self.t[i - 1], 1e-6)
            self.ax[i] = (self.vx[i] - self.vx[i - 1]) / dt
            self.ay[i] = (self.vy[i] - self.vy[i - 1]) / dt
        if n > 1:
            self.ax[0], self.ay[0] = self.ax[1], self.ay[1]

    def __len__(self):
        return len(self.t)

    def p(self, i):
        return (self.x[i], self.y[i])

    def v(self, i):
        return (self.vx[i], self.vy[i])


def _unit(v):
    n = math.hypot(v[0], v[1])
    return (v[0] / n, v[1] / n) if n > 1e-9 else (1.0, 0.0)


def _ang(a, b):
    d = a[0] * b[0] + a[1] * b[1]
    return math.acos(max(-1.0, min(1.0, d)))


def _q_vis(mp, tr, i, prm):
    """当前可见段最远点（返回索引与弧长）。"""
    p0 = tr.p(i)
    h0 = _unit(tr.v(i))
    best, best_s, cum = None, 0.0, 0.0
    for j in range(i + 1, len(tr)):
        cum += math.hypot(tr.x[j] - tr.x[j - 1], tr.y[j] - tr.y[j - 1])
        if cum > prm.r_sense:
            break
        if _ang(h0, _unit(tr.v(j))) > math.pi / 2:
            break
        if not mp.los(p0, tr.p(j)):
            break                          # 当前可见段到此为止（§3.0：任一约束不满足就回退）
        best, best_s = j, cum
    return best, best_s


def _brake_time(d, c, prm):
    """允许减速到 v_min 的到达时间；返回 (t_hit, stoppable)。

    c 是接近速度 |v|·cosθ，不是 |v|（§3.2）。
    """
    if c <= 0.0:
        return INF, False
    a = prm.a_max
    stop_possible = d >= c * c / (2 * a)
    if c <= prm.v_min:                     # 已低于通过速度下限
        return d / c, stop_possible
    s_brake = (c * c - prm.v_min ** 2) / (2 * a)
    if d >= s_brake:
        t_hit = (c - prm.v_min) / a + (d - s_brake) / prm.v_min
    else:
        t_hit = (c - math.sqrt(max(c * c - 2 * a * d, 0.0))) / a
    return t_hit, stop_possible


def select_samples(tr, prm=None):
    """均匀采样：按感知频率逐帧取候选（§4.1）。

    EGO 的深度相机与里程计均为 30 Hz，轨迹本身也按 30 Hz 记录，
    因此"每个感知帧一个候选"就等于逐帧取点，无需事件式采样。
    """
    prm = prm or Params()
    if len(tr) < 3:
        return []
    dt = 1.0 / max(float(prm.sense_rate), 1e-6)
    idx, last = [], -1e9
    for i in range(len(tr)):
        if tr.t[i] - last >= dt - 1e-6:
            idx.append(i)
            last = tr.t[i]
    return idx


def compute_series(mp, tr, prm=None, idx=None):
    """返回逐候选点的指标序列（含中间量）。

    idx=None 时按感知频率均匀采样（§4.1）。
    """
    prm = prm or Params()
    n = len(tr)
    if n < 3:
        return []

    if idx is None:
        idx = select_samples(tr, prm)

    # 先算每个候选的 u/j 原料
    raw = []
    for i in idx:
        qj, d = _q_vis(mp, tr, i, prm)
        raw.append({"i": i, "qj": qj, "d": d})

    series = []
    for k, it in enumerate(raw):
        i, qj, d = it["i"], it["qj"], it["d"]
        if qj is None or d < 1e-6:
            continue
        p0 = tr.p(i)
        q = tr.p(qj)
        hq = _unit((tr.x[min(qj + 1, n - 1)] - tr.x[max(qj - 1, 0)],
                    tr.y[min(qj + 1, n - 1)] - tr.y[max(qj - 1, 0)]))
        eq = (-hq[1], hq[0])
        v = tr.v(i)
        v0 = math.hypot(*v)
        chord = _unit((q[0] - p0[0], q[1] - p0[1]))
        theta = _ang(_unit(v), chord)
        c = v0 * math.cos(theta)

        if c <= 0.0:
            t_hit, stoppable = INF, False
        else:
            t_hit, stoppable = _brake_time(d, c, prm)
        t_hit = min(t_hit, prm.t_cap)

        # u：最近 n 个候选的横向加速度占用（相对本帧墙帧）
        u = 0.0
        for kk in range(max(0, k - prm.n + 1), k + 1):
            a_vec = (tr.ax[raw[kk]["i"]], tr.ay[raw[kk]["i"]])
            u = max(u, abs(a_vec[0] * eq[0] + a_vec[1] * eq[1]) / prm.a_max)
        # j：最近 n 个候选的加速度突变
        j = 0.0
        for kk in range(max(1, k - prm.n + 1), k + 1):
            i0, i1 = raw[kk - 1]["i"], raw[kk]["i"]
            dt = max(tr.t[i1] - tr.t[i0], 1e-3)
            dax = tr.ax[i1] - tr.ax[i0]
            day = tr.ay[i1] - tr.ay[i0]
            j = max(j, math.hypot(dax, day) / (dt * prm.jerk_max))
        u, j = min(u, 1.0), min(j, 1.0)

        tau_eff = prm.tau * (1.0 + prm.a1 * u + prm.a2 * j)
        t_m = max(t_hit - tau_eff, 0.0)

        yperp = (p0[0] - q[0]) * eq[0] + (p0[1] - q[1]) * eq[1]
        vperp0 = v[0] * eq[0] + v[1] * eq[1]

        sides = {}
        for side in (1, -1):
            us = side * yperp
            ymax = side * vperp0 * t_m + 0.5 * prm.a_max * t_m * t_m
            ymax = max(-prm.y_cap, min(prm.y_cap, ymax))
            cav = mp.lateral_free(q, eq, side, prm.l_horizon)
            room = cav - us                  # 带符号；越过边界时为负（§3.7）
            reach = min(ymax, room)
            sides[side] = {"us": us, "ymax": ymax, "cav": cav,
                           "room": room, "L": 2.0 * (reach + us - prm.r_s)}

        # p 在 Π 上的投影点若落在真实障碍内，几何无意义（§9.4）
        invalid = mp.solid(q[0] + yperp * eq[0], q[1] + yperp * eq[1])

        se = max(sides, key=lambda s: sides[s]["L"])
        sh = min(sides, key=lambda s: sides[s]["L"])
        flags = []
        if invalid:
            flags.append("INVALID")
        if stoppable:
            flags.append("STOPPABLE")
        if sides[se]["L"] <= 0.0:
            flags.append("NONPOSITIVE")
        # 修正项实际用到的最近 n 帧（只存末尾 6 帧供前端可视化，避免 JSON 膨胀）
        win = []
        for kk in range(max(0, k - 5), k + 1):
            ii = raw[kk]["i"]
            win.append((tr.t[ii], tr.x[ii], tr.y[ii]))
        series.append({
            "t": tr.t[i], "i": i, "x": p0[0], "y": p0[1],
            "qx": q[0], "qy": q[1], "hqx": hq[0], "hqy": hq[1],
            "d": d, "theta": theta,
            "t_hit": t_hit, "tau_eff": tau_eff, "t_m": t_m,
            "u": u, "j": j, "win": win,
            "u": u, "j": j, "yperp": yperp, "vperp0": vperp0,
            "L_easy": sides[se]["L"], "L_hard": sides[sh]["L"],
            "side_easy": se, "cav_easy": sides[se]["cav"],
            "ymax_easy": sides[se]["ymax"], "stoppable": stoppable,
            "invalid": invalid, "flags": flags, "v": v0,
        })
    return series


def _quantile(xs, q):
    if not xs:
        return 0.0
    ys = sorted(xs)
    k = (len(ys) - 1) * q
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return ys[lo] + (ys[hi] - ys[lo]) * (k - lo)


def _mad(xs):
    if not xs:
        return 0.0
    m = _quantile(xs, 0.5)
    return _quantile([abs(x - m) for x in xs], 0.5)


def analyze(series, prm=None):
    """过滤 + 阈值 + 选点。返回 (增强后的序列, 选择信息)。"""
    prm = prm or Params()
    for s in series:
        invalid = bool(s.get("invalid", False))
        s["valid"] = (not invalid
                      and 0.0 < s["L_easy"] < prm.l_max
                      and s["t_hit"] >= s["tau_eff"] + prm.t_min_react)
        s["bind"] = s["cav_easy"] < s["ymax_easy"]      # 自由空间是否绑定
        s["local_min"] = False
        s["prom"] = 0.0

    valid = [s for s in series if s["valid"]]
    tau_scene = _quantile([s["L_easy"] for s in valid], prm.p_quantile) if valid else 0.0
    diffs = [b["L_easy"] - a["L_easy"] for a, b in zip(series, series[1:])]
    eps = max(0.05, 3.0 * _mad(diffs))

    for s in series:
        s["tau_local"] = s["L_easy"]
        if s["valid"]:
            win = [x["L_easy"] for x in valid if abs(x["t"] - s["t"]) <= prm.w_local]
            if len(win) >= 3:
                s["tau_local"] = _quantile(win, 0.5) - prm.k_mad * max(_mad(win), 1e-6)

    for k in range(1, len(series) - 1):
        a, b, c = series[k - 1], series[k], series[k + 1]
        if b["valid"] and a["valid"] and c["valid"] and b["L_easy"] <= a["L_easy"] and b["L_easy"] <= c["L_easy"]:
            b["local_min"] = True
            b["prom"] = min(a["L_easy"], c["L_easy"]) - b["L_easy"]

    cands = [s for s in series if s["valid"] and s["local_min"]
             and s["prom"] >= eps
             and s["L_easy"] < min(tau_scene, s["tau_local"])]
    mode = "local_min"
    if not cands:
        cands = valid
        mode = "fallback_argmin"
    sel = min(cands, key=lambda s: s["L_easy"]) if cands else None

    info = {"tau_scene": tau_scene, "eps": eps, "mode": mode,
            "n_valid": len(valid), "n_total": len(series),
            "selected_t": sel["t"] if sel else None}
    return series, info
