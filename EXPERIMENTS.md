# CAFUZZ 实验记录

记录 CAFUZZ 在 EGO 规划器上的 fuzz 实验：协议版本、每批次的配置、结果分布与结论。
指标定义与判停规则见 [metric_spec.md](metric_spec.md)（单机 **v1.1**；集群 3 机适配见 §12 / spec §8.7，v1.2-draft）。

---

## 1. 实验环境

| 项 | 配置 |
|---|---|
| 规划器 | EGO-Planner（真实 ROS episode，每轮独立子进程） |
| ROS | Noetic，roscore + `dpfuzzer` sim/planner launch |
| 地图 | `map2_walls`（简单墙体，起点 (2.3, 8.2) → 终点 (16.9, 1.9)） |
| 执行方式 | `code/run_ego_fuzz.py --map <map> --seed <s>`，父进程纯 Python |
| 结果目录 | `result/<id>.json`（完整记录）、`result/index.json`（前端清单） |
| 前端 | `ControlPannel/`，项目根起 `python3 -m http.server 8000` |

### 标定（超时阈值 = 2 × 清洁地图平均完成时间）

| 地图 | 到达 | 平均完成 | 超时阈值 | 文件 |
|---|---|---|---|---|
| map2_walls | 9/10 | 28.0 s | 56.0 s | `result/baseline_map2_walls.json` |
| map1_empty | 10/10 | 14.5 s | 29.0 s | `result/baseline_map1_empty.json` |

---

## 2. 当前协议（v1.1）

> v1.1（2026-12-16）改动三项，**批次 #1–#10 全部是 v1.0 口径**，与后续结果不能直接比较：
> ① 采样由"感知事件驱动"改为 **30 Hz 均匀采样**（每帧一个候选，取消射线投射事件判定）；
> ② 修正窗口 `n` 由"重规划事件数"改为**帧数**，3 → **30 帧 ≈ 1.0 s**（保持物理时窗等价）；
> ③ 取消同图重放复核，改为**出现即判定**（单次失败即检出），删除 `replay_n/replay_fail_min`。

| 参数 | 值 | 含义 |
|---|---|---|
| `r_s` | 0.30 m | 安全半径 |
| `g_min` | 0.20 m | 可行余量（插入后瓶颈须 ≥ r_s+g_min = 0.50 m） |
| `l0` | 2.0 m | 首轮插墙长度 |
| `l_min` / `l_max` | 0.5 / 8.0 m | 墙长上下限 |
| `beta` | 0.85 | 后续墙长 = β·L_easy |
| `sense_rate` | 30 Hz | 均匀采样步长（深度相机/里程计实测均为 30.0） |
| `n` | 30 帧 | 修正项窗口（≈1.0 s） |
| `dense_dt` | 0.1 s | 前端曲线二次抽样间隔（不重复算指标） |
| `stag_rounds` / `stag_eps` | 3 / 0.05 m | min L* 连续 3 轮下降 <0.05 m 判收敛 |
| 判定口径 | **出现即判定** | 单次失败即 oracle，无重放复核 |
| `iters` | 30 | 轮次安全上限（非研究判据） |
| 障碍预算 | 无 | 只靠 oracle / 收敛 / 无候选停止 |
| 回退策略 | **A~（`--backtrack 2`）** | 已选定，见 §6.4 |

**判停优先级**：oracle（单次确认）→ 无候选 → 障碍预算 → L* 收敛 → 轮次上限。

**可行性门限**：每次插墙后计算全局瓶颈 `bottleneck_clearance`（0.1 m 栅格最大最小通行半径），
若 < r_s+g_min 则二分缩短墙长；失败轮若瓶颈不足则记为 `blocked`（"我们自己堵死"），不计入 oracle。

---

## 3. 实验批次总表

| # | 时间 | 地图 | 次数 | 协议阶段 | 成功 | 发现问题 | 无候选 | 不可行 | 备注 |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 12-11 06:19–06:45 | map2_walls | 3 | 早期集成 | – | 2 | – | – | 无完整判停，验证嵌入可行 |
| 1 | 12-12 00:58–01:24 | map2_walls | 10 | 事件采样 | 1 | 9 | 0 | 0 | 首次 10 seed 基线 |
| 2 | 12-12 01:53–03:04 | map2_walls | 19 | 修 k0 位置偏置 | 0 | 19 | 0 | 0 | 含重跑；首轮改为弧长均匀采样 |
| 3 | 12-12 03:29–03:36 | map1_empty | 10 | 同上 | 0 | 0 | 10 | 0 | 空房间覆盖盲区（预期行为） |
| 4 | 12-12 04:07–04:51 | map2_walls | 11 | 可行性门限 v1（公式上限） | 0 | 4 | 0 | **7** | 公式只约束易侧，仍出现 clearance 0.20–0.46 的不可行图 |
| 5 | 12-12 04:56–05:42 | map2_walls | 10 | 可行性门限 v2（二分收缩） | 2 | 8 | 0 | 0 | 门限生效，blocked 清零 |
| 6 | 12-12 18:20–12-13 01:51 | map2_walls | **100** | **v0.9 最终协议** | 12 | 75 | 13 | 0 | 主实验，见 §4 |
| 7 | 12-13 17:22–12-14 00:48 | map2_walls | **100** | **消融 B 臂：随机选点** | 9 | 72 | 19 | 0 | 与 #6 同 seed 配对，见 §5 |
| 8 | 12-14 16:56–12-15 01:25 | map2_walls | **100** | **消融 C 臂：固定墙长 1.0 m** | 18 | 80 | 2 | 0 | 与 #6/#7 同 seed 配对，见 §5.6 |
| 9 | 12-15 07:23–16:30（约） | map2_walls | **100** | **候选回退 A+（同轮回退，N=8）** | 7 | 88 | 5 | 0 | 见 §6.4 |
| 10 | 12-15 16:10–12-16 00:32 | map2_walls | **100** | **候选回退 A~（上一轮重放，bt=2）** | 14 | 84 | 1 | 0 | 另 1 次基线标定失败；回退触发 9 次/7 seed，见 §6.4 |
| 11 | 12-19 01:34–01:54 | **map2_walls_s3（3机）** | **10** | **集群 A~（v1.2-draft，iters=3）** | 2 | 8 | 0 | 0 | 机间碰撞 2 / 障碍碰撞 5 / timeout 1；见 §12 |

> #2 的 19 次包含修 bug 前的重跑，seed 有重复，仅作过程记录。
> #4 → #5 的对比说明：仅用公式 `L ≤ L*−2r_s−4g_min` 约束不够，必须直接对全局瓶颈做检查。

---

## 4. 主实验：map2_walls × 100（v0.9）

**批次**：2026-12-12 18:16 启动 → 2026-12-13 01:51 结束
**墙钟**：7.52 小时；**平均 4.51 分钟/seed**
**种子**：0–99（seed 28、47 首次因 `roscore did not start` 失败，已自动补跑成功）

### 4.1 结果分布

| 结果 | 次数 | 占比 |
|---|---|---|
| 发现问题（oracle 复核确认） | 75 | 75.0% |
| 成功（L* 收敛，未触发失败） | 12 | 12.0% |
| 无候选 | 13 | 13.0% |
| 不可行（blocked） | 0 | 0% |

### 4.2 迭代与插墙

| 指标 | min | mean | median | max |
|---|---|---|---|---|
| 每 seed 迭代轮数 | 2 | 3.8 | 4 | 9 |
| 每 seed 插墙数 | 1 | 2.4 | 2 | 6 |
| 插入墙长 L (m) | 0.28 | 1.70 | 1.88 | 6.11 |

- 总插墙 **238** 面。
- 抖动（flaky）**46** 轮；重放复核 **75/121** 轮确认失败（其余 46 轮判为抖动后继续）。
- 按结果分组的平均轮数：成功 5.17 轮 > 发现问题 3.76 轮 > 无候选 3.08 轮
  （成功需要连续 3 轮无改善才停，故轮数更多）。

### 4.3 失败类型（75 个确认用例）

| 类型 | 次数 |
|---|---|
| 碰撞 collision | 56 |
| 停滞 immobility | 16 |
| 超时 timeout | 3 |

### 4.4 失败时的瓶颈间隙 clearance（通道净宽 ≈ 2×clearance）

| clearance | 通道净宽 | 次数 |
|---|---|---|
| 0.50–0.63 m | ≈1.0–1.3 m | 45 |
| 0.70–1.06 m | 1.4–2.1 m | 5 |
| 1.20 m | 2.4 m（原始主走廊） | 25 |

统计：min 0.50 / mean 0.76 / median 0.50 / max 1.20 m。
按类型：碰撞 median 0.50，停滞 median 1.05。

### 4.5 结论

1. **可行性门限有效**：100 次中 `blocked` = 0。所有失败均来自规划器自身行为，
   不存在"插墙把物理通路堵死导致的伪失败"。
2. **2/3 的用例真正收窄了通路**：45/75 把瓶颈压到 ≈1.0 m（贴着 g_min 边界）。
3. **1/3 的用例未收窄主走廊**：25/75 失败时全局瓶颈仍为 1.20 m，即原始走廊宽度。
   这类失败由新墙附近的**局部行为**诱发（贴墙端切角碰撞 16、局部极小停滞 8、超时 1），
   而非全局拥堵。若要求用例严格反映"路径被压缩"，建议对 oracle 附加条件：
   失败轮 clearance 须 < 原始走廊宽度（如 ≤1.05 m）。
4. **无候选占 13%**：k0 之后所有采样点 `L_easy ≥ l_max=8 m` 或落入终点 1.5 m 内，
   属该地图 + l_max 的覆盖盲区，非 bug。

---

## 5. 消融实验：A / B / C（2×2 因子的前三臂）

**批次**：2026-12-13 17:22 → 12-14 00:48；**墙钟 7.4 小时**，平均 4.4 分钟/seed
**因子**：位置策略（指标 / 随机）× 墙长策略（β·L* / 固定 1.0 m）
**已完成臂**：A = 指标位置 + β·L*（§4 的 100 次）；B = **随机位置 + β·L***
**控制变量**：同 100 seed、β=0.85、n=3、重放 3/≥2、超时 56 s、可行性门限 0.5 m、判停规则完全一致。
random 臂在 k=0 不消耗随机数，保证与 A 臂同 seed 的首轮插墙完全相同，差异只从 k≥1 开始。

### 5.1 结果分布

| 结果 | A（指标选点） | B（随机选点） |
|---|---|---|
| 发现问题 | 75（75.0%） | 72（72.0%） |
| 成功 | 12（12.0%） | 9（9.0%） |
| 无候选 | 13（13.0%） | **19（19.0%）** |
| 不可行 | 0 | 0 |

检出率 95% CI：A [65.7, 82.5]，B [62.5, 79.9]，区间大幅重叠。

### 5.2 累积检出率 vs 墙数 N

| N | A | B | 差 |
|---|---|---|---|
| 1 | 0.230 | 0.190 | +0.040 |
| 2 | 0.430 | 0.460 | −0.030 |
| 3 | 0.660 | 0.630 | +0.030 |
| 4 | 0.710 | 0.710 | 0.000 |
| 5 | 0.740 | 0.720 | +0.020 |
| 6 | 0.750 | 0.720 | +0.030 |

配对 McNemar：N=1..6 的 p 值 0.57 / 0.76 / 0.74 / 1.00 / 0.87 / 0.74，**均不显著**；AUC 0.647 vs 0.631。

### 5.3 累积检出率 vs 累计插入长度 T

| T (m) | A | B | 差 | McNemar p |
|---|---|---|---|---|
| 3 | 0.320 | 0.200 | +0.120 | 0.058 |
| 4 | 0.460 | 0.250 | +0.210 | **0.0019** |
| 5 | 0.580 | 0.320 | +0.260 | **0.0002** |
| 6 | 0.600 | 0.420 | +0.180 | **0.0079** |
| 8 | 0.690 | 0.510 | +0.180 | **0.0079** |

### 5.4 关键机制：随机选点会把墙拉长

| 指标 | A | B |
|---|---|---|
| 单面墙长 mean / median | 1.70 / 1.88 m | **2.68** / 2.00 m |
| 墙长 > 3 m 占比 | 5.0% | **26.8%** |
| 每 seed 累计插入长度 mean | 4.05 m | 6.19 m |
| oracle 内 全局拥堵 / 局部扰动 | 50 / 25（67%） | 57 / 15（**79%**） |

原因：随机点多数落在开阔区，该处 `L_easy` 大，`β·L_easy` 自然给出长墙；指标选点专门挑窄口，`L_easy` 小，短墙就够。B 用多 58% 的材料，检出总量却略低。

### 5.5 结论

1. **等墙数下指标没有显著优势**（75% vs 72%，全部 N 的 p>0.5）。只看"用几面墙"会得出"指标没用"的错误结论。
2. **等材料下指标显著更优**（T=4–8 m 全部 p<0.01，最大差 26 个百分点）。指标的真正价值是**单位材料效率**：在对的位置用短墙卡住窄口。
3. **随机选点更容易撞上不可行位置**：无候选率 13% → 19%。
4. **B 的检出更偏"全局拥堵"**（79% vs 67%）：A 有 1/3 的增量来自"局部扰动"类失败（贴墙切角、局部极小），这类用例的说服力弱于真正压窄主通路。

> 注意：§5.2 的等墙数对比混入了墙长差异（B 平均长 58%），因此 C 臂（指标位置 + 固定 1.0 m）与 D 臂（随机位置 + 固定 1.0 m）是补齐因果链的必要控制——固定墙长后"墙数"与"材料"成正比，位置效应才能干净分离。

### 5.6 C 臂（指标位置 + 固定 1.0 m）

**批次**：2026-12-14 16:56 → 12-15 01:25，**8.5 小时**，5.1 分钟/seed（比 A/B 慢 13%，短墙需更多轮次）
**控制变量**：与 A/B 同 100 seed，仅把 `L = β·L_easy` 换成固定 1.0 m（k0 也是 1.0 m），可行性收缩与判停不变。

| 结果 | 次数 | 占比 |
|---|---|---|
| 发现问题 | **80** | **80.0%**（CI 71.1–86.7） |
| 成功 | 18 | 18.0% |
| 无候选 | **2** | **2.0%** |
| 不可行 | 0 | 0% |

**三臂汇总**

| 指标 | A（指标+β·L*） | B（随机+β·L*） | C（指标+固定 1.0） |
|---|---|---|---|
| 检出率 | 75.0% | 72.0% | **80.0%** |
| 无候选率 | 13.0% | 19.0% | **2.0%** |
| 平均迭代 / 插墙 | 3.84 / 2.38 | 3.78 / 2.31 | 4.36 / 2.72 |
| 每 seed 累计材料 | 4.05 m | 6.19 m | **2.70 m** |
| 单墙长 mean（>3 m 占比） | 1.70（5.0%） | 2.68（26.8%） | 0.99（0%） |
| 抖动轮 | 46 | 47 | 64 |
| 全局拥堵 / 局部扰动 | 50 / 25 | 57 / 15 | 56 / 24 |

**累积检出率 vs 墙数 N**

| N | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| A | .230 | .430 | .660 | .710 | .740 | .750 |
| B | .190 | .460 | .630 | .710 | .720 | .720 |
| C | .190 | .430 | .640 | **.760** | **.790** | **.800** |

**累积检出率 vs 累计长度 T**

| T (m) | 2 | 3 | 4 | 5 | 6 | 8 |
|---|---|---|---|---|---|---|
| A | .230 | .320 | .460 | .580 | .600 | .690 |
| B | .190 | .200 | .250 | .320 | .420 | .510 |
| C | **.430** | **.640** | **.760** | **.790** | .800 | .800 |

两两 McNemar（同 seed）：**等墙数全部不显著**（p=0.27–1.0）；**等材料差异极显著**——A-C 在 T=4/5/6 m 的 p 分别 7.3e-5 / 0.0031 / 0.0045，B-C 在 T=4–8 m 全部 p<1e-6。AUC：C 0.674 > A 0.647 > B 0.631。

**机制**：窄口处 `L_easy` 很小（如 1.2 m 走廊 → L_easy≈0.6），A 的 `0.85·L_easy≈0.51` 会留下约 0.35 m 单侧间隙，EGO 刚好能挤过去；C 的固定 1.0 m 直接把窄口封死，只留全局绕行路（门限保证 ≥0.5 m）。而在开阔区 C 只插 1.0 m，不浪费材料。所以 C 用 **2.70 m** 就超过 A 用 4.05 m 的检出率。

### 5.7 结论（C 臂后的修正）

1. **材料效率排序：C > A > B**，且等材料下 C 对 A 显著（p<0.005）、B 对 A/C 全面劣势（p<1e-6）。
2. **`β=0.85` 是次优设定**：在窄口"刚好留出 r_s"反而给规划器留了可挤过的缝；真正有效的是"决策性封死窄口 + 别在开阔区浪费材料"。
3. **等墙数三臂仍无显著差异**，说明"每轮加一面墙"这个预算口径掩盖了策略差异，论文里必须用材料（累计墙长）作主横轴。
4. C 的无候选率仅 2%，且抖动轮最多（64），提示短墙触发的碰撞更容易复现不稳定，复核机制不能省。

> D 臂（随机位置 + 固定 1.0 m）跑完后，2×2 才闭合：C−D 给出固定长度下的位置效应，(A−B)−(C−D) 给出交互项。

---

## 6. 候选回退策略（A+ / A~）

### 6.1 动机

A 臂 100 次中的 13 次 `no_candidate`，有 **11 次并不是"没有候选"**：停止时池中仍有 16–40 个 valid 候选点，
只是"最窄的那个点"插不进去（`_insert_feasible` 把墙长二分开到 0.2 m，仍使全局瓶颈 < 0.50 m）。
真正候选池为空的只有 2 次。

因此有两条修复路径：**在当前轮往下试**（A+），或**回退到上一轮换一个落点**（A~）。

### 6.2 A+：同轮候选回退

| 项 | 说明 |
|---|---|
| 触发 | 本轮候选按 `(local_min 优先, L_easy 升序)` 排序，第 1 名不可行 |
| 动作 | 依次尝试第 2 … N 名，第一个可行者插入；**墙数 +1** |
| 参数 | `--fallback-candidates N`（0 = 关闭；实验用 8） |
| 记录 | `insert_after.rank`、`insert_after.mode` |
| 优点 | 零额外 episode，实现简单 |
| 缺点 | 修复点常落在开阔区（离线检查中修复点 `L_easy` 中位数 3.08 m），墙偏长；"墙数预算"被修复污染 |

### 6.3 A~：上一轮回退重放

| 项 | 说明 |
|---|---|
| 触发 | 同轮排名前 N 名全部不可行 |
| 动作 | 撤销第 k−1 面墙 → 地图回到该轮插墙前 → **复用该轮已存的 `series`（此时仍然有效）** → 从当时第 2 名起试插 → 成功则替换上一轮 `insert_after` 并标 `bt=1` |
| 关键 | **不需要额外 episode**：回退后的地图与被复用 series 的地图状态一致 |
| 墙数 | 保持"墙 = 轮次"，预算口径干净 |
| 参数 | `--backtrack N`（每 campaign 最多回退次数；实验用 2） |

护栏：

1. 回退次数上限 `--backtrack`，防止反复替换同一面墙；
2. 回退成功后重置 `best_min / stag`，避免"撤墙导致 L* 回升"被误判为收敛；
3. `payload.backtracks` 记录每次回退（k、rank、旧墙长、新墙长）；
4. 全部候选失败则恢复原墙，按 `no_candidate` 结束。

### 6.4 已跑结果

| 指标 | A（基线，原 100 次） | A+（100 次） | A~（100 次，已完成） |
|---|---|---|---|
| 发现问题 | 75.0% | **88.0%** | 84.0% |
| 成功（预算内收敛） | 12.0% | 7.0% | 14.0% |
| 无候选 | **13.0%** | 5.0% | **1.0%** |
| 基线标定失败 | 0 | 0 | 1.0%（seed 未计入分母时 84/99=84.8%） |
| 平均墙数 | 2.38 | 2.48 | 2.60 |
| 平均材料 | 4.05 m | 4.31 m | 4.19 m |
| 平均轮数 | 3.85 | 4.13 | 4.28 |
| 回退触发 | – | 0（A+ 无回退概念） | 9 次 / 7 个 seed（26、78 各 2 次） |

检出率 95% Wilson 区间：A 75% [65.7, 82.5]、A+ 88% [80.2, 93.0]、A~ 84% [75.6, 89.9]。

结论：

- **A+ 把无候选从 13% 压到 5%**，材料只多 6%（不是靠插长墙换来的）；检出率 +13 点，z=2.37、**p=0.018，显著**。
- **A~ 把无候选从 13% 压到 1%**（几乎消除死路），但代价是"预算内收敛"从 12% 升到 14%、轮数 4.28、墙数 2.60——回退把"卡死"变成了"继续正常探索，但预算内没再找到 bug"。
- **A+ 与 A~ 检出率差 4 点，z=0.82、p=0.42，不足以区分**（符合 §6.6 判定口径）。两者取舍看口径：
  - 目的为**"少死路"**（避免 `no_candidate` 这种不可解释终止）→ 选 **A~**；
  - 目的为**"单位预算最高检出"** → 选 **A+**（墙数 2.48 vs 2.60，材料相近）。
- ⚠️ A~ 的"等预算公平性"更好：其墙数 ≈ 轮数（回退不新增墙），而 A+ 在同轮反复试落点会**虚增墙数预算**。因此**等墙数检出率必须用 A~ 口径**。
- ⚠️ 磁盘重算的 A 臂为 79/13/8（非文档的 75/12/13）：控制重跑覆盖了原 `no_candidate` 记录，见 §6.5。**对比一律以上表文档基线为准**。

> ### ✅ 选定：A~（`--backtrack 2`）
> 2026-12-16 决定：后续协议默认采用 **A~**。理由：`no_candidate` 13% → **1%**，是唯一位移进入个位数的方案；A+ 与 A~ 检出率差 4 点、`p=0.42` 不显著，故按"墙数预算口径干净"取舍而非按检出率；且只有 A~ 能做等墙数/等材料累积曲线。
> 接受代价：`converged` 12% → 14%（回退把"卡死"变成"继续探索但预算内没找到 bug"）。
> 标记落点：[metric_spec.md](metric_spec.md) §5.6.2 末尾、本文件 §2 参数表。

### 6.5 关键方法学警告：同 seed 结果不可复现

用**原始 A**（`--fallback-candidates 0 --backtrack 0`）重跑 5 个原 `no_candidate` 种子（2/14/15/26/48）：

| 结果 | 数量 |
|---|---|
| 变为 oracle | **4** |
| 变为成功（收敛） | 1 |
| 仍为无候选 | **0** |

说明 **EGO 每次规划的轨迹不同**，`no_candidate` 是随机事件，不是种子的固有属性。由此：

1. ❌ 不能用"预选问题种子"来评估修复策略（早期 5-seed 对照结论作废）；
2. ⚠️ 同 seed 配对 McNemar 只能作**参考**，不能作为唯一判据；
3. ✅ 主结论必须基于 100 seed 的**总量分布**；
4. 📌 论文/报告需注明：单 seed 结果不可复现，只保证分布可比。

### 6.6 判定口径

| 层级 | 指标 |
|---|---|
| 主 | 100 seed 检出率、无候选率、复核确认率（抖动后仍失败的比例） |
| 次 | 等墙数 / 等材料累积曲线、平均墙数、材料总量、轮数 |
| 补充 | 回退触发次数与分布（是否集中在少数种子） |

若 A+ 与 A~ 差异 < 5 个百分点且置信区间重叠，应明确写"**不足以区分**"，不硬选赢家。

---

## 7. 实验设计总览

### 7.1 四臂 2×2 因子消融

因子：**位置策略**（指标选点 / 随机选点）× **墙长策略**（β·L_easy / 固定 1.0 m）。

| 臂 | 位置 | 墙长 | 状态 | 批次 |
|---|---|---|---|---|
| **A** | 指标（L_easy 最小 / 局部极小） | β·L_easy（β=0.85） | ✅ 100 次完成 | #6 |
| **B** | 随机（弧长均匀 15–85%） | β·L_easy | ✅ 100 次完成 | #7 |
| **C** | 指标 | 固定 1.0 m | ✅ 100 次完成 | #8 |
| **D** | 随机 | 固定 1.0 m | ⬜ 待跑 | – |

待 D 完成后可算：位置主效应（C−D）、长度主效应（A−C / B−D）、交互项 `(A−B)−(C−D)`。

### 7.2 共同控制变量

同 100 seed（0–99）、`β=0.85`、`n=3`、重放 3 次/≥2 确认、超时 56 s、
可行性门限 `r_s+g_min=0.50 m`、终点 1.5 m 排除、已用点 1.5 m 间距、轮次上限 30、判停规则完全一致。

random 臂在 k=0 不消耗随机数，保证与 A 臂同 seed 的首轮插墙完全一致（配对前提；但因 §6.5，配对仅作参考）。

### 7.3 指标与横轴

| 类型 | 指标 |
|---|---|
| 主 | 累积检出率 vs **墙数 N**、vs **累计插入长度 T**（双横轴，材料为主横轴） |
| 次 | 失败类型分布、全局拥堵占比、抖动轮、`blocked`、无候选率 |
| 效率 | 每 seed 墙数 / 材料 / 轮数；检出 per episode |

统计：Wilson 置信区间；AUC（bootstrap CI）；McNemar（同 seed，参考用）；KM 生存曲线（墙数到首次失败）。

### 7.4 规模与算力规划

| 规模 | 位置 | 说明 |
|---|---|---|
| 100 seed / 臂 | **本机** | 单臂 4.5–5.5 min/seed，约 8–9 小时；适合快速迭代 |
| 500–1000 seed / 臂 | **云服务器** | 单线程约 40–90 小时；建议多容器按 seed 分片并行 |

单进程内每轮起独立 `roscore` + Gazebo，**不建议同机多进程并行**（端口与 CPU 冲突）；
云上应以"一容器一进程 + 按 seed 区间分片"的方式扩缩。

### 7.5 后续扩展（按优先级）

| 实验 | 目的 | 改动 |
|---|---|---|
| **β=1.0** | 规范策略 A：尺度不变的"封死"（`L=L*`），检验 C 的增益是否只是越界封死 | 仅 CLI 参数 |
| **L_fix 扫描** `{0.4, 0.6, 1.0, 1.5, 2.5}` | 判断 1.0 m 是否被这张图"调"出来的 | 仅 CLI 参数 |
| **多尺度地图**（走廊 1.4 / 2.4 / 3.6 m） | 证明自适应（尺度不变）跨地图更稳；宽图需同步放大 `l_horizon` / `l_max` | 需生成地图 |
| **`t_min_react` 扫描** `{0, 0.3, 0.6, 1.0}` | 判断该门槛是否只是几何筛子（静态插墙下不可辨识） | 需暴露 CLI 参数 |
| **动态注入**（墙在飞行中途出现） | 真正测 reaction time，为跨规划器标定 | 需改 `ego_episode.py` 的发布时序 |

---

## 8. 迁移到云服务器

小规模（≈100 seed）仍在本机跑；大规模（≥500）建议按以下清单迁移。

### 8.1 依赖

| 项 | 说明 |
|---|---|
| ROS | Noetic（`/opt/ros/noetic/setup.bash`） |
| EGO | `~/ego-planner/devel/setup.bash` |
| 仿真/规划器 | `~/dpfuzzer_ws/devel/setup.bash --extend`（包已 vendor 进 `third_party/dpfuzzer`，见下方构建步骤） |
| 点云 | `map3_maze` 需要 `third_party/dpfuzzer_repo/RQ1/src/type1/map.npy`（已入库，22196×3 float64）；`map2_walls` 纯 OBB 不需要 |
| Python | 3.8+，仅标准库 + numpy（无额外 pip 依赖） |
| 镜像 | ego-planner 的 cmake 编译是上云主要时间成本，**镜像内预编好**，不要每次重编 |

**DPFuzzer 依赖已 vendor 进仓库**（`third_party/`，无公开 artifact 可拉）：

| 路径 | 内容 |
|---|---|
| `third_party/dpfuzzer/` | catkin 包：`package.xml` / `CMakeLists.txt` / `scripts/`（含 `EgoPlannerExecutor` 所在的 `dp_executor.py`，及其依赖 `dp_detector.py` / `dp_scenario.py`）/ `launch/`（`sim.launch`→`simulator.xml`、`planner.launch`→`advanced_param.xml`） |
| `third_party/dpfuzzer_repo/RQ1/src/type1/map.npy` | RQ1 type1 迷宫点云 |

代码里写死了两个绝对路径（`~/dpfuzzer_ws/src/dpfuzzer/scripts`、`~/dpfuzzer_repo/RQ1/src/type1/map.npy`），
所以云上用**软链**把 vendor 内容挂到这两个位置即可，**无需改代码**：

```bash
# 在 CAFUZZ 仓库根目录执行
mkdir -p ~/dpfuzzer_ws/src ~/dpfuzzer_repo/RQ1/src/type1
ln -sfn "$(pwd)/third_party/dpfuzzer" ~/dpfuzzer_ws/src/dpfuzzer
ln -sfn "$(pwd)/third_party/dpfuzzer_repo/RQ1/src/type1/map.npy" \
        ~/dpfuzzer_repo/RQ1/src/type1/map.npy

# 构建 catkin 包（dpfuzzer 是纯 Python + launch，编译很快）
source /opt/ros/noetic/setup.bash
source ~/ego-planner/devel/setup.bash
cd ~/dpfuzzer_ws && catkin_make
```

> ego-planner 本体**不在本仓库**，走公开仓库 ZJU-FAST-Lab/ego-planner 克隆并编译到 `~/ego-planner`；
> 只有 dpfuzzer 与点云是无公开地址、必须随仓库分发的部分。

### 8.2 启动前检查

```bash
source /opt/ros/noetic/setup.bash
source ~/ego-planner/devel/setup.bash
source ~/dpfuzzer_ws/devel/setup.bash --extend
export ROS_LOG_DIR=/tmp/cafuzz_ros_log ROS_HOME=/tmp/cafuzz_ros_home
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"
```

### 8.3 迁移与续跑

1. **标定文件不能直接搬**：`timeout = 2 × 清洁地图均值` 是墙钟量，**换机器必须重标定**（上云第一件事跑 `--calibrate 10`），并把新标定文件随批次冻结。
2. **断点续跑**：批量脚本按 `result/seed/` 是否已有该 seed 的记录跳过；重跑单 seed 前先删除旧记录，避免 dedup 混入不同配置。
3. **结果回传**：只需 `result/*.json` + `result/index.json`（前端依赖 index 的 `id/seed/arm/outcome` 字段）。
4. **版本冻结**：每批记录 `git rev-parse HEAD`、`metric_spec.md` 版本号、CLI 全量参数、标定文件、镜像 tag。

### 8.4 分片并行

- 方式：`worker_i` 只跑 `seed ≡ i (mod W)`，每个 seed 只由 1 个 worker 产出（避免重复覆盖）。
- 冲突：多进程共享 `ROS_MASTER_URI` 会互相抢占，务必各自独立 `ROS_HOME` 与端口（代码已用随机端口 `-p <port>`）。
- **不要超配**：原则 **1 worker : 2 vCPU**。`timeout` 是墙钟量，CPU 争抢会制造**假 timeout / 假 blocked**，污染结论。
- 汇总：各分片产出 `result/*.json` 后合并到同一目录，再跑一次索引重建（`resultio.rebuild_index`）。

### 8.5 实测资源与选型（2026-12-16 实测）

单 worker（1 个 campaign 正在跑时采样）：

| 项 | 实测 |
|---|---|
| 峰值内存 | **553 MB**（20 进程：roscore/rosmaster + 2×roslaunch + ego_planner + traj_server + waypoint_generator + 仿真 + 驱动） |
| CPU | **0.21–0.37 核**，突发 < 1 核 |
| 单 seed | 墙钟 ~5 min，其中 CPU 仅 ~75 s（实时仿真，主频影响很小） |
| 磁盘 | 每 run **0.44–0.49 MB**（v1.1 实测）；`/tmp/cafuzz_ego` ~130 KB/episode 需定期清 |

| 配置 | 并行 worker | 100 seed/批 | 1000 seed |
|---|---|---|---|
| 2C/4G | 2 | ~4.2 h | ~1.8 天 |
| **4C/8G** | **4** | **~2.1 h** | **~0.9 天** |
| 8C/16G | 8 | ~1 h | ~0.4 天（争抢风险↑） |

**结论：4C/8G 按量计费，跑 1–2 天即可收完所有臂**；不需要 GPU，系统盘 40 G 足够。
完整要求（含一致性约束）见 [metric_spec.md](metric_spec.md) §8.6。

---

## 9. 已知问题与后续

- [x] 前端已按"失败轮瓶颈 ≤ 原图瓶颈 − 0.10 m"标注「全局拥堵」（其余 oracle 不标记）；
      判定只做展示，未改变 oracle 触发条件。100 次主实验：75 个 oracle 中 50 个全局拥堵、25 个局部扰动。
- [ ] 空地图（map1_empty）在当前 `l_max=8 m` 下 k0 后必然无候选；如需覆盖空旷场景，
      需提高 `l_max` 或增加"从无障碍处起墙"的策略。
- [ ] `metric_spec.md` 变更后需按 changelog 要求重跑 §8 三项检验（尚未补做）。
- [x] 前端已支持 campaign 级结果徽标（成功 / 发现问题 / 不可行 / 无候选）。
- [x] 消融 C 臂（指标位置 + 固定 1.0 m）已完成（批次 #8，检出 80%）。
- [ ] **消融 D 臂（随机位置 + 固定 1.0 m）待跑**，用于闭合 2×2 并计算位置主效应与交互项。
- [x] 候选回退 A+ 已完成 100 次（无候选 13% → 5%，检出 88%）；**A~ 已完成 100 次（无候选 13% → 1%，检出 84%）**，二者检出率差异不显著（p=0.42）。
- [ ] **同 seed 不可复现**：EGO 每次轨迹不同，单 seed 结果不能作为案例证据；需用总量口径定论（§6.5），A+/A~ 已按此口径给出结论。
- [ ] **封死动作越界问题**：C 臂固定 1.0 m 在 `L_easy<1.0` 处留下的间隙 < `r_s`，超出规范最激进策略（`L=L*`）。需用 β=1.0 对照确认其增益来源。

v1.1 协议变更（2026-12-16）：

- [x] **采样简化为 30 Hz 均匀采样**：实测 `sensing_rate / rate_odom / estimation_rate` 全为 30.0，轨迹本身 30 Hz（中位 dt 0.0333 s）；删除可见栅格/射线投射事件判定，单轮候选点 ~100 → ~450–570。
- [x] **修正窗口按帧重标定**：`n` 3 → 30 帧（≈1.0 s），保持物理时窗等价；`win` 仅保留末尾 6 帧避免 JSON 膨胀。
- [x] **出现即判定**：取消同图重放复核，删除 `replay_n / replay_fail_min` 与 `verify` 字段；单 seed 少 3 个 episode，成本约降一半。
- [x] **A~ 选定为默认回退策略**（见 §6.4 标记）。
- [x] 冒烟验证：`seed 101`，`series=453/566`，k=1 单次失败即 `stop=oracle`，产物正常。
- [ ] **明天（12-17）本机跑 D 臂 100 seed**（`--pos-policy random --len-policy fixed --l-fix 1.0`），注意该批次是 **v1.1 口径**，与 #6–#10 的 v1.0 数据**不可直接比较**；若要与 B/C 做 2×2，需在云端用 v1.1 重跑 B/C。
- [ ] **云端 1000 seed 实验**：A~ + v1.1，配置与依赖见 §8，上云首件事是重标定。
- [ ] v1.1 变更后按 changelog 要求重跑 §8 三项检验（corridor/maze 场景）。
- [ ] 单次判定假阳性率标定：取消复核后需用 ≥30 次清洁重放估计偶发失败率，作为检出率上界修正（spec §12 第 8 条）。

---

## 10. 复现命令

```bash
# 标定（写 result/baseline_<map>.json，超时 = 2×均值）
cd code && python3 run_ego_fuzz.py --map map2_walls --calibrate 10

# 单次 campaign（使用标定超时）
cd code && python3 run_ego_fuzz.py --map map2_walls --seed 0

# 批量 N 个 seed（sandbox 下需重定向 ROS 日志，否则 ~/.ros 只读会报 PermissionError）
export ROS_LOG_DIR=/tmp/cafuzz_ros_log ROS_HOME=/tmp/cafuzz_ros_home
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"

# 消融臂：B=随机位置+β·L*，C=指标位置+固定1.0m，D=随机位置+固定1.0m
python3 run_ego_fuzz.py --map map2_walls --seed $s --pos-policy random
python3 run_ego_fuzz.py --map map2_walls --seed $s --len-policy fixed --l-fix 1.0
python3 run_ego_fuzz.py --map map2_walls --seed $s --pos-policy random --len-policy fixed --l-fix 1.0
# v1.1 口径的 D 臂（含选定的 A~ 回退）
python3 run_ego_fuzz.py --map map2_walls --seed $s --pos-policy random --len-policy fixed --l-fix 1.0 --backtrack 2
for s in $(seq 0 99); do python3 run_ego_fuzz.py --map map2_walls --seed $s; done

# 候选回退：A+=同轮往下试（N=8），A~=上一轮重放（最多 2 次）
python3 run_ego_fuzz.py --map map2_walls --seed $s --fallback-candidates 8
python3 run_ego_fuzz.py --map map2_walls --seed $s --backtrack 2
# 两批连跑（前一批结束后自动开始）
for s in $(seq 0 99); do python3 run_ego_fuzz.py --map map2_walls --seed $s --fallback-candidates 8; done
for s in $(seq 0 99); do python3 run_ego_fuzz.py --map map2_walls --seed $s --backtrack 2; done

# 前端
cd .. && python3 -m http.server 8000   # 打开 http://localhost:8000/ControlPannel/
```

---

## 11. 批次记录模板

新增实验时追加到 §3 总表，并在下方补一节：

```markdown
### 批次 #N：<地图> × <次数>（<协议/改动>）

- 时间：
- 参数差异：
- 结果：成功 x / 发现问题 y / 无候选 z / 不可行 w
- 关键指标：
- 结论：
```

---

## 12. 集群适配（3 机 EGO-Swarm，v1.2-draft）

### 12.1 设计与实现

- **地图** `map-swarm/map2_walls_s3.json`：沿用 `map2_walls` 的 S 弯与两道竖墙；第一道墙改为 `cy=6.55, hl=3.45`（贴顶），`bottleneck_clearance` 1.20 → **1.50 m**（与第二道门一致）；3 机三角形队形（边长 1.2 m、朝向 +x）：
  - D0 start (2.993, 8.200) → goal (17.593, 1.900)
  - D1 start (1.954, 8.800) → goal (16.554, 2.500)
  - D2 start (1.954, 7.600) → goal (16.554, 1.300)
- **代码** `swarm-code/`（`code/` 的完整独立副本，不 import 单机代码）：
  - `swarm_episode.py`：3 机子进程执行器（私有 roscore、3 机 simulator/planner launch、共享 `/map_generator/global_cloud`、每机独立 `pcl_render_node` + `GridMap`、每机独立 odom `/drone_<i>_visual_slam/odom`）；
  - `swarm_adapter.py`：父进程 `SwarmPlanner`；
  - `swarm_fuzz.py`：三机序列联合排序、`need_swarm` 门限、A~ 回退与 k=0 重抽；
  - `run_swarm_fuzz.py`：CLI（`--calibrate`、`--iters`、`--backtrack` 默认 2、`--clearance` 默认 0.30）。
- **指标口径**（spec §8.7）：每机 30 Hz 独立算 `L*(t)`；联合排序 key `(local_min 优先, L_easy, drone_id, t, idx)`；`min_L` 为三机联合最小；`need_swarm = r_s+g_min+(n_abreast−1)·d_sep/2 = 1.0 m`（`n_abreast=2, d_sep=1.0`，来自 EGO-Swarm `swarm_clearance*2`）；
- **失败判定**：静态碰撞 0.15 m（`dp_detector.py` 默认）；机间碰撞 0.30 m（`dp_swarm_executor.py clearance` 默认）；任意一架失败即 oracle，失败即停；机间碰撞单列 `oracle_kind=drone_drone_collision`；到达机悬停并继续参与机间距离检查直到全部到达；
- **回退**：无候选 → 撤销上一面墙 → 复用上一轮三机序列 → 从 `rank+1` 扫描次优可行候选；k=0 随机墙被撤时在 clean-map 三机序列/轨迹上**重抽随机墙**（不新增 episode）；联合池为空/全不可行才 `no_candidate`；
- **前端**：`ControlPannel/swarm.html`（三机 L*(t) 曲线、联合/分机信息、迭代列表、运行历史、三机轨迹/插入墙）；`ControlPannel/index.html` 头部新增“集群 (3机)”入口；
- **结果**：`result-swarm/`（`resultio.py` 的集群副本，索引 `result-swarm/index.json`；`.gitignore` 仅保留 baseline）。

### 12.2 clean-map 标定（真实 EGO-Swarm）

| 地图 | 次数 | 全部到达 | 平均完成 | 超时阈值 | min_swarm_distance | min_distance | 文件 |
|---|---|---|---|---|---|---|---|
| map2_walls_s3 | 1 | 1/1 | 38.5 s | 76.9 s | 0.767 m | 0.169 m | `result-swarm/baseline_map2_walls_s3.json` |

> 注意：`min_distance=0.169 m` 接近静态碰撞阈值 0.15 m，clean baseline 存在偶发碰撞风险；正式批量前需补跑 `--calibrate 10` 检查基线失败率。

### 12.3 10 seed 小规模测试（`--iters 3 --backtrack 2`）

运行时间：2026-12-19 01:34–01:54（本机时间）。10 个 seed 最终结果（每 seed 取最新一份；seed 6/7 因 k=0 随机墙重抽修复重跑，seed 4 因回退墙 `k` 字段修复重跑）：

| seed | 结局 | 停止轮 | 插入墙数 | 迭代数 | 失败类型 | 失败机 | 最大轮时长 |
|---|---|---|---|---|---|---|---|
| 0 | oracle | k=2 | 2 | 3 | `drone_drone_collision` | D0,D1 | 54.6 s |
| 1 | oracle | k=1 | 1 | 2 | `obstacle_collision` | D1 | 25.4 s |
| 2 | oracle | k=2 | 2 | 3 | `timeout` | D0 | 77.5 s |
| 3 | oracle | k=1 | 1 | 2 | `obstacle_collision` | D1 | 31.6 s |
| 4 | oracle | k=1 | 1 | 2 | `drone_drone_collision` | D0,D1 | 26.8 s |
| 5 | max_iters | k=2 | 3 | 3 | – | – | 49.7 s |
| 6 | max_iters | k=2 | 3 | 3 | – | – | 36.0 s |
| 7 | oracle | k=2 | 2 | 3 | `obstacle_collision` | D0 | 35.1 s |
| 8 | oracle | k=1 | 1 | 2 | `obstacle_collision` | D2 | 37.3 s |
| 9 | oracle | k=1 | 1 | 2 | `obstacle_collision` | D0 | 31.6 s |

汇总（n=10）：

- **发现问题 8/10（80%）**，`max_iters` 2/10（20%），`no_candidate` 0，`blocked` 0，`baseline_failed` 0；
- oracle 细分：`obstacle_collision` **5**、`drone_drone_collision` **2**、`timeout` **1**；
- 平均插入墙数 1.70，平均迭代数 2.50，平均最大轮时长 40.6 s；最终 10 个 seed 中 A~ 回退触发 0 次（种子大多在 k≤2 已 oracle/到达上限；早期探索性 seed 4 曾观测到 1 次 k=0 重抽回退）；
- 标定 clean baseline 各次 `min_swarm_distance` 在 **0.404–0.770 m** 之间（都大于 0.30 m 机间碰撞阈值，但低于 ego-swarm 优化器的 1.0 m 软目标）；静态 `min_distance` 在 seed 4 早期标定中曾为 0.169 m（接近 0.15 m 阈值），clean baseline 仍存在偶发碰撞风险。

**观察与限制**：

1. 小规模仅 3 轮上限，`max_iters` 2 个 seed 不能说明收敛性；检出率 80% 与单机 100-seed 的 75–88% **不可直接比较**（iters、地图、失败判据均不同）；
2. 初始实现中 k=0 随机墙若一次抽到不可行点就直接 `no_candidate`（seed 6/7），已修为**重抽最多 40 次**直到插入成功，修复后 seed 6 变为 `max_iters`、seed 7 变为 `oracle`；
3. 2 个 `drone_drone_collision` 中有 1 个发生在 seed 0 的 k=2（D1 已到达悬停，D0 后到碰撞），验证了“到达机悬停参与机间距离检查”的判据有效，也提示需进一步确认 EGO-Swarm 到达后是否仍向其他机广播轨迹；
4. seed 2 的 `timeout` 轮时长 77.5 s 超过标定阈值 76.9 s，临界超时可能受并发两个 worker 的调度影响（本轮 10 seed 曾用 3 个并行 worker 跑）；
5. 下一步：用 `--calibrate 10` 重建 3 机基线分布；正式实验建议 100 seed × 30 轮、单机串行/每机 1 worker 以保持墙钟判定一致性，并重跑 v1.1 三项检验的集群版本。

### 12.4 复现命令

```bash
cd swarm-code
export ROS_LOG_DIR=/tmp/cafuzz_ros_log ROS_HOME=/tmp/cafuzz_ros_home
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"

# 3 机标定（写 ../result-swarm/baseline_map2_walls_s3.json）
python3 run_swarm_fuzz.py --map map2_walls_s3 --calibrate 10

# 10 seed 小规模
for s in $(seq 0 9); do
  python3 run_swarm_fuzz.py --map map2_walls_s3 --seed $s --iters 5 --backtrack 2
done

# 前端
cd .. && python3 -m http.server 8000
# 单机 http://localhost:8000/ControlPannel/index.html
# 集群 http://localhost:8000/ControlPannel/swarm.html
```
