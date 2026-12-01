# 评估器（`run_eval.py`）

> 目的：把「变强了没有」从感觉变成数字。所有策略改动都应该先跑一遍基线、
> 再跑一遍候选，看配对差值的 95% 置信区间是否跨过 0。

---

## 1. 快速使用

```bash
cd biobuzz-sim

# 跑 8 场（约 2.5 分钟 / 4 进程）
python run_eval.py --n 8 --seed 0 --jobs 4

# 跑 32 场基线并存快照（约 9–10 分钟 / 4 进程）
python run_eval.py --n 32 --seed 0 --jobs 4 \
    --out docs/baselines/baseline_v020.json \
    --jsonl logs/baseline_v020.jsonl

# 用一组候选参数做配对比较
python run_eval.py --n 32 --seed 0 --jobs 4 \
    --params my_params.json \
    --compare docs/baselines/baseline_v020.json \
    --out logs/candidate.json
```

图形界面：控制中心「评估器（固定种子）」卡片 → **8 场 / 32 场 / 对比基线**。

---

## 2. 指标

| 指标 | 含义 |
|---|---|
| `win_rate` | 红胜 / 蓝胜 / 平 |
| `red_mean` / `blue_mean` | MATCH 均分 |
| `rp_per_match` | 两队 RP 之和的均值（Table 10‑3） |
| `tips_per_match` | HIVE TIP 总次数 |
| `fouls_per_match` | 犯规扣分之和（目前只自动判 G408 / G410） |
| `stuck_per_match` | 「长时间不推进」段数（见下） |
| `auto_points_mean` | AUTO 阶段得分之和 |
| `flower_points_mean` / `garden_points_mean` | 花 / 花园得分 |
| `match_wall_s_mean` | 单场墙钟耗时 |

### 2.1 `stuck` 的精确口径（重要）

它是**代理指标、上界**，不是严格故障判定：

- 以 0.25 s 采样每台车的位置与携带数；
- 某个「刚好跨过 8 s」的时间窗内，**净位移 < 0.10 m**、携带数没有增加、
  且当时剩余时间 > 20 s → 记 1 次；
- 记完跳整段，避免同一段重复计数。

为什么用**净位移**：卡住的车会按 0.7 s 节奏倒车恢复，来回摆动时**最大**位移
有 0.4–0.6 m，用最大位移会完全漏掉（这正是第一版的问题，实测恒为 0）。

为什么它是上界：`hold`（在站位等队友装满）也是「不移动 + 不捡球」，
同样会被计数。所以看这个数时应该看**变化量**（candidate 比 baseline 少了多少），
而不是绝对值的“20 次就是卡了 20 次”。

---

## 3. 配对比较与置信区间

同一批 seed 分别跑 baseline 与 candidate，逐场求差值 `d_i`，报：

```
mean(d) ± t(0.975, n-1) · sd(d)/√n
```

实现自带 t 临界值表（df 1–30），df > 30 用正态近似 1.96，
**不引入 scipy**。输出长这样：

```
配对比较（candidate − baseline，按 seed 对齐）
  red_score    +2.34  95% CI [-1.87, +6.55]
  rp_total     +0.12  95% CI [-0.35, +0.59]
  ...
  red_score 更好 / 更差 / 持平: 18 / 12 / 2
  配对样本数 n = 32
```

判读规则：**CI 跨 0 就是没证据**，不要因为均值为正就宣布变强。
策略搜索容易对 32 个种子过拟合，正式结论要用另一批留出种子（seed 32–63）。

---

## 4. 基线快照

`docs/baselines/baseline_v020.json` 是 v0.2.0 的锁定基线：

```json
{
  "kind": "biobuzz.eval/1",
  "label": "baseline_v020",
  "created": "2026-12-01T19:...",
  "git": "9c14387",
  "python": "3.14.0",
  "mujoco": "4.0.1",
  "seed0": 0,
  "jobs": 4,
  "params": { "carry_limit": 4, ... },
  "summary": { "n": 32, "red_mean": ..., "win_rate": {...}, ... },
  "matches": [ { "seed": 0, "red": {...}, "blue": {...}, "stuck": ... } ]
}
```

- **逐场明细必须保留**：配对比较靠 `matches[].seed` 对齐，只有 summary 不够。
- 换机器 / 换 MuJoCo 版本后，**必须重跑基线**再对比，否则差值里混了环境差异。
- 快照带 `git` 字段，能追溯是哪一版代码跑出来的。

---

## 5. 参数（`PolicyParams`）

`ScriptedPolicy` 的阈值集中在 `match/params.py::PolicyParams`，
默认值与 v0.2.0 的硬编码值**逐字相同**（`tests/test_policy_params.py` 锁死）。

| 字段 | 默认 | 作用 |
|---|---|---|
| `carry_limit` | 4 | 单车上限（G407） |
| `farm_timeout_s` | 40.0 | farm 太久有球就强制进攻 |
| `force_attack_remaining_s` | 20.0 | 剩这么多秒强制进攻 |
| `park_remaining_s` | 10.0 | 最后这么多秒去停车 |
| `garden_remaining_s` | 12.0 | 最后这么多秒放花园 |
| `garden_max_total` | 8 | 总携带数低于它才放花园 |
| `flower_reach_m` | 0.75 | 距花口多近算「放过了」 |
| `roam_red` / `roam_blue` | (-1.1,-1.2) / (1.1,-1.2) | 无球可捡时的游走点 |

候选文件就是这些字段的子集：

```json
{
  "farm_timeout_s": 30.0,
  "force_attack_remaining_s": 25.0
}
```

未知字段、超范围、`true/false` 当数字都会在加载时报错（带字段名）。

---

## 6. 已知局限

| 局限 | 影响 |
|---|---|
| 只有 32 个种子 | 配对 CI 能压到 ±3 分左右；更大的改动需要加种子 |
| 同参数同时控制两队 | 想看「我方变强 vs 对手不变」需要改成单边替换（TODO） |
| `stuck` 含合法 `hold` | 只能看相对变化，不能当绝对故障数 |
| 犯规只判 G408 / G410 | 其余 G4xx 未实现，`fouls_per_match` 会偏低 |
| 单场墙钟 ~68 s（4 进程时） | 32 场约 9–10 分钟；想更快只能降 `--n` 或用留出种子抽样 |

---

## 7. v0.2.0 基线实测（2026-12-01）

`docs/baselines/baseline_v020.json`，seed 0–31，4 进程，本机 MuJoCo 4.0.1 /
Python 3.14.0，代码 `9c14387`。

| 指标 | 值 |
|---|---|
| 场数 | 32 |
| 红均分 / 蓝均分 | **103.81 / 97.84** |
| 胜率 | 红 **53.1%** / 蓝 46.9% / 平 0% |
| RP / 场（两队合计） | 4.062 |
| TIP / 场（两队合计） | 6.812 |
| 犯规 / 场 | 0.0 |
| 卡死代理 / 场 | 18.09 |
| AUTO 均分（两队合计） | 52.78 |
| 花得分 / 场 | 34.56 |
| 单场墙钟 | 66.4 s |
| 32 场墙钟 | **537 s（8.95 min，4 进程）** |

### 7.1 场地是对称的（有证据了）

按 seed 配对求「红 − 蓝」：

| 量 | 均值 | 95% CI | 结论 |
|---|---|---|---|
| 分差 | +5.97 | [−3.45, +15.39] | **跨 0**，无证据说明红蓝不对称 |
| RP 差 | +0.69 | [−0.47, +1.85] | **跨 0** |

也就是说 53.1% : 46.9% 的胜率差是抽样噪声，不是 180° 对称性 bug。
8 场那次的「精确 50/50」只是巧合 —— 这也是为什么需要 32 场 + CI。

### 7.2 确定性

- 同一 seed 的逐场结果与 `logs/matches_v2b.jsonl`（v0.2.0 记录）**逐场完全一致**；
- `PolicyParams` 重构前后跑同一批 seed，得分逐场完全一致；
- 结果与 `--jobs` 分配无关（每场自带 `default_rng(seed)`）。

### 7.3 验收对照（计划 §9 P0）

| 验收项 | 结果 |
|---|---|
| 32 场可复现 | ✅ 与记录逐场一致 |
| 指标 / CI 正确 | ✅ 34 个纯逻辑用例覆盖 t 表、CI、汇总、卡死窗口 |
| 32 场 ≤ 20 min（4 进程） | ✅ 8.95 min |
| 复现当前 ~50/50 | ✅ 53.1 / 46.9，配对 CI 跨 0 |
