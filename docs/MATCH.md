# 比赛模式（AI vs AI）— 实现说明与实测

> 2026-11-29。代码在 `src/biobuzz_sim/match/`，入口 `run_match.py`。
> 沙盒（`run.py`）行为完全不变。

---

## 1. 怎么跑

```bash
# 可视化：AI 对 AI，可 2×/4× 加速
python run_match.py

# 可视化 + 上传的 AUTO 程序 + 反应式对手
python run_match.py --auto examples/auto/red_2bot.json --mode full \
                    --opponent counter_blocker

# 控制中心（一个窗口开全部程序）
python run_center.py

# 无窗口批量（每场一行 JSONL）
python run_batch.py --n 20 --seed 0 --out logs/matches.jsonl

# 只跑前 60 秒（调试用）
python run_batch.py --n 10 --seconds 60
```

窗口底部的「对手」下拉框可以在 `scripted_v020` / `counter_blocker` /
`counter_poacher` / `counter_mix` / `counter_utility` 之间切换，
换对手会自动重开一局；右侧实时显示它封了几次站位、抢了几颗球。
细节见 [OPPONENTS.md](OPPONENTS.md)。

---

## 2. 一场比赛是什么

| 项 | 值 |
|---|---|
| 机器人 | 红 A/B、蓝 C/D，共 4 台简化底盘（18 in 级） |
| 时序 | AUTO 30 s → 换场 8 s → TELEOP 120 s，共 158 s |
| 每车容量 | 4 个元素（`control_limit`，吸球上限） |
| 计分 | Table 10‑2 全量（LEAVE / PARK / TIP / CELL / FLOWER / GARDEN）+ RP |
| 翻转阈值 | 199.2 g（8 花粉 / 5 花蜜），沿用既有固定动画 |

**单台车永远翻不了**：4 个花粉只有 99.6 g < 199.2 g。所以 AI 的核心行为是
「两台都装满 4 个 → 一起去同一个 HIVE 的朝上格投篮」。

### 2.1 规则（v2，TU09）

| 得分项 | AUTO | TELEOP | 判定（手册 §10.5） |
|---|---|---|---|
| LEAVE | 3 | — | AUTO 结束时不再接触围墙 |
| PARK | 5 | 5 | 机器人至少部分在 LOADING ZONE |
| HIVE TIP | 20 | 20 | 从一个稳定位翻到另一个 + 阻尼器接触框架（§10.5.1） |
| CELL 残留 | — | 2 / 个 | 赛末朝上 CELL 里的 POLLEN/NECTAR |
| FLOWER 底部 NECTAR | — | 5 / 花 | 该花最低 NECTAR 的颜色 |
| FLOWER owned | — | 2 / 个 | 最高 NECTAR 的颜色拥有该花；花内所有元素都算它的 |
| GARDEN | — | 1 / 个 | 球至少部分在 GARDEN；按 GARDEN 颜色记给对应联盟 |

**RP（Table 10‑3，All Other Events）**：

| RP | 条件 |
|---|---|
| SWARM | LEAVE + PARK 合计 ≥ 16 分 |
| POLLINATOR 1 | TIP ≥ 4 |
| POLLINATOR 2 | TIP ≥ 7 |
| WIN / TIE | 3 / 1 |

**区域坐标（CAD 胶带实测，场地中心原点）**：

| 区域 | 红 | 蓝 |
|---|---|---|
| LOADING ZONE（23×11 in） | x −1.781..−1.501, y −1.184..−0.607（西南） | x 1.501..1.781, y 0.607..1.184（东北） |
| GARDEN（23×2 in） | 西北角 x −1.781..−1.204, y 1.730..1.781 | 东南角 x 1.204..1.781, y −1.781..−1.730 |

- FLOWER 开口中心：(0.59, 1.73)、(1.73, −0.59)、(−1.73, 0.59)、(−0.59, −1.73)；
  scoring volume 为 z 0.30–0.58 m 的环形带，按“至少部分在带内”判定（§10.5.2）。
- G410：NECTAR 只能在最后 60 s 进花；AI 策略等到 T−60 才去放花。
- 犯规分值：MINOR +5 / MAJOR +20 给对方（Table 10‑4）；当前只提供 `add_foul` 接口，
  没有自动判罚（裁判行为不进仿真）。
- 手册没有给固定 TIP 阈值，199.2 g 是队伍标定值（沿用 v1）。

---

## 3. 架构

```
MatchRunner（runner.py，158 s 主循环）
├── MatchClock（clock.py）        阶段 / 剩余时间 / T-60 NECTAR 解锁
├── Scoreboard（scoring.py）      事件流 → 总分（AUTO/TELEOP 分账）
├── rules.py                      Table 10‑2 / RP / 区域 / 花所有权
├── ScriptedPolicy ×2（policies.py） Observation → Action（每方 5 Hz）
├── TeamCoordinator（策略内部）    分球、站位、装满才进攻
├── RobotExecutor ×4（executor.py） A* + 纯跟踪 + 吸球 + 解析弹道
└── MjMatch（physics/mj_match.py） 物理 / 翻转状态机 / 球 / 回收
```

- 策略只看 `Observation`（时间、比分、双方位姿、携带、格内载荷、可捡球），
  不直接读 MuJoCo；以后可以换到 2.5D 战术层做批量评估。
- 控制 20 Hz（`POLICY_DT = 0.2`），物理 240 Hz；执行器每步跑。
- 吸球是运动学吸附（0.38 m 内、未满 4 个），与真机 intake 的抽象一致。
- 车-球、车-车是真实碰撞；平移由轮速伺服驱动。
- 偏航是**运动学角速度**（球轮没有真实 45° 滚子，靠力矩原地转会翘头/跳）。
- 投篮是解析弹道（和沙盒 `drop()` 同一套解算），**不是**飞轮物理。

### 动作

| Action | 行为 |
|---|---|
| `collect(ball)` | 追最近且未被队友认领的球，靠近后吸球 |
| `goto(x,y)` | A* 到点 |
| `hold(stance)` | 装满但队友没满：去站位等，不投 |
| `shoot(stance)` | 去站位、对准格口、按 0.62 s 间隔出手 |
| `idle` | 停住 |

---

## 4. 为此修掉的物理/导航问题（都有实测依据）

| 问题 | 现象 | 修法 |
|---|---|---|
| 死代码里没有机器人 | `build()` 整段注释，`self.robots` 恒空 | 加 `with_robots=True`，`build_simple_robot` + 执行器索引 |
| 全车共用 `our_cfg` | 质量/速度对不上 | `MjRobot.cfg` 每车一份（质量 10.5 kg） |
| 侧向力推不动 | 球轮是 y 轴铰链，横向 40 N 完全不动 | 执行器改成「先转向、再前进」，`vy` 不参与驱动 |
| 质心力控把车顶起来 | 四轮变一轮着地、轮子空转，整场死锁 | 驱动改走轮速伺服（受力在接地点） |
| 原地转抬头/跳 | 力矩转向把车头顶起 5–30 cm（z 0.16→0.2–0.49） | 偏航改运动学角速度（≤2.5 rad/s）；平移/球/车碰撞仍真实物理 |
| 球把车顶起来 | 球在底盘/轮下，车被架住、失去抓地 | 低底盘 + 18 in 挡板 + 麦轮收在挡板内；顶球时车体只抬 **0.2 mm**（有测试） |
| 车-车穿模 | 两台车直接互相穿过去 | 打开车-车刚体碰撞（掩码 16/21）+ 软件排斥；实测最小车间距 0.41–0.46 m |
| 导航把路线规划到框架腿上 | `collision_parts.json` 漏掉稀疏的框架腿 | 占用图改用 `collision_voxel.json`，并按 z 过滤（只标 0–0.32 m） |
| 体素里有「幽灵墙」 | 场地中央有错位的 perimeter 碰撞盒 | 跳过 `cat=perimeter`（真围墙由四面墙 geom 承担） |
| 纯跟踪切角撞框架 | 平滑后的路径穿障碍 | 不做路径平滑；直接用 A* 栅格点 |
| 卡死不会自救 | 顶着框架/球堆不动 | 1 s 没位移 → 倒车 0.7 s 重新规划 |
| 追够不到的球 | AI 一直站在 HIVE 底下（球在 CELL 里） | 观测里过滤「在 CELL 内 / 在障碍栅格里」的球 |
| 单帧耗时 3 ms | 每帧按 body 线性扫描 joint 地址 + 240 Hz 扫 56 球 | 缓存 qpos/qvel 地址；载荷扫描降到 20 Hz；`pure_pursuit` 向量化 |

---

## 5. 实测数据（本机，Ryzen 7 8845HS / Radeon 780M）

| 项 | 结果 |
|---|---|
| headless 整场（158 s） | 27–37 s（含 4 车 + 56 球的完整物理） |
| 同 seed 确定性 | 两次 15 s 的比分 / TIP / 事件完全一致 |
| GUI 渲染 | 960×640，4 车，49.8 fps；1.66× 实时 |
| 批量用时 | 8 场共 227.5 s（约 28 s/场，单进程） |
| 自对弈 v2（seed=7 / 3 / 11 / 5） | 105:91、68:99、121:100、97:126（红蓝 2:2） |
| 批量 8 场 v2（seed 0–7） | 红均 100.8 / 蓝均 106.2；7.0 TIP/场（双方合计）；RP 4.12/场；胜率 50% / 50% |
| 球进格 | 从站位连投 8 球可触发 1 次 TIP；整场 TIP 5–7 次/方 |
| 球顶车 | 主动撞球：车体 z 只抬 0.2 mm；球被挡板推开 |
| 测试 | 新增 23 个比赛/规则用例；全套 38 个用例通过（pytest -q） |

---

## 6. 关键参数在哪

| 参数 | 位置 | 现值 |
|---|---|---|
| 出手间隔 | `match/executor.py` `FIRE_INTERVAL` | 0.62 s |
| 出手仰角 | `SHOT_PITCH_DEG` | 70° |
| 出手散布 | `AIM_SIGMA_DEG` | 0.8° |
| 吸球半径 | `PICKUP_R` | 0.38 m |
| 站位误差 / 对准误差 | `STANCE_TOL` / `AIM_TOL_DEG` | 0.30 m / 9° |
| 决策频率 | `match/runner.py` `POLICY_DT` | 0.2 s |
| 导航半径 | `physics/nav.py` `ROBOT_R` | 0.24 m |
| 挡板外沿 / 底边离地 | `physics/robot_model.py` `skirt_half` / `skirt_bottom` | 0.2286 m（18 in）/ 2.2 cm |
| 底盘离地 | `chassis_bottom` | 3.5 cm |
| 偏航角速度上限 | `physics/mj_match.py` `_apply_mecanum` | 2.5 rad/s |
| 场地/时序 | `config/physics_config.yaml` `match:` | 30 / 8 / 120 s |
| 得分表 / RP / 区域 | `match/rules.py` | Table 10‑2 / 10‑3；LOADING/GARDEN 胶带实测 |
| 花 scoring volume | `rules.FLOWER_SCORING_Z` | z 0.30–0.58 m（上环与中环之间） |

---

## 7. 已知限制 / 下一步

- **规则到 Table 10‑2 全量**；判罚实现了 G408（不捡对手 NECTAR）和 G410（T−60 前 NECTAR 入花 → MAJOR +20），其余 G4xx 没有自动裁判。
- 花/花园是“运动学放置”（球放到筒内现有球顶/花园地面），不是从机器人机构里真实推出。
- 初始 5 个 NECTAR 在手册里属于 ALLIANCE AREA（场外），sim 里作为场内自由球近似。
- 红蓝偏差已修：LOADING ZONE/起始位按 180° 旋转对称（红西南、蓝东北），8 场 50/50。
- **投篮是解析弹道**：命中率靠 `AIM_SIGMA_DEG` 与出手几何，不是飞轮物理；
  Phase 4 可换真飞轮（`_shoot()` 还在，只是未启用）。
- **偏航是运动学**：轮子没有真实 45° 滚子，力矩原地转会翘头；平移、球/车碰撞是真实物理。
- 车-球/车-车都有碰撞，最小车间距 0.41–0.46 m，不会互相穿模。
- **玩家开车（v0.7+）**：`Action("drive", vx=, wz=)` 机体系速度；比赛窗 WASD
  按住开车、空格/E 为辅助 shoot/collect、可选 XInput 手柄。球轮阶段无侧移。
  详见 [`VIEWER.md`](VIEWER.md)。
- **AI 还不会防守/抢花**：目前是「装满→喂 HIVE」的稳健基线，适合先验证比赛闭环。
- 批量目前单进程顺序跑；`--jobs` 已支持多进程，但 Windows 下每个进程会各自建一次世界。
