# 上传 AUTO 程序（`biobuzz.auto/1`）

> **先说清楚支持什么**：本仿真只解释**声明式的 JSON / YAML 例程**。
> 它**不能**直接运行 FTC 的 Java OpMode、OnBot Java 或 Blocks 程序 ——
> 那些是 Java 字节码，和这里的 Python + MuJoCo 没有互操作层。
> 想要复杂逻辑，等 Python 插件功能（`--allow-python`）；本版只做 JSON/YAML。

---

## 1. 三分钟上手

```bash
cd biobuzz-sim

# 1) 只校验，不跑（写错字段马上能看到是哪一条）
python run_auto.py examples/auto/red_2bot.json --validate

# 2) 只跑 AUTO 那 30 s，并给出 JSON 报告
python run_auto.py examples/auto/red_2bot.json --seed 7 --auto-only --json out.json

# 3) 跑完整场：前 30 s 用你的程序，换场 + 后 130 s 交回 AI
python run_auto.py examples/auto/red_2bot.json --seed 7 --full

# 4) 顺便和内置 AI 的 AUTO 分对比
python run_auto.py examples/auto/red_2bot.json --seed 7 --auto-only --baseline
```

上传的程序只控制**一个联盟**，另一个联盟始终由内置 AI 操作。

---

## 2. 文件结构

```json
{
  "schema": "biobuzz.auto/1",
  "name": "red_2bot_one_tip",
  "description": "可选，写给自己看",
  "alliance": "red",
  "on_timeout": "next",
  "robots": {
    "A": { "steps": [ ... ] },
    "B": { "steps": [ ... ] }
  }
}
```

| 字段 | 必填 | 说明 |
|---|---|---|
| `schema` | ✅ | 必须**完全等于** `biobuzz.auto/1` |
| `name` | ✅ | 非空字符串，报告里用它标识程序 |
| `alliance` | ✅ | `red` 或 `blue` |
| `on_timeout` | ❌ | `next`（默认，跳过该步继续）/ `fail`（报错并让该车停住） |
| `robots` | ✅ | 键必须是**本联盟**的车：红 `A`/`B`，蓝 `C`/`D`；至少一台 |
| `description` | ❌ | 字符串 |

**未知字段一律报错**，不做静默忽略 —— 打错一个字母会直接告诉你路径。

---

## 3. 步骤（step）

```json
{"do": "drive_to", "x": -0.62, "y": 1.30, "until": "arrived", "timeout": 2.5}
```

| 字段 | 说明 |
|---|---|
| `do` | 动作，见下表 |
| `until` | 结束条件，省略时按动作取默认值 |
| `timeout` | 超时秒数，`0.1–30`；省略时按动作取默认值 |
| `note` | 可选注释，不影响运行 |

### 3.1 动作

| `do` | 参数 | 语义 | 默认 `until` | 默认 `timeout` |
|---|---|---|---|---|
| `drive_to` | `x`, `y`（米，场地中心原点） | 去绝对坐标 | `arrived` | 4 s |
| `collect` | `kind`（见 3.3） | 追最近的可捡球 | `never` | 5 s |
| `shoot_hive` | — | 去本联盟朝上格的站位并发射，直到没球 | `carried==0` | 6 s |
| `park` | — | 去本联盟 LOADING ZONE | `arrived` | 5 s |
| `wait` | `seconds`（0–30） | 原地等 | `elapsed>=seconds` | 5 s |
| `stop` | — | 永久 idle，程序结束 | `never` | 1 s |

坐标范围 ±1.79 m（`rules.FIELD_HALF_M`）。

### 3.2 条件（`until`）

| 写法 | 语义 |
|---|---|
| `arrived` | 到目标点 ≤ 0.25 m |
| `carried>=N` | 携带数 ≥ N |
| `carried==0` | 携带数 = 0（`shoot_hive` 打空用） |
| `elapsed>=S` | 本步开始后 ≥ S 秒 |
| `never` | 永不满足，只靠 `timeout` 结束 |

**条件在步开始时如果已经成立，这一步会立刻完成**（不执行动作）。
例如车已满载时 `collect until carried>=4` 会瞬间跳过 —— 写程序时要留意。

### 3.3 `collect` 的 `kind`

| 值 | 抓什么 |
|---|---|
| `pollen` | `POLLEN` |
| `own_nectar` | 本联盟的 `NECTAR_<alliance>` |
| `nectar` | 同上（对手的花蜜永远不抓） |
| `any`（默认） | `POLLEN` + 本联盟 `NECTAR` |

> **G408 安全默认**：对手的 NECTAR 在任何 `kind` 下都不会被认领。
> 这是硬编码的保护，避免上传程序一上来就吃 MAJOR FOUL。

---

## 4. 两台车怎么协作

- 每台车**独立步进**，互不阻塞；一台车卡住不会拖住另一台。
- 两台车共用一张**认领表**：不会同时追同一颗球。
- `shoot_hive` 给每台车分配**不同的站位**（沿格口方向错开 0.6 m）。
- 需要真正的时间同步（“等队友到了再一起射”），本版做不到，等 Python 插件。

---

## 5. 别踩的坑（都是实测出来的）

### 5.1 AUTO 30 s 只够一次双车齐射

- 同联盟两车**共用 0.62 s 的出手间隔**（`executor.FIRE_INTERVAL`，防止抢格口）。
- 两车各打 4 个 = 8 个球，光出手就要 `8 × 0.62 ≈ 5 s`，加上走位和对准，
  实测**打空 4 球约需 5–10 s**。
- 所以 `shoot_hive` 的 `timeout` 给 **12–15 s**，不要照搬直觉的 5 s，
  否则你会看到一堆 `timeout` 事件、球还没打完就被跳过。

### 5.2 8 个花粉才翻转，单车上限 4 个

- 翻转阈值 199.2 g = 8 × 花粉（24.9 g）。
- G407 控制上限 4 个/车。所以必须：**打空 → 再捡 4 个 → 双车齐射**。
- 内置 AI 的 AUTO 分基线也就是 **26 分**（LEAVE 6 + TIP 20，1 次翻转）。
  你的程序要证明更强，得在这个数上做出增量。

### 5.3 HIVE 翻转后站位会换边

翻转把 `up_cell` 换到另一侧，站位跟着跳到场地对面（约 3 m）。
解释器**在步开始时锁定站位**，所以正在进行的 `shoot_hive` 不会被拽走；
但**下一步**的 `shoot_hive` 会用新站位 —— 这是对的，别以为站位写错了。

### 5.4 AUTO 阶段没有花和花园

FLOWER 要等最后 60 s（G410），GARDEN / CELL 残留是赛末结算。
所以 AUTO 语言**故意不提供**放花 / 放花园动作。30 s 之后交给 AI。

---

## 6. 报告长什么样

`--json out.json` 写出：

```json
{
  "auto": {
    "ok": true,
    "program": "red_2bot_one_tip",
    "fingerprint": "9ac80e578bfd2002",
    "seed": 7,
    "alliance": "red",
    "mode": "auto_only",
    "auto_time_s": 30.0,
    "auto_points": 26,
    "breakdown": {"leave": 2, "leave_points": 6,
                  "park": 0, "park_points": 0,
                  "tips": 1, "tip_points": 20},
    "events": [ {"t": 13.4, "phase": "AUTO", "alliance": "red",
                 "kind": "tip", "points": 20, "detail": "HIVE TIP"} ],
    "errors": [],
    "steps": {"A": {"step": 3, "total_steps": 3, "finished": true,
                    "failed": false, "error": ""}},
    "program_events": [ {"t": 5.6, "robot": "A", "kind": "done",
                         "step": 0, "detail": "shoot_hive ..."} ]
  },
  "match": { "...": "整场结果（--full 才有意义）" }
}
```

- `fingerprint`：程序内容的 16 位摘要；同程序 + 同 seed ⇒ 同结果，便于对比。
- `program_events`：每步开始 / 完成 / 超时 / 报错的时间线，排查就靠它。
- `errors`：非空时返回码是 `3`。

退出码：`0` 正常 / `2` 文件不合法或读不到 / `3` 运行期有错误。

---

## 7. 校验规则一览

加载时就拒绝（返回码 2，**不启动比赛**）：

- `schema` 不是 `biobuzz.auto/1`；
- `alliance` 不是 `red`/`blue`；
- `robots` 的键不是本联盟的车（红队写 `C` 会报 `wrong_alliance_robot`）；
- 坐标超出 ±1.79 m；`timeout` 不在 0.1–30 s；`seconds` 不在 (0, 30]；
- `index` 不在 0–3；
- 单台车步数 > 100 或 `steps` 为空；
- 未知字段、未知动作、动作不接受的参数（`park` 写 `x` 会报 `unknown_param`）；
- `until` 解析不了；`collect.kind` 不在允许值内；
- JSON/YAML 语法错误（带行列号）。

所有问题**一次性全部报告**，每条都带 `path`（如 `robots.A.steps[2].x`）。

---

## 8. 安全

- JSON 用 `json.loads`，YAML 用 `yaml.safe_load`；**绝不 `eval`/`exec`**。
- 解释器只产出 8 种合法 `Action`，非法动作在加载期就被拦掉
  （`Action.__post_init__` 会 raise，所以不能靠运行时兜底）。
- `on_timeout: fail` 只让**那台车**停住并记录错误，不会让模拟器崩溃。

---

## 9. 当前限制

| 限制 | 说明 |
|---|---|
| 不支持 Java OpMode / Blocks | 只解释 JSON/YAML |
| 无 Python 插件 | 计划中的 `--allow-python`（子进程 + 超时）还没做 |
| 两车无时间同步 | 各自步进，不能“等队友” |
| 无 `hold` | AUTO 语言没有“去站位等”的动作 |
| AUTO 阶段的对手行为 | 固定为内置 `ScriptedPolicy` |
