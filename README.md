# BIOBUZZ HIVE Sim

FTC 2025-26 赛季 «BIOBUZZ» 的 HIVE 仿真程序（非官方）。

**作者**：FTC 38361 SESRobotics

仓库：[FTC-BIOBUZZ-SIM-38361](https://github.com/FTC-38361-SESRobotics/FTC-BIOBUZZ-SIM-38361)

> Java AUTO / 双车 / 整场接力：控制中心 `python run_center.py`，或看 [`docs/JAVA_AUTO.md`](docs/JAVA_AUTO.md)。  
> 真车 OpMode（TeamCode / SDK 12）直接进模拟器：见 [`docs/JAVA_SHIM_SDK12.md`](docs/JAVA_SHIM_SDK12.md)。  
> 观赛窗（HUD / 相机 / letterbox）：[`docs/VIEWER.md`](docs/VIEWER.md)。  
> **本机运维控制台**（网页壳 + MuJoCo Renderer 视口）：`python run_ops.py` · [`docs/OPS_DASHBOARD.md`](docs/OPS_DASHBOARD.md)。

## 这是什么

一个能玩的 HIVE 模拟器：往朝上的格子里投花粉和花蜜，攒够载荷 HIVE 就会翻过去；
还有一个 4 台机器人、按 TU09 规则计分的 AI 比赛模式；以及用户 FTC Java OpMode 导入与整场接力。

**🌐 浏览器网页版**：想直接开车练手，双击 [`web/simulator.html`](web/simulator.html) 即玩（单文件、免安装）。
三份模拟器（网页版 / 本引擎 / Java 逻辑测试床）的分工见 [`web/README.md`](web/README.md)。

**📦 免安装 EXE（全家桶）**：不想装 Python？用 PyInstaller 打一个单文件 exe，双击出菜单，
HIVE 沙盒 / AI 比赛 / 网页开车版三合一。打包方法见 [`packaging/launcher.py`](packaging/launcher.py) 文件头，
打好的 exe 放在 `H:\FTC\BIOBUZZ-Sim.exe`（不入 git）。自带 `--smoke` 无窗口自检。

![BIOBUZZ HIVE Sim 运行截图](docs/images/screenshot.png)

## 怎么用

**Windows 下双击 `run.py`**，或者在仓库文件夹里打开命令行：

```bash
python run.py
```

就这样，不用装任何东西（除了 Python 和下面这几个库）。

第一次跑之前装依赖：

```bash
pip install mujoco numpy pyyaml pillow
```

### 打开的窗口

- **左边黑框**：3D 画面。按住左键拖动转视角，滚轮缩放。
- **红色 HIVE / 蓝色 HIVE**：点一下切换你要投哪一边。
- **数量滑条**：一次投几个球。
- **投花粉 / 投花蜜**：把球投进当前选中那边的格子。
- **清空重来**：所有球回原位，HIVE 回正。
- 底部绿字：两边的角度、格子里有多少克球。

窗口可以随便拉大，画面会跟着变清晰。

## 比赛模式（AI vs AI）

```bash
python run_match.py
```

![AI 比赛模式](docs/images/match.png)

4 台机器人（红 A/B、蓝 C/D）自己打完整一场：AUTO 30 s → 换场 8 s → TELEOP 120 s。
按 TU09 Table 10‑2 全量计分：LEAVE / PARK / HIVE TIP / CELL 残留 / FLOWER / GARDEN，
赛末算 RP（SWARM、POLLINATOR 1/2、胜负）。

- 窗口顶部：阶段 / 剩余时间 / 比分 / TIP 数
- 按钮：暂停、重开、1×/2×/4×、全景 / 红 HIVE / 蓝 HIVE / 跟随 A
- **AUTO 程序**：载入 / 校验 / 只跑 AUTO / AUTO + AI / 导出报告
- **对手**：`scripted_v020` / `counter_blocker` / `counter_poacher` / `counter_mix` / `counter_utility`
  —— 换对手会重开一局，底栏实时显示它封了几次站位、抢了几颗球
- 勾选「人机对战(红A)」：麦轮全向（WASD 平移、QE 转向），B 车仍 AI；`` ` `` 看键位；HUD 为 HiveSim 原创面板
- 拖动画面旋转、滚轮缩放、窗口可拉伸

不想开窗口跑批量：

```bash
python run_batch.py --n 20 --seed 0 --out logs/matches.jsonl
```

实现细节、实测数据和设计取舍见 [docs/MATCH.md](docs/MATCH.md)；
策略评估口径与基线见 [docs/EVAL.md](docs/EVAL.md)；
参数搜索与留出验收见 [docs/SEARCH.md](docs/SEARCH.md)。

## 控制中心（一个窗口开全部程序）

```bash
python run_center.py
```

![控制中心](docs/images/control_center.png)

左边是各个入口，右边是统一的输出终端：

| 卡片 | 作用 |
|---|---|
| HIVE 翻转沙盒 | 打开 `run.py` |
| AI 比赛 | 打开 `run_match.py`（可指定 seed） |
| 批量跑分 | 场数 / seed / 进程数 → `run_batch.py` |
| 评估器（固定种子） | 8 场 / 32 场 / 对比基线 → `run_eval.py`，出 95% 置信区间 |
| 参数搜索（P3） | 随机 + 爬山调参，留出种子验收 → `run_search.py` |
| 对手 | `--opponent counter_blocker\|counter_poacher\|counter_mix`（见 [docs/OPPONENTS.md](docs/OPPONENTS.md)） |
| AUTO 程序（上传） | 浏览 / 校验 / 只跑 AUTO / 整场 / 在比赛窗口打开 |
| 运行测试 | `pytest -q` |
| 文档与目录 | 打开文档或直接跳目录 |

顶部有环境检查（缺依赖会标红），底部显示当前根目录。

## 上传你自己的 AUTO 程序

写一份 JSON / YAML 例程，让前 30 s 按你的剧本跑，后 130 s 交回 AI：

```bash
python run_auto.py examples/auto/red_2bot.json --validate          # 只校验
python run_auto.py examples/auto/red_2bot.json --seed 7 --auto-only --json out.json
python run_auto.py examples/auto/red_2bot.json --seed 7 --full     # 整场
```

- 格式是声明式步骤（`drive_to` / `collect` / `shoot_hive` / `park` / `wait` / `stop`）
  + 结束条件 + 超时，加载时全量校验，写错字段会告诉你具体路径。
- **不能**直接运行 FTC 的 Java OpMode / Blocks —— 只解释 JSON/YAML。
- 详细规格、实测出来的坑和报告字段：见 [docs/AUTO_PROGRAMS.md](docs/AUTO_PROGRAMS.md)。

## 历史版本

### v0.8.8

- 网页运维控制台（MuJoCo Renderer 视口）、AUTO v2 双 TIP、花底槽花粉；见 [CHANGELOG.md](CHANGELOG.md)

### v0.8.7

- G304/花园布置合规、底盘航向锁定防翘、分步 DualStarterbotAuto；见 [CHANGELOG.md](CHANGELOG.md)

### v0.8.6

- Ops 大屏、结构可见性、GripForce 轮 CAD、底盘钉高不穿地；见 [CHANGELOG.md](CHANGELOG.md)

### v0.8.5

- 投篮仰角偏好 66° + TIP 阈值 1 g 容差；AutoShoot / DualShoot 再出 LEAVE+TIP ≈26

### v0.8.4

- SDK12 shim 底 + StarterBot 物理回迁、花园可达、web 脱敏、开环 AUTO 重标定

### v0.8.2
- StarterBot：公开 CAD 降面部件、HARDWARE 对照、转换工具

### v0.8.1
- 远程 Java AUTO / GUI / 性能修复合入

### v0.8.0
- 手动麦轮与 AI 同一套底盘；换场刹停；投球高抛，打不进不投
- HIVE 下方四角腿有碰撞，通道人手和 AI 都能过
- 停车不再原地蠕动；整车质量与惯量按公开 FTC 量级

### v0.7.0
- **观赛窗**：共享相机预设、HUD 事件文案、960×640 letterbox（拖窗不拉伸 / 不重建 Renderer）
- **Java AUTO**：双车 `DualShoot`、整场接力、投篮路径门控；控制中心入口对齐
- **HIVE 翻转**：观赛时长 2.5 s（冷却 0.5 s）
- 文档：`docs/VIEWER.md` / `docs/JAVA_AUTO.md` 更新

### v0.6.0
- 可视化修复：蓝 HIVE 轴偏、半透明、Renderer+Tkinter 渲染路径
- Java AUTO 阶段 0–2：共享内存、差速、传感器、出分

### v0.3.0
- **修复**：蓝方 HIVE 按 CAD 核实改为 180° 旋转（旧版是平移复制，红方多 6–9 分）
- **AUTO 程序**：上传 JSON/YAML 例程，只跑 AUTO 或 AUTO + AI，校验/报告/导出
- **控制中心** `run_center.py`：一个窗口开全部程序
- **评估器** `run_eval.py`：固定种子 + 配对 95% CI + 单边替换（head-to-head）
- **参数搜索** `run_search.py`：随机 + 爬山 + 留出验收
- **对手**：威胁建模 + blocker / poacher + 效用重排（M1/M2）
- 206 个测试

### v0.2.0
- 新增 AI 比赛模式：4 台机器人 2v2、AUTO/TELEOP 完整 158 s
- 车-车、车-球真实碰撞；18 in 挡板 + 低底盘，球不会把车顶起来
- TU09 Table 10‑2 全量计分 + RP：LEAVE / PARK / TIP / CELL / FLOWER / GARDEN
- 红蓝按 180° 旋转对称校正，8 场批量胜率 50/50
- 38 个测试；`run_match.py` / `run_batch.py` 新入口

### v0.1.0
- 第一个能用的版本
- 红蓝两个 HIVE，各自独立翻转，可以反复翻
- 花粉（黄）和花蜜（红/蓝）分开投
- 载荷按重量算：8 个花粉或 5 个花蜜触发翻转
