# BIOBUZZ HIVE Sim

FTC 2025-26 赛季 «BIOBUZZ» 的 HIVE 仿真程序。

**作者**：FTC 38361

## 这是什么

一个能玩的 HIVE 模拟器：往朝上的格子里投花粉和花蜜，攒够载荷 HIVE 就会翻过去；
还有一个 4 台机器人、按 TU09 规则计分的 AI 比赛模式。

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
- 勾选「玩家接管红队」：WASD 移动 A 车、空格投篮、E 捡球、Q 停车
- 拖动画面旋转、滚轮缩放、窗口可拉伸

不想开窗口跑批量：

```bash
python run_batch.py --n 20 --seed 0 --out logs/matches.jsonl
```

实现细节、实测数据和设计取舍见 [docs/MATCH.md](docs/MATCH.md)。

## 历史版本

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
