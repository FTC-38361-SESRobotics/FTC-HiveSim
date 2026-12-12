# BIOBUZZ HIVE Sim

FTC **BIOBUZZ** 赛季的非官方 HIVE 仿真。四台机器人、TU09 计分、Java AUTO，外加一个网页运维台。

**FTC 38361 SESRobotics** · [GitHub](https://github.com/FTC-38361-SESRobotics/FTC-BIOBUZZ-SIM-38361) · 当前版本 **0.8.9**

## 开始

```bash
pip install mujoco numpy pyyaml pillow pytest
python run_ops.py
```

浏览器打开 `http://127.0.0.1:8765/`。中间是 MuJoCo 视口，左边切相机和人手座位，右边是比分和四车状态。

| 命令 | 做什么 |
|---|---|
| `python run_ops.py` | 网页运维台（默认入口） |
| `python run_match.py` | 四车 AI 整场，Tk 观赛窗 |
| `python run_center.py` | 一个窗口打开沙盒、批量、评估、AUTO |
| `python run.py` | 只看 HIVE 翻转的沙盒 |
| `python run_ops.py --tk` | 旧版 Tk + OpenGL 观赛窗 |

没有命名网格时会退回简化底盘。网格在 `meshes/named/`，公开仓默认不提交 `*.obj`。

## 0.8.9 里和球有关的事

进球和出球走接触，不再把球钉在车顶或直接写速度。

- 进料辊、飞轮按 CAD 位姿转，只和球碰。
- 车体结构网格也和球碰。和飞轮叠在一起、会把球从侧面挤出去的壳体凸包不参与球碰撞。
- 预装球沿车体中线排开（直径 71 mm，不能左右并排）。
- 飞轮开局就在转速上，领头那颗沿车头方向离开。
- AUTO 走位仍是 0.8.8：开到站位再对准，直线段只许转向然后前进。

格口在大约 1.47 m 高。当前出射偏平，不保证进格。

## 常用入口

**比赛**

```bash
python run_match.py
python run_batch.py --n 20 --seed 0 --out logs/matches.jsonl
```

红 A/B、蓝 C/D。AUTO 30 s，换场 8 s，TELEOP 120 s。人手座位在运维台里开：WASD / QE，Shift 吸球，Space 出手。

**自己的 AUTO**

```bash
python run_auto.py examples/auto/red_2bot.json --validate
python run_auto.py examples/auto/red_2bot.json --seed 7 --auto-only
```

JSON / YAML 步骤，不是直接跑 FTC Java。Java OpMode 见 [docs/JAVA_AUTO.md](docs/JAVA_AUTO.md) 和 [docs/JAVA_SHIM_SDK12.md](docs/JAVA_SHIM_SDK12.md)。

**浏览器单文件**

双击 [web/simulator.html](web/simulator.html)。它和本引擎是两套程序，分工写在 [web/README.md](web/README.md)。

## 文档

| 文档 | 内容 |
|---|---|
| [docs/OPS_DASHBOARD.md](docs/OPS_DASHBOARD.md) | 网页运维台 |
| [docs/MATCH.md](docs/MATCH.md) | 比赛物理与计分 |
| [docs/AUTO_PROGRAMS.md](docs/AUTO_PROGRAMS.md) | AUTO 脚本格式 |
| [docs/JAVA_AUTO.md](docs/JAVA_AUTO.md) | Java 双车 AUTO |
| [docs/VIEWER.md](docs/VIEWER.md) | 观赛窗相机与 HUD |
| [CHANGELOG.md](CHANGELOG.md) | 版本记录 |

## 许可

MIT。场地图和零件外形来自公开规则与 goBILDA 资料，仿真本身不是 FIRST 官方程序。
