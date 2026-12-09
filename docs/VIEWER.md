# 观赛窗说明（2026-12-05）

## 入口

| 入口 | 时长 | 说明 |
|---|---|---|
| `run_match.py` / 控制中心「AI 比赛」 | 158 s | 全场观赛：HUD、预设相机、墙钟 1× |
| `run_java_auto_view.py --mode auto-only` | 30 s | Java AUTO |
| `run_java_auto_view.py --mode full` | 158 s | Java AUTO + TELEOP（内置 AI，可选手动接管） |

## 操作

- **P / ESC**：暂停 / 继续  
- **+/-**（比赛窗）：调速  
- **1–8**：相机预设（全景 / 红蓝 HIVE / 俯视 / 跟 A–D）  
- **0**：重置轨道缩放  
- 左键拖拽轨道、滚轮缩放  
- 画面固定 **960×640（3:2）**，窗口变化时 **letterbox**（不拉伸变形）；拖窗不重建 Renderer  
- **`** 或 **H**：MANUAL V1 键位表  

### 人机对战（`run_match` 勾选「人机」· Java 观赛窗 `--mode full` 下拉里选座位）

**座位**：关 / 红 A / 蓝 C / 红 A+B（`human_seats.resolve_seat`）。仅 **TELEOP** 段生效；AUTO 仍跑 Java 或 AI。  
红双车时副驾用 **IJKL** + **U/O**（与主驾 WASD 分离）。

键位对齐 [BIOBUZZ Simulator / turtle-sim](https://turtle-sim.com/) **MANUAL V1**（与 `web/simulator.html` BindDefs 同语义）。

| 输入 | 作用 |
|---|---|
| **W / S** | 前进 / 后退 |
| **A / D** | 左移 / 右移（麦轮全向） |
| **Q / E** | 左转 / 右转 |
| **SHIFT / J** | INTAKE（追最近球） |
| **K / CTRL** | OUTTAKE（车尾吐球） |
| **SPACE** | SHOOT（辅助去站位投篮） |
| **X** | FORCE FIRE（放宽对准直接出手） |
| **L / Y** | FLOWER ARM（去花口） |
| **B** | TURRET LOCK（无驾驶输入时自动对准 HIVE） |
| **N / M** | AIM WHEN LOCKED |
| **F** | 跟随 A 车相机 |
| **C** | 循环相机预设 |
| **Z** | 隐藏/显示驾驶员 HUD |
| **G** | AIM MAP（HIVE 格口 / 站位环 + 预瞄弹道弧） |
| **R** | 重开本局 |
| 手柄（可选 XInput） | 左摇杆前进+转向，右摇杆 X 微调 |

左上角驾驶员面板参考 turtle-sim RUCKUS HUD：载弹点、状态徽章、对准、飞轮 EST、tip%。  
Java 观赛窗 TELEOP 段复用同一 HUD、预瞄弧与 AIM MAP 叠加（`render_rgb` overlays）。

尚未实现（等模型/物理阶段）：真飞轮能量耦合、炮台机构动力学。  
底盘平移已按麦轮全向（运动学）；轮-地真滚子接触仍用简化球轮视觉。

## 模块

- `gui/camera.py` — 共享轨道相机与预设  
- `gui/theme.py` / `gui/hud.py` — 色板与事件文案  
- `gui/match_view.py` — 主观赛壳（墙钟追赶 + HUD）  
- `gui/manual_binds.py` — MANUAL V1 键位  
- `gui/driver_panel.py` — 驾驶员面板 + 键位浮层  
- `gui/gamepad.py` — 可选 XInput 读轴  
- `match/actions.py` — `drive` 速度指令  
