# 观赛窗说明（2026-12-05）

## 入口

| 入口 | 时长 | 说明 |
|---|---|---|
| `run_match.py` / 控制中心「AI 比赛」 | 158 s | 全场观赛：HUD、预设相机、墙钟 1× |
| `run_java_auto_view.py --mode auto-only` | 30 s | Java AUTO |
| `run_java_auto_view.py --mode full` | 158 s | Java AUTO + TELEOP 内置 AI |

## 操作

- **P**：暂停 / 继续  
- **+/-**（比赛窗）：调速  
- **1–8**：相机预设（全景 / 红蓝 HIVE / 俯视 / 跟 A–D）  
- 左键拖拽轨道、滚轮缩放  
- 画面固定 **960×640（3:2）**，窗口变化时 **letterbox**（不拉伸变形）；拖窗不重建 Renderer  


## 模块

- `gui/camera.py` — 共享轨道相机与预设  
- `gui/theme.py` / `gui/hud.py` — 色板与事件文案  
- `gui/match_view.py` — 主观赛壳（墙钟追赶 + HUD）  
