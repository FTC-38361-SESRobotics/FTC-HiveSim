# 本机运维控制台（网页壳 + MuJoCo Renderer）

浏览器控制台负责座位、倍速、验收灯与遥测；**中间视口仍是降级路径的 MuJoCo Renderer**（1280×720 JPEG），不是 pygame/OpenGL 观赛窗，也不是 MuJoCo 自带 viewer。

## 启动

```powershell
cd local
python run_ops.py
python run_ops.py --seed 3
python run_ops.py --port 8766 --no-browser
python run_ops.py --tk          # 旧 Tk + OpenGL 观赛窗
```

默认打开 `http://127.0.0.1:8765/`。

## 布局

| 区域 | 内容 |
|---|---|
| **中间视口** | MuJoCo `Renderer` 离屏画面，MJPEG `/stream` 推到 `<img>` |
| 顶栏 | 阶段、时钟、seed、倍速、连接 |
| 左轨 | 暂停/重开/seed、倍速、人手座位、相机、AIM MAP、Java、验收 |
| 右轨 | 红蓝比分、TIP 载荷条、四车位姿、飞轮/对准、事件 |
| 底条 | 比分差 / 红 TIP% / A 车速 曲线；验收灯 |

拖拽视口旋转、滚轮缩放。物理在独立线程按墙钟推进；网页线程只渲最近一帧。

## 键位

| 键 | 作用 |
|---|---|
| P / Esc | 暂停 |
| 1–8 | 相机预设 |
| G | AIM MAP |
| WASD / QE | 主驾（座位非 off 且 TELEOP） |
| IJKL / UO | 副驾（红 A+B） |
| Shift · Ctrl · Space | 吸球 / 吐球 / 出手 |

## 与其它入口分工

| 入口 | 用途 |
|---|---|
| **`run_ops.py`** | 网页控制台 + Renderer 视口 |
| `run_ops.py --tk` | 旧 Tk 控制台；可再开 pygame 观赛窗 |
| `run_match.py` | 人机/观赛（比赛向 HUD） |
| `run_accept.py` | 纯命令行验收 REPL |
| `web/simulator.html` | 第三方浏览器练车，**不是**本控制台 |

## 备注

- Java AUTO / 验收项在后台线程跑，不卡视口。
- 不走 pygame `try_open_present`；OpenGL 观赛窗见 [OPS_PRESENT.md](OPS_PRESENT.md) 与 `--tk`。
