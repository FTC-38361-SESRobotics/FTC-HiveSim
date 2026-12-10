# 本机运维大屏（Tk · 真 MuJoCo）

> **不是网页。** 本地桌面窗口，渲染与 `run_match` 同一套 MuJoCo。

## 启动

```powershell
cd local
python run_ops.py
python run_ops.py --seed 3
```

## 布局

| 区域 | 内容 |
|---|---|
| **观赛大屏**（独立窗） | OpenGL 实时 3D + 比分/TIP/事件 HUD（见 [OPS_PRESENT.md](OPS_PRESENT.md)） |
| 中央 Tk | GL 可用时为控制台提示；降级时为 MuJoCo 离屏画面 |
| 左轨 | 暂停/重开/seed、倍速、人手座位、相机、AIM MAP、Java 后台、验收自动 |
| 右轨 | 红蓝比分、TIP 载荷条、四车位姿表、飞轮/对准、事件 |
| 底条 | 比分差 / 红 TIP% / A 车速 曲线；验收灯 |

## 键位

| 键 | 作用 |
|---|---|
| P / Esc | 暂停 |
| 1–8 | 相机预设 |
| G | AIM MAP |
| WASD / QE | 主驾（座位非 off 且 TELEOP） |
| IJKL / UO | 副驾（红 A+B） |
| SHIFT/J · K · SPACE | 吸球 / 吐球 / 就地射（主驾） |

## 与其它入口分工

| 入口 | 用途 |
|---|---|
| **`run_ops.py`** | 本机大屏：看数据 + 实时仿真 + 验收灯 |
| `run_match.py` | 人机/观赛（比赛向 HUD） |
| `run_accept.py` | 纯命令行验收 REPL |
| `web/simulator.html` | 第三方浏览器练车，**不是**本大屏 |

## 备注

- Java AUTO / 验收项在**后台线程**跑，不卡视口；结果写到右下/左下灯与详情。
- `ops/server.py` / `static/` 为实验推流残留，**默认不用**；主路径是 Tk `dashboard.py`。
