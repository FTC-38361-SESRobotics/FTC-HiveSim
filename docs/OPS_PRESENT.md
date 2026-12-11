# Ops 呈现：物理与大屏绘制拆分

## 为什么拆

named 分零件装配进四车比赛后，MuJoCo 世界约有上千 mesh / 数千 geom。若每帧再用 `mujoco.Renderer` 离屏画到 Tk `ImageTk` 全屏，集显上会严重掉帧，物理步也跟着拖垮。

**约定：**

| 层 | 负责 |
|---|---|
| MuJoCo（CPU） | 接触、电机、比赛逻辑 |
| OpenGL 观赛大屏（pygame） | 场地/车/球/HIVE/A 架 + **比分 HUD** |
| Tk ops | 座位、倍速、验收、Java、侧栏遥测 |

机构台 `run_bench.py` 仍可直接看全套 named 视觉；主 ops 以流畅观赛为先（`visual_lod=ops`：跳过紧固件/电气视觉 mesh，碰撞仍在）。

## 怎么跑

**默认 `python run_ops.py` 已改为网页控制台**，中间视口就是这条降级路径（MuJoCo Renderer 1280×720 → MJPEG）。pygame 观赛窗只在 `python run_ops.py --tk` 时尝试。

```bash
cd local
python run_ops.py                 # 网页壳 + Renderer 视口
pip install -e ".[present]"       # 仅 --tk 需要 pygame-ce + PyOpenGL
python run_ops.py --tk            # 旧 Tk + 独立 OpenGL 观赛窗
```

- `--tk` 且有 **pygame / pygame-ce**：弹出「BIOBUZZ · 观赛大屏」；Tk 只做控制台。勿与 Tk 同进程使用 GLUT（Windows 会 `No valid context` 闪退）。
- `--tk` 且无 pygame：自动降级 **MuJoCo Renderer → Tk canvas**（`visual_lod=ops`，缓冲 **1280×720**）。

## 清晰度 / 实时性（实现要点）

| 项 | 做法 |
|---|---|
| 分辨率 | 观赛窗跟显示器；降级 Renderer 用 720p |
| HUD | 顶栏 / 侧栏 / 脚注三块小纹理上传，**禁止**每帧全屏 `glDrawPixels` |
| 物理时钟 | **独立线程**按墙钟推进；画面线程只画最近快照。绘制再慢也不把比赛钟拖成慢动作 |
| 网格 | 静态网格进显卡 VBO，不再每帧从 CPU 数组画 |
| vsync | 观赛窗不锁垂直同步（本机 vsync 会掉到约 27fps）；Tk 循环按 60Hz 调度绘制 |

**为何曾出现「CPU 很闲、比赛却慢」：** 四车 named 在 240 Hz 下约 **9 ms 才能推进 16 ms 仿真**，本可接近实时；若再按「每帧最多 N 步 / 14 ms 预算」砍物理，墙钟照走、仿真被掐，占用就很低、比赛变慢动作。正确做法是按墙钟 dt 算够，只对切窗卡顿做 50 ms 上限防雪崩。

## 观赛大屏操作

| 输入 | 作用 |
|---|---|
| 拖拽 / 滚轮 | 轨道旋转 / 缩放 |
| `1`–`8` | 相机预设（与 Tk 同步） |
| `R` | 回到全景 |
| `F11` | 全屏切换 |
| `Esc` | 退出全屏；再按关闭观赛窗（降级 Tk） |

画面叠层：阶段/比分、红蓝 TIP 载荷条、四车携带数、最近计分事件；地面标出 LOADING ZONE / GARDEN。

## A 架横梁 / 底座横连

场地 CAD 导出的 frame OBJ 脚与顶梁较完整，中间斜撑/中段横梁由 `field_collision.aframe_leg_boxes()` 补盒；**底座四周横连**由 `aframe_base_rails()` 显式建盒。观赛窗把这些碰撞盒画成深灰杆，与物理一致。

## 相关代码

- `biobuzz_sim/present/` — OpenGL 观赛（显示列表 + 光照 + 紧凑 HUD 纹理）
- `biobuzz_sim/ops/dashboard.py` — 接线、追帧封顶与降级
- `biobuzz_sim/ops/session.py` — `pose_snapshot()` 附带 HUD；降级 `RENDER_W/H=1280×720`
- `biobuzz_sim/physics/robot_named.py` — `visual_lod=ops|full`
