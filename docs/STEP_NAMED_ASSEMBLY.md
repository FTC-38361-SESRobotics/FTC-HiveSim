# 总装 STEP → MuJoCo 分零件装配（Named Assembly）

本文记录 goBILDA StarterBot 总装 STEP（`3200-2627-0004`）如何被拆成「按零件分类」的仿真模型，以及主程序如何加载它。

**结论先说清楚：**

- 不能把整包 STEP 一次 QEM / 体素糊成一块「看起来像车」的网格——那会毁掉型材棱边、轮系轴线和可动件边界。
- 正确路径是：**保留每个实体自己的三角化 → 按 SKU/名称分类 → 结构件凸包碰撞 → 麦轮用程序化 45° 滚子接触 → 进料用圆柱绕轴旋转**。
- 主仿真（`MatchRunner` / ops dashboard）在 `visuals=True` 且存在 `meshes/named/manifest.json` 时自动启用该装配。

---

## 1. 目标与约束

| 项 | 约定 |
|---|---|
| 物理引擎 | MuJoCo 4（CPU）；GPU 只做 OpenGL 离屏渲染 |
| CAD 源 | goBILDA `3200-2627-0004` AP214 STEP（约 400 MB，`cad_src/`，不进 git） |
| 网格原则 | 分零件；禁止整装配 QEM「糊成一团」 |
| 碰撞 | 结构件：每实体凸包；轮地：橡胶胶囊滚子；球不碰车架 |
| 自由度 | freejoint 底盘 + 4 轮铰 + 每轮 12 滚子铰 + 双进料 + 飞轮；舵机不进动力学 |
| 主程序入口 | `run_ops.py` / `MatchRunner(visuals=True)` |

---

## 2. 全流程总览

```
STEP (AP214)
    │  cascadio merge_primitives=True
    │  临时目录用 ASCII 路径（避免 Unicode 挂死）
    ▼
assembly_parts.glb   （每个实体一条几何，带装配位姿）
    │  tools/build_named_assembly.py
    │  classify(SKU/名称) → simplify(单件保边) → OBJ + convex hull
    ▼
meshes/named/*.obj + manifest.json
    │  tools/rebuild_intake.py（左右 Gecko 辊中心/轴）
    │  meshes/parts/wheel_*.obj（独立 GripForce 麦轮外观）
    ▼
robot_named.py  →  MJCF body / asset
    │  MjMatch.build() 当 named_ready() and visuals
    ▼
主程序四车比赛仿真 / ops 大屏
```

旁路工具：

| 工具 | 作用 |
|---|---|
| `tools/convert_starterbot_step.py` | **旧路径**：整包 tessellate → 粗 OBJ（已弃用作出力模型） |
| `tools/view_assembly_step.py` | 浏览器粗览 GLB（不是 CAD 级 B-rep） |
| `tools/_bom_step.py` | 从 STEP/GLB 抽零件名做 BOM 对照 |
| `tools/build_mecanum_wheels.py` | GripForce 麦轮独立网格 → `meshes/parts/` |
| `run_bench.py` | 单车机构台：同套 named 模型 + RPM/堵转电机 |

---

## 3. STEP 三角化（cascadio）

### 3.1 为什么不用「整文件一步到 OBJ」

早期 `convert_starterbot_step.py` 把整个装配打成一张面汤，再 QEM 压到一万多面：

- 型材孔、槽口、电机外壳糊在一起；
- 无法按零件挂铰链；
- MuJoCo 里只能当「贴图壳」，物理仍是盒子/垫块 → 模型像摆设。

### 3.2 正确三角化参数

- 使用 **cascadio**（OpenCASCADE 绑定）把 STEP 写成 **GLB scene**，并打开 `merge_primitives=True`，让每个零件实体成为独立 geometry。
- 输出路径必须落在 **纯 ASCII 临时目录**（本机用 `C:\Temp\cascadio\`）。Windows 用户目录含中文时，cascadio 临时文件会失败或挂死。
- SolidWorks 浏览器 Pass1/Pass2、部分 Python STEP 查看器对超大装配不友好；核对外形请用 Autodesk CAD Assistant / FreeCAD / Sketchfab 上传，而不是指望 MuJoCo 网格浏览器还原 B-rep。

典型命令形态（示意）：

```text
STEP → cascadio.step_to_glb(..., merge_primitives=True) → C:\Temp\cascadio\assembly_parts.glb
```

---

## 4. 按零件分类（`build_named_assembly.py`）

脚本：`local/tools/build_named_assembly.py`  
输入：`C:\Temp\cascadio\assembly_parts.glb`  
输出：`assets/robots/gobilda_starterbot_mecanum/meshes/named/`

### 4.1 分类规则（SKU / 名称）

| class | 判定要点 | 仿真角色 |
|---|---|---|
| `structure` | 1120/1501/1611 等型材、板、轴承座… | 视觉 mesh + **凸包碰撞**（固定在车架） |
| `electrical` | 5203/5103 电机、舵机壳、标签、线束件 | 视觉 only（质量进整车惯性，不参与轮地） |
| `fastener` | 2800 螺钉螺母、扎带… | 视觉 only，强减面 |
| `wheelish` | 3625 麦轮及相关 Roller/Plate/Core | 轮心聚类；CAD 轮毂**不**作接触 |
| `intake` | 3613 / gecko | 先导出网格位姿；运行时用圆柱替代偏心壳 |
| `flywheel` | 3626 / hogback | 铰链视觉件 |

未命中规则的实体默认归 `structure`，避免静默丢件。

### 4.2 坐标系对齐

1. 用四个麦轮毂质心在 XY 上取极值代表点 → 四个轮心。
2. 以进料件质心相对轮心均值定车头，算 `yaw_align_rad`，整车旋到 **+X 朝前**。
3. 全体最低点对齐 `z=0`（轮底贴地参考），写入 `z_shift`。
4. 车架原点落在地面高度 0 处的几何中心；`robot_named` 生成时再把 body 放在地板 `z=-0.02`。

### 4.3 单件简化（不是整包糊）

- 使用 **pyfqmr** 保边简化；每类有不同目标面数（紧固件 ~350，结构 ~3500，电气 ~2500，进料/飞轮 ~4000）。
- 简化后若包围盒对角线变化 **> 4%**，**丢弃简化结果**，保留原三角化。
- 结构碰撞：对每个结构 mesh 取 `convex_hull` 导出 `col_*.obj`（不可凸或体积过小则跳过）。

### 4.4 `manifest.json` 字段

| 字段 | 含义 |
|---|---|
| `visuals[]` | `{file, class[, wheel]}` 视觉 OBJ 列表 |
| `collisions[]` | 结构凸包 OBJ |
| `wheel_centers` | 四轮心（车架系，米）顺序 LF/RF/LB/RB |
| `rollers` | CAD 滚子 PCA 记录（诊断用；运行时用程序化滚子） |
| `flywheel` | `{file, center, axis}` |
| `intake` / `intakes` | 单辊遗留字段 / 左右双辊（`rebuild_intake` 写入） |
| `notes` | 设计意图备忘 |

`*.obj` 体积大，通常 **gitignore**；仓库保留 `manifest.json` 作为装配契约。本机重建：

```bash
cd local
python tools/build_named_assembly.py
python tools/rebuild_intake.py
```

---

## 5. 进料辊二次处理（`rebuild_intake.py`）

总装里 Gecko 轮是多实体偏心壳体，直接挂 mesh 铰链会出现：

- 左右合成一根轴 → 侧向摇摆；
- PCA 轴不正交于轮心连线 → 转一圈轮廓左右晃。

处理：

1. 从 GLB 再取 `3613-4008*` 大面片进料件，按与 `build_named_assembly` **相同** 的 yaw/`z_shift` 变到车架系。
2. 按 Y 分成 L/R 两组，写 `intake_L.obj` / `intake_R.obj`，更新 `manifest.intakes`（`center`、`axis=(0,1,0)`、`side`）。
3. **`robot_named.body_xml` 运行时不用这些 mesh 旋转外形**，改为：
   - 绕 `axis` 的 **圆柱**（半径 24 mm，半长按 L/R）；
   - 四条对称色条提示转速；
   - `damping` + `armature` 抑制速度执行器振荡。

这样进料在观感上是「两根辊在转」，而不是碎壳在甩。

---

## 6. 麦轮：GripForce 外观 + 程序化滚子接触

CAD 总装里的 3625 碎片轮毂 **不参与接触**（曾出现质量/惯量异常、外形扭曲）。

| 层 | 来源 | 作用 |
|---|---|---|
| 视觉 | `meshes/parts/wheel_{LF,RF,LB,RB}.obj` | GripForce 独立 STEP 导出 |
| 驱动 | `wheel_{key}{i}_j` hinge，轴 `0 1 0` | 速度执行器，堵转力矩按电机规格 × 峰值系数 |
| 接触 | 每轮 12 个 capsule，轴相对轮轴 **±45°**（俯视 X 型：`_SLANT = (+1,-1,-1,+1)`） | `contype=4` 对地板；摩擦橡胶量级 |

滚子是自由铰，**地面反力由求解器算**，禁止脚本往 freejoint 灌平面速度。主比赛里 named 模式关闭「软钉高度 / 平面 wrench 代偿」那套简化底盘补丁（`named_contact=True`）。

---

## 7. 挂进 MuJoCo：`robot_named.py`

路径：`src/biobuzz_sim/physics/robot_named.py`

| API | 作用 |
|---|---|
| `ready()` | `manifest.json` 是否存在 |
| `asset_xml()` | 注册全部 named OBJ + GripForce 轮 mesh（`inertia="legacy"`，避免主轴扭转） |
| `body_xml(key, name, x, y, color, fmt)` | 一台车的 MJCF：freejoint、结构/电气/紧固件视觉、凸包碰撞、四轮滚子链、双进料、飞轮 |

接触位掩码约定（与场地一致）：

- 地板 `contype=1`
- 结构凸包 `contype=2` / `conaffinity=10`（碰墙障等，**不**当驱动面）
- 滚子 `contype=4` / `conaffinity=1`（碰地）
- 球 `contype=4` / `conaffinity=13`（地+球+墙，**不碰车架**，避免轻球顶飞底盘）

视觉 geom：`contype=0`，`group=0`。渲染侧 `gui/camera.py` **强制打开全部 geomgroup**，避免结构被默认只显示 0–2 组「吃掉」。

---

## 8. 主程序接线

### 8.1 自动启用条件

`MjMatch.build()` / `_robots_xml()`：

```text
use_named = robot_named.ready() and visuals
```

- `MatchRunner(..., visuals=True)`（ops / 可视化比赛）→ 四台都用 named 装配。
- 无视觉批量（`visuals=False`）→ 仍走简化碰撞盒，避免无头批处理加载 1500+ mesh。

### 8.2 执行器

Named 关节与 StarterBot `simple=True`（单 intake）不一致。`MjMatch._named_actuator_xml` 对齐为：

- `m_{key}0..3` → `wheel_{key}{i}_j`
- `m_{key}_intake` / `m_{key}_intake2` → `intake_{key}0` / `intake_{key}1`
- `m_{key}_launch0` → `launch_{key}0`（无 launch1）

`_index_robots` 会把两个 intake 都收进 `MjRobot.intake_act`。

### 8.3 机构台对照

`run_bench.py` → `biobuzz_sim.bench.world` 使用同一套 `body_xml` / `asset_xml`，灰色车架、虚拟摇杆、RPM 标称速度 + 堵转力矩。主比赛车架仍按联盟红/蓝着色，便于观赛区分；机构与网格相同。

### 8.4 实测加载量级（本机一次）

| 量 | 约值 |
|---|---|
| mesh | ~1554 |
| geom | ~5863 |
| body | ~283 |
| nq / nv | ~642 / ~582 |
| nu（4 车） | 28（每车 4 驱动 + 2 进料 + 1 飞轮） |
| `named_contact` | `True` |

---

## 9. 失败模式与对策（踩过的坑）

| 现象 | 根因 | 处理 |
|---|---|---|
| 结构「消失」 | 碰撞 geom `group≥3`，默认 MjvOption 不开 | 视觉改 `group=0`；渲染全开 geomgroup |
| 整车像熔化雕塑 | 整装配 QEM / 体素壳 | 分零件管线；废弃整包 vis 作物理 |
| 麦轮侧移荒谬 | 无滚子自由度 / 灌速度 | 12×45° 胶囊 + 铰链驱动 |
| 进料左右晃 | 偏心 CAD 壳共轴差 | 双辊圆柱 + armature |
| 底盘被球顶飞 | 球与车架接触 | 球 affinity 去掉车架位 |
| 静止抖 / 穿地 | 软直立与接触抢力 | named 模式关掉平面钉/软 pin |
| cascadio 无输出 | Unicode 用户路径 | `C:\Temp\cascadio` |
| SW 打开 STEP 卡 Pass1/2 | 浏览器不适合超大装配 | CAD Assistant / FreeCAD / Sketchfab |
| 轮 mesh 惯量扭歪 | MuJoCo 默认主轴惯量 | `inertia="legacy"` |

---

## 10. 目录速查

```text
local/
  docs/STEP_NAMED_ASSEMBLY.md          ← 本文
  tools/build_named_assembly.py        ← GLB → named OBJ + manifest
  tools/rebuild_intake.py             ← 双进料中心/轴
  tools/build_mecanum_wheels.py        ← GripForce 轮外观
  tools/convert_starterbot_step.py     ← 旧整包路径（勿再当主力）
  run_bench.py                         ← 单车真实机构台
  run_ops.py                           ← 主程序大屏（MatchRunner visuals=True）
  src/biobuzz_sim/
    physics/robot_named.py             ← MJCF 装配
    physics/mj_match.py                ← 比赛世界；自动选 named
    bench/world.py / app.py            ← 机构台
    assets/robots/gobilda_starterbot_mecanum/
      cad_src/                         ← STEP（本地，大文件）
      meshes/named/manifest.json       ← 装配契约
      meshes/named/*.obj               ← 分零件网格（通常不进 git）
      meshes/parts/wheel_*.obj         ← GripForce 外观
```

---

## 11. 重建与验收清单

1. STEP 放到 `cad_src/`，cascadio 导出 `C:\Temp\cascadio\assembly_parts.glb`。
2. `python tools/build_named_assembly.py` → 检查分类计数、四轮心、凸包数量。
3. `python tools/rebuild_intake.py` → `manifest.intakes` 含 L/R。
4. `python run_bench.py` → 灰车架可见；麦轮 X 型侧移；双进料同向转且不晃。
5. `python run_ops.py` → 四车为联盟色 named 车身；`named_ready()` 为真时每车 2 个 intake 执行器。
6. 抽检：结构棱边清晰、滚子触地、球不把底盘弹飞、飞轮可转。

---

## 12. 与 ops 大屏的关系

主程序比赛世界使用 `visual_lod="ops"`（少加载紧固件/电气视觉）。**全屏观赛不经 MuJoCo Renderer**，见 [OPS_PRESENT.md](OPS_PRESENT.md)：独立 OpenGL 窗读 `pose_snapshot()`；机构台 `run_bench.py` 仍用 `visual_lod="full"`。

*文档对应实现：分零件 named 装配接入主仿真；机构细节以 `robot_named.py` 与 `mj_match.py` 为准。*
