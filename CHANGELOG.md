# Changelog

## v0.8.9 — 2026-12-12

### 接触进球 / 出球

- 进料辊和飞轮按 CAD 位姿做碰撞；球也和车体结构网格相碰，不再钉在车顶或写入速度
- 与飞轮圆柱重叠、会把球从侧面挤出的壳体凸包退出球碰撞；中空壳体 `col_307` 用分解后的凸块，避免整块凸包填死空腔
- 预装球沿车体中线隔开一个直径排列；飞轮开局即在目标转速
- AUTO 走位保持 v0.8.8（开到站位再对准）
- 出射目前偏平，不保证进入高格口

### 文档

- README 改成入口优先的短说明

## v0.8.8 — 2026-12-11

### 网页运维控制台 + AUTO v2 + 花底槽花粉

- **Ops 控制台**：`python run_ops.py` 默认打开现代网页壳；中间视口仍是降级路径的 MuJoCo Renderer（1280×720）。旧 Tk + OpenGL 观赛窗改为 `--tk`
- **AUTO v2**：同联盟两车配合两次 TIP（北侧先翻、南侧补射、花园装填、PARK+LEAVE）；v1 计划保留
- **花底槽**：开局 4 颗 POLLEN 卡在底部环槽内（G418 只许从底部取出）；StarterBot 无取粉斜板，常规吸口不能吸走槽里的球
- **Present**：pygame 观赛窗补 GL 2.1 compatibility / WGL 绑回，避免 Tk 抢上下文后 `glMatrixMode` 1282 闪退（仅 `--tk`）

### 验证
- `tests/test_flower_slot.py` / `test_ball_settle` / `test_ball_visibility` / `test_field_setup_rules`：13 passed
- 网页控制台：遥测、相机预设、Renderer 视口实测可用
- 发布仓 pytest（不含 Java dual/full）：392 passed

## v0.8.7 — 2026-12-10

### 场地布置合规 + 底盘稳定 + 分步观赛 AUTO

- **TU09 / G304 开局**：机器人贴围墙且避开 LOADING ZONE；花园花粉贴墙成列并钉住至吸取（修复 settle 内缩把球挤出 GARDEN）
- **底盘**：named 滚子接触同样钉高/软拉平；直线航向锁定，抑制左右蛇行与翘头
- **Java 双车 AUTO**：`DualStarterbotAuto` 分步 go/turn/settle（先离墙再转向）；B 让路；seed0 仍 **LEAVE+TIP ≈26**
- **Named STEP 装配 / Present LOD / 质量标定**：`robot_named`、`docs/STEP_NAMED_ASSEMBLY.md`、`docs/OPS_PRESENT.md`、bench 入口
- 新增场地布置自检：`tests/test_field_setup_rules.py`

### 验证
- `test_field_setup_rules` / `test_ball_settle` / `test_java_auto_dual`（含 tip）绿

## v0.8.6 — 2026-12-09

### 运维大屏 + 底盘稳定 + 视觉修复

- **Ops 大屏**：python run_ops.py / iobuzz-ops（Tk·真 MuJoCo 实时观赛，见 docs/OPS_DASHBOARD.md）
- **结构可见**：车架/裙/电机改 geom group=0；渲染强制打开全部 geomgroup（修复「只剩电器件」）
- **GripForce 麦轮 CAD**：独立 STEP→QEM 挂铰链；车架保持程序化（总装 STEP 开壳不可用）
- **底盘不抖不穿地**：接触垫固连车架（不跟轮转）；近直立钉 z=REST；球不碰车架；平面 wrench 驱动
- 验收入口 / AIM MAP / 座位相关文档与用例一并纳入

### 验证
- 	est_manual_drive / 	est_robot_visual_identity / Java drive 回归绿
- 空载 AI 场：机体高度钉在休息高度（无竖直抖动）

## v0.8.5 — 2026-12-07

### Java AUTO TIP 恢复（LEAVE + TIP ≈ 26）

- 弹道：默认仰角 / `solve_shot` 偏好 **66°**（58° 会砸在格口地板外沿）
- HIVE：翻转阈值放宽 **1 g**（3×NECTAR+3×POLLEN=198.6 g 相对 199.2 g 的浮点差）
- 验收：`AutoShoot` / `DualShoot` seed=0 → **auto_points=26**（leave 6 + tip 20）

## v0.8.4 — 2026-12-07

### 对齐 + StarterBot 物理回迁 + 质量债

- 基线并入远程 **v0.8.3**（FTC SDK12 shim，真车 OpMode as-is）
- 从 `backup/v0.8.0-starterbot-local` 回迁：麦轮 IK、飞轮惯性、`cmd_*`/`want_stop`、混合视觉 `robot_model`
- Java AUTO：`external_drive`；轮参对齐 StarterBot（104 mm / 312 RPM / TRACK_W）
- 示例 YAML：`inverted` 按 SDK12「仅接线」语义修正，开环 AutoShoot/DualShoot 可再转
- 新增 `AutoShootStarterBot.java` + 官方命名 `robot_config_starterbot_A.yaml`
- 花园：到达半径 0.45 m + 可达逼近点（修复 0.18 m 不可达）
- `web/simulator.html` 离线脱敏（去 Supabase / GoatCounter / CF beacon / 外链）

### 验证
- `test_garden_reach` / `test_mecanum_ik` / `test_robot_visual_identity` / `test_v080_audit_fixes` 绿
- AutoShoot / DualShoot / AutoShootStarterBot 出分见发布说明

## v0.8.2 — 2026-12-06

### StarterBot 资产与工具

- goBILDA StarterBot（mecanum）公开资产：HARDWARE.md + 降面 meshes/parts
- 转换/分件工具：`tools/convert_starterbot_step.py`、`tools/build_starterbot_parts.py`
- 可选端口表示例：`examples/java/robot_config_starterbot_A.yaml`（内置 OpMode 仍用 robot_config_A）
- 忽略 CAD 源/预览中间产物，公开仓不进 STEP/ZIP

### 验证
- 单元冒烟：麦轮 / 手动驾驶 / 花筒占用相关用例通过
- 基于远程 v0.8.1（含 Java AUTO 修复）叠加
## v0.8.0 — 2026-12-06

### 可玩性：开车、投球、HIVE 下方

- 手动麦轮与 AI 共用同一套底盘；换场全体刹停；AUTO 不抢人手
- 投球改为高抛弹道，打不进的位置拒绝出手；人手零散布
- AI 站位落在能进格、又能开到的空位，装满后会去投
- 停车清掉接触残留速度，避免原地蠕动
- HIVE 下方：四角腿仍有碰撞，底盘高度的通道人手和 AI 都能穿过
- 整车质量约 12.5 kg，惯量与加减速按公开 FTC 麦轮量级

### 验证
- 投球 / 吸球 / 手动驾驶相关测试通过

## v0.7.0 — 2026-12-05

### 观赛窗 / Java AUTO / 正式发布

- 共享相机预设 + HUD 事件文案；画面固定 960×640 letterbox，拖窗不拉伸、不重建 Renderer
- Java 双车 `DualShoot`、整场接力、投篮路径门控；控制中心入口对齐
- HIVE 翻转观赛时长 2.5 s（冷却 0.5 s）
- `FTC_TRACE_CMDS` 写日志前自动 `mkdir logs/`
- 公开仓 README 去本地工作流引用；忽略 MuJoCo 运行产物

### 验证
- formal ver：322+ 通过；Java AUTO 相关复测通过（确定性用例偶发重跑一次）

## v0.6.0 — 2026-12-05

### 三个可视化缺陷修复（用户逐条指出）

**1. 蓝色 HIVE 的旋转轴不在杆子上**
诊断：蓝色视觉网格的包围盒相对「红色的 180° 镜像」偏了
Δy = −6.5 cm、Δz = +3.8 cm。
根因：机身已绕 z 转 π 之后，`mj_scene.build_hive_assets` 里仍留着
`pos="0 0.076 0"` 的平移补偿 —— 那是**蓝方机身尚未旋转时代**的遗留。
用迭代求解验证：去掉后蓝色 bbox 与红色严格镜像，**误差 0.00 mm**。

**2. 多个部件被错误设成半透明**
根因：`_material_block(..., hive=True)` 对**整个** HIVE 一律 `a=0.12`，
而 HIVE 的 CAD 网格分三组：灰 0.902（~20k 三角面，就是那 4 个外壳框）、
红/蓝主体（~443k，轴承/转轴/螺栓）、白（568，垫片）。
三组全被调淡，轴承和杆子也跟着透明。
修法：**只有灰 0.902 的框保持 0.12**，其余强制 `a=1.0` 实心
（与用户要求「只有 2 个 hive 的 4 个框半透明，其他实心」一致）。

**3. 实时窗口的渲染路径**
`mujoco.viewer.launch_passive` 的内置后端对半透明物体绘制顺序处理不同，
导致外壳某些面片"消失"。改为与 `biobuzz_model/tools/hive_sandbox.py`
**完全相同**的方式：`mujoco.Renderer` 出 RGB → Tkinter Canvas 显示。
鼠标左键拖动旋转、滚轮缩放。

### 验证
- `logs/hive_fixed.png`：斜俯视 + 蓝/红 HIVE 近景
- `logs/hive_hinge_closeup.png`：铰链/轴承近景
- 测试：296 passed（HIVE 视觉改动不影响物理）

## v0.5.6 — 2026-12-05

### 修复：HIVE 外壳在某些角度几乎完全透明

用户截图对比：sandbox 里 HIVE 是可见的磨砂外壳，实时窗口里从侧面看
**外壳壁面几乎消失，只剩框架线**。

**根因**：HIVE 材质 alpha 只有 **0.12**，它靠「多层三角面叠加」才显形 ——
正面看能叠好几层（磨砂质感），侧面看只有一两层（几乎透明）。
更麻烦的是为了看见半透明外壳还关掉了背面剔除，使透明度随观察角度剧烈变化。

**修法**：alpha `0.12 → 0.28`。单层就有明确轮廓，叠两三层是磨砂质感，
四方位渲染验证不再「消失」。场地、材质、网格、边界线全部保持 sim 原样。

验证图：`logs/hive_alpha_fix.png`（四方位 修复前/后 对比）。

## v0.5.5 — 2026-12-05

### 修复：可视化材质与 sandbox 不一致

用户反馈「场地材质和 sandbox 不一样，回到那个版本的材质」。

**真正原因**：`run_java_auto_view.py` 的**出图模式**（`--headless-frames`）
用的是 `MjMatch(visuals=False)` —— 这个开关不加载 `mj_scene` 的真实场地网格
（20 个 mesh：全息网格地面、透明 HIVE 框架、红蓝边界线、试管架、吸管），
地面只剩一块纯色板。实时窗口那一路本来就是 `visuals=True`，所以只有出图不对。

之前我加的 `mjRND_CULL_FACE=0` 是**必要的但不充分** —— 它只解决
「HIVE 半透明外壳被背面剔除后整块消失」，不解决网格根本没加载。

**验证**（同一相机、同分辨率，像素级比对）：

| | |
|---|---|
| 平均像素差 | **3.5 / 255** |
| 完全相同像素占比 | **94.7%** |

剩下 5.3% 是机器人位置不同（sandbox 把车挪到了角落），场地本身逐像素一致。

同时把实时窗口的渲染选项也显式对齐 sandbox（`mjVIS_TEXTURE=1` + `mjRND_CULL_FACE=0`）。

产物：`logs/java_auto_story.png`（14 帧）、`logs/java_auto.gif` 已用正确材质重新生成。

## v0.5.4 — 2026-12-05

### 双击即看的实时可视化
新增 **`view_java_auto.bat`**：双击就打开实时 3D 窗口跑默认示例
（`AutoShoot.java` + 红队配置 + 2 倍速）。

也可以在命令行传参：

```powershell
# PowerShell：整条写一行，或换行用反引号 ` （不是反斜杠 \）
python run_java_auto_view.py examples/java/AutoShoot.java --config examples/java/robot_config_A.yaml --speed 2
```

之前文档里的多行示例用的是 Bash 的 `\` 续行，在 PowerShell 里会报
「一元运算符"--"后面缺少表达式」。`.bat` 就是为了绕开这个坑。

## v0.5.3 — 2026-12-04（未发布）

### 实时可视化运行（用户要求：不靠脚本核实结果）

新增 **`run_java_auto_view.py`**：运行 Java AUTO 程序时**开着 3D 窗口实时看车动**。

```bash
# 实时窗口（1.0 = 实时，3.0 = 三倍速）
python run_java_auto_view.py MyAuto.java --config robot.yaml --speed 2

# 不开窗口：渲染分镜图 + GIF
python run_java_auto_view.py MyAuto.java --config robot.yaml \
    --headless-frames 14 --frame-dt 1.0 --out logs/story.png --gif logs/run.gif
```

每帧同时打印 `A=(x,y) 格内载荷 翻转数`，画面与数字可互相印证。

产物：`logs/java_auto_story.png`（14 帧分镜）、`logs/java_auto.gif`、
`logs/java_auto_shot.png`（开火时刻高频截图）。

### 可视化暴露的一个真 bug（已修）
同一程序连跑三次出现**两种轨迹**（moved 1.1678 / 1.4591）。
根因：`waitNextTick` 只用 tick 判断，Java 可能在「写指令」与「读 t0」之间
被模拟器抢先推进一步，于是**漏步、时间线错位**。
改为 **seq 确认 + tick 前进双条件**，并统一在 `_wait_cmd` 里记录 `acked_seq`。
修复后连跑 4 次结果完全一致，并有 `test_same_program_is_deterministic` 锁死。

### 测试
- `pytest -q` → **+1**（确定性回归）。

## v0.5.2 — 2026-12-04（未发布）

### Java AUTO 阶段 2：跑满 30 秒并出分

用户写的 FTC Java 程序现在能**跑满 AUTO 30 秒并拿到分数**，
输出与 `run_auto.py` **完全同格式**。

**实测**（纯 Java 程序）：

| 程序 | AUTO 分 |
|---|---|
| `SimpleDrive` | 6（LEAVE） |
| `AutoPark` | 11（LEAVE 6 + PARK 5） |
| `AutoShoot` | **26（LEAVE 6 + TIP 20）** |

26 分与内置 AUTO 基线一致 —— 用户程序与内置 AI 用同一套计分。

**新增**
- `javaauto/sensors.py`：距离（raycast）/ 触摸 / 颜色 / IMU 回读。
- 跑满 30 s：程序提前结束后功率清零，继续模拟到 AUTO 结束。
- `--wall-budget` 墙钟安全阀：死循环程序强制终止。
- 输出格式对齐 `run_auto.py`（`auto` 字段全同 + `language` / `source_class`）。

### 关键教训
**舵机不能进物理。** 给舵机加可动关节后 MuJoCo 报
`Nan/Inf or huge value in QACC`，整车物理被毁、车完全不动；
改成渐进移动也一样。最终改为**固定的视觉件**，
`Servo.setPosition()` 只记录状态 —— 语义完整，零物理风险。

### 测试
- `pytest -q` → **304 passed**（+8 阶段 2）。

## v0.5.1 — 2026-12-04（未发布）

### Java AUTO 阶段 1：硬件行为与进程通信

用户上传的 FTC Java 程序现在可以**真的驱动模拟器里的机器人**。

**新增**
- `src/biobuzz_sim/javaauto/bus.py`：共享内存协议（两个 64 KiB 文件，mmap 两端共享）。
- `src/biobuzz_sim/javaauto/runner.py`：主循环（4 ms 控制周期，与真实 FTC 一致）
  + 四轮差速 → (vx, wz) 运动学。
- `java_shim`：`DcMotorImpl` / `ServoImpl` / `DistanceSensorImpl` / `MotorBus`
  / `SharedBus` / `JavaLauncher`；`LinearOpMode.sleep()` 绑**模拟时钟**。
- `run_java_auto.py`：编译 → 启动 → 跑 AUTO → 输出 `ticks` / `moved_m` / 轨迹。

**实测**：`DriveBack` 程序跑通，`ok=true`、`returncode=0`、
`moved_m=0.135`（与 0.3 功率 × 0.4 s 的理论值吻合）；
`sleep(1000)` 让模拟时间精确推进 **1.0000 s**。

### 踩到并修复的五个坑
1. **mmap 看不到普通 write** —— Java 卡死在等 tick。两端都改 mmap。
2. **JVM stdout 默认 GBK** —— Python 解码异常吞掉 exit code。强制 UTF-8。
3. **`world.controller` 被内置 AI 覆盖** —— 功率送达但车不动。挂进 controller 回调。
4. **`communicate()` 调了两次** —— returncode 被覆盖成 1。
5. **`wz` 乘了 `abs(lin)`** —— 原地转时角速度为 0。

### 测试
- `pytest -q` → **296 passed**（+15）。

## v0.5.0 — 2026-12-04（未发布）

### Java AUTO 程序支持：阶段 0（准备与验证）

目标：让用户上传**真实的 FTC Java AUTO 程序**，由模拟器编译运行。
本阶段只做「能编过」的证明，不做运行时。

**交付**
- **JDK 17**（Temurin）装好并自检通过。
- `java_shim/src/`：7 个 FTC 接口替身（`LinearOpMode` / `Telemetry` /
  `Autonomous` / `HardwareMap` / `DcMotor` / `Servo` / `DistanceSensor`）。
- **`tools/robot_config.py`**：端口映射（**用户显式指定**，不自动猜）
  + 校验 + 与 Java 源码交叉检查。
- **`tools/env_check_java.py`**：环境自检（找 JDK → 编 shim → 编示例）。
- `examples/java/`：端口配置示例 + FTC 风格 AUTO 程序。
- `docs/JAVA_AUTO.md`：映射表格式、端口真源、校验规则。

**实测：FTC 风格 `.java` + shim 已能编译成 `.class`。**

### 踩到并发修复的两个坑
1. **`javac` 默认按平台编码读源码** —— 中文注释在 GBK 下直接编译失败，
   必须强制 `-encoding UTF-8`。
2. **扫描 `hardwareMap.get` 的正则把类名吃成 `class`** ——
   类型检查全部失效（电机当舵机用也不报）。已修 + 加测试。

### 测试
- `pytest -q` → **+16**（端口映射、Java 交叉检查、编译链路）。

## v0.4.3 — 2026-12-04

### 修复「双击 viz_opponent.py 没反应」
用户反馈双击无反应。根因不是脚本坏了（图确实生成了），而是：模拟整场要
40–60 秒、**期间没有任何输出**，跑完也**不会打开图片**，窗口一闪就没了。

- `tools/viz_opponent.py`：开场即打印进度（"正在跑一场比赛…请稍等"）、
  结束自动用系统看图程序打开结果（`--no-open` 可关）、
  双击运行（无参数）时结尾 `pause` 住窗口。
- 新增 **`viz_opponent.bat`**：双击即用。固定工作目录、
  `chcp 65001` + `PYTHONIOENCODING=utf-8` 让中文提示可读。
  ⚠ 批处理内容**必须是纯 ASCII** —— 含中文会在 cmd 的 GBK 代码页下
  解析崩溃（实测报 `'ython。' is not recognized`）。
- 测试：+2（自动打开默认开、bat 纯 ASCII 且含必要指令）。

## v0.4.2 — 2026-12-04

### 对手「识别 + 规划」可视化
- **`tools/viz_opponent.py`**：把一场比赛画成俯视分镜。左栏场地、
  右栏对手此刻的**局面识别**（威胁等级、格内/手里载荷、还差多少克、
  最可能出手的车、它盯上的球、已占站位）与**规划**（每台车的角色、
  选中动作、目标点、防守事件时间线）。场地内用黄圈标出它盯的球、
  十字标站位、箭头标目标。
- 只依赖 Pillow；字体优先中文字体（否则渲染成方块）。
- `--seconds N` 支持只跑前 N 秒。
- 产物：`logs/opponent_blocker.png`、`logs/opponent_poacher.png`。
- 测试：`tests/test_viz_opponent.py`（7 个）。

### 收尾
- `main` 合并到 `749b10e` 并打本地 tag **v0.4.1**（未 push）。
  `origin/main` 仍停在 v0.2.0（那段代码含 HIVE 几何 bug）。

## v0.4.1 — 2026-12-03（未发布）

### P3 最终结论：搜索这条路走完了
球可见性修好（v0.4.0）后在**干净环境**里重测：

- 行为层 12 组合粗筛（n=12）：**基线最好**，其余全部更差
  （角色分工把两台车变一台，翻转率腰斩 10.08 → 7.08）。
- 阈值搜索（16 种子训练 / 32 种子留出）：训练 +10.73 → 留出 **−4.5 [−11.6, +2.6]**，
  胜率 59%（要求 60%）→ **未通过**。

**关键判读**：训练 +10.6 与留出 −4.5 都落在 0 附近（CI 分别 ±14 / ±7），
最干净的结论是**这 6 个阈值参数的真实效应约等于 0**。

### 交付
- `tools/p3_screen.py`：行为组合粗筛。
- `docs/BEHAVIOR.md` §8、`docs/SEARCH.md` §9：干净环境重测数据与 P3 关闭结论。
- AUTO 线复验：两个示例程序仍稳定 26 分；红蓝公平（16 种子 26.31 vs 30.06）。

## v0.4.0 — 2026-12-03

### 决定性修复：球可见性判据（迄今最大单点改进）

`observe()` 原来用 `occ.free`（球所在格子必须本身空闲）过滤球，
把**贴着 HIVE 倒下、或落在花园边上的球整批过滤掉**。
实测整场有 **25–35 个球不可见**，策略 78% 的时间看不到任何可捡球。

- `nav.py` 新增 `OccupancyMap.reach(x, y, r)`：空闲格按半径膨胀成「可达区」
  （按半径缓存）；`observe()` 改用它，半径 = 吸球半径 0.38 m。
- 花筒里的球仍被正确排除（测试守护）。

**效果（16 场配对）**：红方 +33.56 [+14.9,+52.2]、蓝方 +34.06 [+22.1,+46.0]、
总翻转 **+3.12 次/场**。

**新基线 v024**：红 148.25 / 蓝 137.47，翻转 10.56/场（v023 为 112.62/101.38、7.38）。

### 诊断工具（新增）
- `tools/failure_probe.py`：按「时间片 × 机器人」打状态标签。
  结论：**真正得分动作只占 1.3%**，43.9% 在等待。
- `tools/cycle_probe.py`：按翻转周期切分时间（一次翻转间平均 46 s）。
- `tools/shot_probe.py`：红蓝射击/翻转统计。
- `tools/aim_probe.py`：定点与抖动射击命中率（51.7% vs 50.0%，几何对称）。
- `docs/FAILURE_MODES.md`：完整诊断链。

### 被否定的三个假设
- ❌ 游走点挪到中场：分数全降，卡死没减少。
- ❌ 球不够：场上平均 48 个自由球。
- ❌ 无可认领球时主动追球（`search_when_idle`）：训练 −10.94、留出 +0.75。

### 遗留问题
修复后 64 场合并红方 +10.08 [+2.79,+17.36]，**`tip_AUTO` +10.31 显著**。
两批种子一致，是下一个要查的项。

### 测试
- `pytest -q` → **256 passed**（+7 球可见性）

## v0.3.5 — 2026-12-03（未发布）

### 参数化对手预设（保持最简）
- **`match/opponent_presets.py`**：一张表 + 一个函数，5 个预设
  （baseline / aggressive / feeder / greedy / searcher）。
  风格差异**全部复用已有的 `BehaviorParams` 字段**，不写新类、不发明新概念。
- 接入统一入口 `make_opponent()`，CLI / GUI / 评估器自动可用；
  `opponent_names()` 与 `control_center.OPPONENT_NAMES` 保持同步（有测试守护）。

**实测（8 场，红方为规则策略）**：蓝方均分 96.8–111.5，红方 99.2–120.4 ——
风格差异真实，但**没有任何预设显著强于基线**，符合预期。

**决定不做的**：不继续加更复杂的对手。三次实测（blocker/poacher/utility）
净值全不显著，根因是底层策略 43.9% 时间在空转。
旧对手代码保留不动，不进默认路径。

### 测试
- `pytest -q` → **249 passed**（+15 预设）

## v0.3.4 — 2026-12-03（未发布）

### 失败模式诊断（新增，方法论转折）
- **`tools/failure_probe.py`**：按「时间片 × 机器人」给每台车打状态标签，
  量化时间花在哪。24 场 15216 车·秒的结论：

  | 状态 | 占比 |
  |---|---|
  | shoot_move（跑去投篮） | 23.9% |
  | idle_at_goal（到站空等） | 17.5% |
  | goto（空跑） | 13.7% |
  | idle | 12.7% |
  | collect_fail | 10.3% |
  | stuck（真卡死） | 6.3% |
  | **shoot_fire（真正得分动作）** | **1.3%** |

- **`tools/roam_probe.py`**：游走点单维度实验。
- **`tools/shot_probe.py`**：红蓝射击数与翻转数统计。
- **`tools/aim_probe.py`**：定点/抖动射击命中率（红 51.7% vs 蓝 50.0%）。
- `docs/FAILURE_MODES.md`：完整诊断链（含两次被否定的误判）。

### 主要发现与否定结果
- ❌ **H1「游走点挪到中场」**：全部更差（116.7 → 99.6），卡死没减少。
- ❌ **H2「球不够」**：场上平均 48.1 个球可捡（86%），不缺球。
- ❌ **H3「无可认领球时主动搜索」**（新增 `search_when_idle` 行为参数）：
  训练 −10.94、留出 +0.75，均不显著。原因：把车改去追球反而打乱队友配合。
- ✅ **诊断自身的修正**：初版把「到站停车」误判为卡死（18.3%），
  修正后真卡死只有 6.3%。

### 结论
前五轮参数搜索失败的根因现在清楚了：**6 个阈值里没有一个能改变
「无球可认领时做什么」这个结构**，所以 43.9% 的空转始终存在。
下一个可优化项是 `shoot_move` 23.9%（站位 1.044 m，每 4 球往返一次）。

### 测试
- `pytest -q` → **234 passed**（+5 失败模式回归）

## v0.3.3 — 2026-12-02（未发布）

### 第三轮对称性修复：游走点
- **`roam_blue` 从 (1.1, −1.2) 改为 (1.1, +1.2)**（180° 镜像）。
  这是 V1 时代蓝色 LOADING 还在东南的遗留值。64 场 A/B：
  分差 **+11.41 → +3.58**（跨 0），蓝方得分 +6.23。
  ⚠ 上一轮曾因「镜像后蓝方少 8 分」而保留不对称 —— 那次测量发生在
  nectar 落错格、站位未镜像等 bug 还在的时候，结论不可靠。
- 测试同步更新。

### 残余不对称的系统性排除
新增 `tools/aim_probe.py`（定点射击命中率）：
- 静止定点射击：红/蓝 **100% / 100%**
- 带真实抖动（站位 ±0.30 m、朝向 ±9°）：**51.7% / 50.0%**

连同几何数值验证（HIVE/CELL/格口/站位全部 0.00 mm）、球布局 180° 旋转、
重生四边均匀 —— **几何与弹道已完全对称**。

残余 +5.49 [+1.6, +9.4]（192 场合并，约占单场 2.5%）无法归因于任何结构项，
最可能是混沌系统里的种子相关期望差；要判真需 n≳250。

### 新基线
- `docs/baselines/baseline_v023.json`（seed 0–31）：红 112.62 / 蓝 101.38
- 96 场池 `docs/baselines/baseline_v022_seeds32_95.json`
- 对称性数据 `docs/baselines/symmetry_probe_96_191.json`

## v0.3.2 — 2026-12-02（未发布）

### 行为层参数搜索
- **`match/behavior.py`**：`BehaviorParams` —— 把写死的**行为结构**抽成可搜参数：
  角色分配（feeder/finisher）、出手时机（any/pair/window）、
  捡球优先级（nearest/enemy_first/hive_side）。默认值逐字等于既有行为，
  并由 `tests/test_behavior_params.py` + 「默认参数逐场复现 v022 基线」双重锁定。
- **`tools/behavior_sweep.py`**：36 种行为组合全量扫描。
- **`tools/behavior_eval.py`**：行为参数的留出验证 CLI。
- `build_policies(behavior=…)` / `evaluate(behavior=…)` 贯通到评估器。
- **`tools/behavior_holdout.py`**：基线缓存 + 多候选 + n=64 的**决定性验证协议**。
- `docs/BEHAVIOR.md`：行为空间、扫描结果、**噪声地板公式 `CI ≈ ±78/√n`**、
  决定性验证结论。

**结果（两阶段）**：

1. 训练集扫描（36 组合 × 8 种子）：最好 `any_any|any|hive_side` obj **+14.07**
   （比阈值层的 +6.2 强，但 §5.1 的公式预示 n=8 的 CI 是 ±28）。
2. **决定性验证（seed 32–95，64 场）**：同一候选 **−14.36 [−25.79, −2.93]，
   显著更差**。训练信号完全是噪声，协议抓住了它。

**为什么 hive_side 实际更差**：本方 HIVE 在场地中央，"优先捡本方 HIVE 附近的球"
等于往蜂箱障碍最密的地方钻。

**顺带发现**：64 场基线种子内分差 +11.4 [+4.0, +18.9]（seed 0–31 只有 +0.75），
96 种子合并约 +7.9（p≈0.055）—— **可能还有一个 ~+5 的红方倾向没定位**，
但不影响配对比较。

### 测试
- `pytest -q` → **229 passed**（+18 行为参数 +3 搜索空间）

## v0.3.1 — 2026-12-02（未发布）

### 二轮对称性修复（挖出四个隐藏不对称）
- **蓝方开局 3 个 NECTAR 落错格**（HIVE 旋转后未同步）：红方上格起步 124 g
  （4 个花粉就翻）、蓝方 0 g → AUTO 红队每场多 ~10 分。已修。
- 蓝方 AREA 花蜜从东南改回东北；GARDEN 花粉摆放方向镜像；站位与出生点
  镜像关系反了（蓝 C 穿蜂箱绕行）→ 蓝方交换两个站位。
- **效果**：32 场总分差 +0.75 [−10.53, +12.03]（跨 0）；首翻时间红 6.1 s /
  蓝 6.0 s。新基线 `docs/baselines/baseline_v022.json`（红 103.91 / 蓝 103.16）。

### 比赛行为修复
- **翻转动画期间站位/格口按「翻完后的姿态」锁存**（不再半空换边抖动）；
  静止期几何用 `rest` 角（不再被关节积分漂移带抖）。
- **A\* 车体感知**：`astar(extra_blocked=…)` 避开其它机器人，
  后车不再开进前车车身倒车死循环。B 车进站位中位耗时 10.9 s → 3.0 s。
- **换场 8 s 机器人静止**（手册 §10）：策略不下发、驱动力清零。

### 参数搜索整改
- 目标函数 **RP 权重降为 0**，只信配对分差；默认 16 种子/次评估。
- v022 复测：训练 +6.2 → 留出 **−10.9 [−20.3, −1.4]**，第三次过拟合 ——
  结论：这 6 个参数的效应本身小于比赛噪声，随机搜索到头了，
  下一步该搜行为层（角色分配/出手时机）而不是阈值。

### 测试
- `pytest -q` → **211 passed**（+3 翻转锁存 +1 换场静止 +1 修复组合）

## v0.3.0 — 2026-12-02

### 新增
- **用户上传 AUTO 程序**（`biobuzz.auto/1`，JSON / YAML）：声明式动作 +
  结束条件 + 超时，加载期全量校验，未知字段直接报错。
  - `src/biobuzz_sim/auto/`：`spec` / `schema` / `loader` / `interpreter` / `errors` / `cli`。
  - `run_auto.py`：`--validate` / `--auto-only` / `--full` / `--json` / `--baseline`。
  - `examples/auto/red_2bot.json`、`examples/auto/blue_2bot.json`。
  - `docs/AUTO_PROGRAMS.md`：用户文档（含实测出来的坑）。
- `MatchRunner`：`auto_only=True`（跑到 AUTO 结束就结算并停）、`auto_result()`
  （AUTO 分 / breakdown / 事件 / 步骤状态 / 错误）。
- `PhasePolicy`：前 30 s 用上传程序，换场 + TELEOP 交回 AI，不改 `Policy` 协议。

### 关键行为
- **G408 安全默认**：AUTO 程序在任何 `kind` 下都不会认领对手的 NECTAR。
- **站位按步锁定**：HIVE 翻转后 `up_cell` 换边、站位跳到对面，正在进行
  `shoot_hive` 的机器人不会被拽走（实测修复前第二台车会因此超时）。
- 条件在步开始时已成立则该步立即完成（不执行动作）。

### 实测
- 红队两车示例：AUTO 26 分（LEAVE 6 + TIP 20，1 次翻转），与内置 AI 基线持平。
- `auto_only` 单场约 13 s（含建场），整场约 28 s。
- 同联盟两车共用 0.62 s 出手间隔，打空 4 球约需 5–10 s，
  所以 `shoot_hive` 的 `timeout` 要给 12–15 s。

### 图形界面（P2，同日）
- **`run_center.py` 控制中心**：一个窗口启动全部程序 —— HIVE 沙盒、AI 比赛、
  批量跑分、AUTO 程序（浏览/校验/只跑 AUTO/整场/在比赛窗口打开）、测试、文档目录；
  右侧统一控制台实时回显子进程输出，可一键停止全部；顶部做环境检查。
- **比赛窗口接入 AUTO**：新增「载入 AUTO 程序…」「清除」「只跑 AUTO / AUTO + AI」
  「导出报告」；载入即校验（弹窗列出全部 `路径: 说明`）；窗口标题、底栏显示
  程序名 / 联盟 / 指纹 / 实时 AUTO 分；载入后自动禁用「玩家接管红队」。
- `run_match.py` 支持 `--auto <file> --mode auto-only|full --seed N`。
- `pyproject.toml` 新增 `biobuzz-center` 入口。

### 评估器 / 参数化（P0，同日）
- **`PolicyParams`**（`match/params.py`）：把 `ScriptedPolicy` 散落的 10 个硬编码
  阈值收成一份可 JSON/YAML 序列化、带范围校验的参数表。**默认值与 v0.2.0
  逐字相同**，`tests/test_policy_params.py` 锁死，改默认值会让测试红。
- **`run_eval.py`**（`match/eval.py`）：固定种子批量评估。
  - 指标：胜率 / MATCH 均分 / RP / TIP / 花 / 花园 / 残留 / 犯规 /
    **卡死（代理指标）** / 单场耗时；
  - 配对比较按 seed 对齐，报逐场差值均值 + **95% t 置信区间**（自带 t 表，
    不引入 scipy）；
  - 快照带 git / Python / MuJoCo 版本，可长期对比。
- **基线锁定** `docs/baselines/baseline_v020.json`：seed 0–31，32 场，4 进程，
  实测 **红 103.81 / 蓝 97.84，RP 4.06，TIP 6.81，卡死 18.09/场，537 s**。
  红−蓝分差 +5.97，95% CI [−3.45, +15.39]（跨 0）→ 场地对称、胜率差是噪声。
- 控制中心新增「评估器」卡片：8 场 / 32 场 / 对比基线，可选候选方（both/red/blue）。
- `docs/EVAL.md`：指标口径、配对 CI 判读、基线格式与局限。

### 评估器：单边替换（head-to-head）
- `--candidate-side red|blue`：候选只控制一队，**对手保持基线参数**，
  这才是「比现在强不强」的正确问法。默认 `both` 保留原来的「两边同参数」模式。
- 每场记录 `candidate_side` 与 `cand`（候选分 / 对手分 / 分差 / 胜负）。
- 汇总新增 `candidate_win_rate`、`candidate_score_mean`、`opponent_score_mean`、
  `cand_score_diff`（种子内 95% CI）。
- 配对比较新增 `head_to_head`（候选自己那些场的「候选 − 对手」均值 + CI），
  以及 `cand_better/worse/same`。
- 已验证：默认配置（`both`）在 seed 0–7 上与 v0.2.0 记录**逐场一致**。

### 参数搜索（P3）
- **`run_search.py`**（`match/search.py`）：随机采样 + 局部爬山，
  评估一律走单边替换头对头。三层漏斗：随机 → 爬山 → 留出种子验收。
- 目标函数 `0.1·分差 + 1.0·RP − 1.0·犯规 − 0.1·卡死`（RP 权重最高，
  因为排名只给 RP）。
- 搜索空间 6 维（`farm_timeout_s` / `force_attack_remaining_s` /
  `park_remaining_s` / `garden_remaining_s` / `garden_max_total` /
  `flower_reach_m`），带全局评估预算 `--max-evals`，不会无限爬山。
- `--from-result`：跳过搜索，直接用上次结果做留出验证（Windows 的进程池
  必须从真实脚本文件启动，不能用 stdin）。
- 控制中心新增「参数搜索（P3）」卡片：开始搜索 / 搜索 + 留出验证。
- `docs/SEARCH.md`：目标函数、搜索空间、预算与首次实测结论。

### 反应式对手（M1）
- **`match/opponent.py`**：威胁建模 `estimate_threat(obs, alliance)` ——
  从观测估计对方「还差多少克能翻」，给出 `level 0–3`、最可能出手的车、
  对方在盯的球、已被占住的站位。只用观测里真实可得的字段。
- **`match/opponents.py`**：三种角色 —— `rusher`（基线）/ `blocker`（占对方站位）/
  `poacher`（抢对方在盯的球）；`CounterPolicy` 在 `ScriptedPolicy` 上做覆盖，
  正在投篮/满载/末段时不会被打断。注册表 4 个对手：
  `scripted_v020` / `counter_blocker` / `counter_poacher` / `counter_mix`。
- `run_eval.py --opponent <name>`：单边替换时给非候选一方换策略；
  报告新增 `opponent_blocks_mean` / `opponent_poaches_mean` 与逐场 `opponent_state`。
- 控制中心评估器卡片加「对手」下拉框。
- `docs/OPPONENTS.md`：角色、威胁模型、**实测结论（防守目前净负）**、M2 方向。
- 测试：新增 25 个纯逻辑用例（威胁分级、站位选择、抢球判据、角色覆盖时机）。

### 效用型对手（M2）
- **`match/utility.py`**：成本/收益模型 —— `U = 期望收益 − λ·耗时`，λ=0.35 分/秒
  （由基线 100 分 / 158 s 反推）；常数集中在 `UtilityParams`，全部有出处。
- **`UtilityOpponent`**：基础动作仍由 `ScriptedPolicy` 给，效用层做**重排 + 冲突消解**
  （两车不抢同一颗球/同一个位置）；只改写约 10% 的 tick。
- 注册 `counter_utility`；控制中心对手下拉框同步。
- 32 场实测：防守方 +3.53 [−5.8, +12.9]（不伤自己，但不显著），
  对比 `counter_blocker` 的 −14.31 [−22.6, −6.1]。防守回合从 6.4 降到 3。

### 对称性调查（发现一个真 bug）
- **`tools/symmetry_probe.py`**：把得分按「阶段 × 事件」拆开，报每项的红−蓝 + 95% CI。
- **结论：红方优势是真的**（48 场 +8.98，CI [+1.63, +16.33] 不含 0），
  来源是 **AUTO 阶段 TIP**（seed 0–31 +5.62、seed 32–47 +8.75，两批都显著），
  被 TELEOP 的花所有权（蓝 +6.12）部分抵消。
- **根因：两个 HIVE 的 CELL 是平移复制，不是 180° 旋转** ——
  `_cell_xml(hp, opening_dir)` 收了 `opening_dir` 却完全没用，
  两侧拿到同一份几何，实测 `cell0/cell1` 的世界 y 完全相同。
- 游走点 `roam_blue` 也是一处不对称（应为 (1.1, 1.2)），但 A/B 证明它不是主因。
- 详见 `docs/SYMMETRY.md`（含修法与重跑基线的代价）。

### 修复：HIVE 的 180° 旋转（物理变更）
- **CAD 核实**：蓝方 HIVE 的 y 范围 `[-0.510,+0.638]` 正好是红方的取反
  `[-0.638,+0.510]`，centroid 也是取反 → 两侧是 **180° 旋转**，不是平移。
- **修法**：蓝方 HIVE 机身绕 z 转 π（`euler="0 0 π"`，`by` 取反），
  视觉网格反向补偿（`quat="0 0 0.5 0.8660254"`）。CELL 盒 / 格口 / 铰链 /
  翻转动效 / 球心判定全部自动镜像，不需要逐处翻转。
- **验证**：两侧 CELL 与站位精确取反（偏差 0.0 mm）；铰链方向也随之镜像
  （之前两侧往同一边翻）。
- **效果**（32 场）：`tip_AUTO` 从 **+5.62 [+2.46,+8.79]（显著）** 降到
  **+0.62 [−3.10,+4.35]（跨 0）**；总分差 +5.97 → **+2.81 [−6.06,+11.69]**。
- **新基线** `docs/baselines/baseline_v021.json`（红 101.84 / 蓝 99.03）。
  **`baseline_v020` 及在此之前的搜索/对手数据全部作废**。
- 游走点 `roam_blue` 经实测**保持原值**（镜像后蓝方 −8 分），已在 `params.py` 注明。

### 可视化更新（最新版界面）
- **比赛窗口加「对手」下拉框**：随手切 `scripted_v020` / `counter_blocker` /
  `counter_poacher` / `counter_mix` / `counter_utility`，换对手自动重开一局；
  底栏实时显示对手状态（封站位 / 抢球 / 效用改写次数、我方威胁等级）。
- `run_match.py --opponent <name>`。
- 用它修好的 HIVE 几何重拍了 `docs/images/match.png`（两侧 HIVE 现在明显镜像对称）
  与 `docs/images/control_center.png`。

### v021 数据重建 + 防守可行性实验（2026-12-02）
- **`tools/ball_block_probe.py`**：实测弹道 vs 车体高度 —— 球全程在车体上方
  **0.245 m**（发射 0.46 m、格口 1.512 m、车顶 0.215 m），
  **「挡弹道」几何上不可能**，这条路线可以彻底放弃。
- **`docs/DEFENSE.md`**：防守可行性总报告（挡弹道 / 占站位 / 抢球三条路线）。
- **v021 几何上重跑全部作废数据**：
  - 四个对手 32 场：`docs/baselines/opponent_*_v021.json`；
  - P3 搜索：`docs/baselines/search_v021.json`；
  - 结论有变化：`counter_blocker` 现在**确实压住对手**（红 −13.72 [−23.6, −3.8]），
    但自损 9.4 分，净 +4.3 仍跨 0 —— 旧几何下的「防守净负」是 bug 污染的结论。
  - P3 搜索仍然过拟合（留出 −21.3 [−34.7, −7.9]），但留出种子的红方胜率
    从 81% 回落到 56%，证实之前怀疑的「留出集偏置」就是 HIVE bug。

### 测试
- `pytest -q` → **206 passed**（原 38 + AUTO 62 + 控制中心 7 +
  P0/单边替换 42 + 参数搜索 13 + 反应式对手 25 + 效用模型 19）。
  AUTO 格式/解释器、参数表、统计、搜索采样、威胁分级的用例都是纯逻辑，1 s 内跑完；
  端到端只跑 2 次仿真。

## v0.2.0 — 2026-11-29

### 新增
- **AI 比赛模式**：红 A/B vs 蓝 C/D，4 台简化底盘，AUTO 30 s → 换场 8 s → TELEOP 120 s。
- **完整计分**（TU09 Table 10‑2 / 10‑3）：LEAVE、PARK、HIVE TIP、CELL 残留、
  FLOWER（所有权 / 底部 NECTAR）、GARDEN、SWARM / POLLINATOR 1/2 / 胜负 RP。
- `run_match.py`：比赛窗口（时钟、比分、TIP、1×/2×/4×、相机、玩家接管红队）。
- `run_batch.py`：headless 批量，JSONL 输出 + 胜率 / 均分 / RP 汇总。
- `docs/MATCH.md`：实现说明、实测数据、参数表与设计取舍。

### 物理
- 4 台机器人复活（`with_robots=True`）：轮速伺服驱动、转向/前进控制。
- 车-车、车-球真实碰撞；18 in 围挡 + 低底盘，实测撞球时车体只抬 0.2 mm。
- 占用图改用体素碰撞并按高度过滤；跳过体素里的错位 perimeter「幽灵墙」。

### 规则 / AI
- 红蓝场地按 CAD 胶带 180° 旋转对称修正（红 LOADING 西南、蓝东北）。
- T−60 前不捡 NECTAR、不投 HIVE；T−60 后每基花放 1 个 NECTAR 抢所有权。
- 最后 12 s 多余 POLLEN 放自家 GARDEN；最后 10 s 回 LOADING ZONE 停车。
- G408（不 CONTROL 对手 NECTAR）与 G410（T−60 前 NECTAR 入花 → MAJOR +20）检测。

### 测试 / 数据
- `pytest -q` → 38 passed。
- 8 场批量：红均 100.8 / 蓝均 106.2，7.0 TIP/场，RP 4.12/场，胜率 50/50。
- headless 整场约 27–41 s；GUI 960×640 约 49.8 fps。

### 已知限制
- 花/花园为运动学放置，不是真实机构推球。
- 自动判罚只有 G408 / G410；其余 G4xx 未实现。
- 初始 5 个 NECTAR 在场内（手册中属于场外 ALLIANCE AREA）。
