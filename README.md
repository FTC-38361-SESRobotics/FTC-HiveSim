# BIOBUZZ HIVE Sim

FTC 2025-26 赛季 «BIOBUZZ» 的 HIVE 仿真程序。

**作者**：FTC 38361

## 这是什么

一个能玩的 HIVE 模拟器。往朝上的格子里投花粉和花蜜，攒够了 HIVE 就会翻过去，
翻到另一边还能继续投。

![BIOBUZZ HIVE Sim 运行截图](docs/images/screenshot.png)

## 怎么用

**Windows 下双击 `run.py`**，或者在仓库文件夹里打开命令行：

```bash
python run.py
```

第一次跑之前装依赖：

```bash
pip install mujoco numpy pyyaml pillow
```

装成包以后也可以用命令启动（推荐，顺便能用上测试和 lint）：

```bash
pip install -e ".[dev]"
biobuzz-sim          # 或者 python -m biobuzz_sim
```

### 环境要求

| 项目 | 要求 |
|---|---|
| Python | 3.10+ |
| MuJoCo | 3.x / 4.x（`mujoco>=3.0,<5`） |
| 显卡 | **需要可用的 OpenGL 3.1+**；虚拟机、远程桌面、老驱动下 3D 画面起不来 |

如果启动失败，程序会弹窗说明原因（依赖没装 / 没有 OpenGL），不再只丢一串 traceback。

### 打开的窗口

- **左边黑框**：3D 画面。按住左键拖动转视角，滚轮缩放。
- **红色 HIVE / 蓝色 HIVE**：点一下切换你要投哪一边。
- **数量滑条 / 预设按钮 1·4·7·8·10**：一次投几个球。
- **投花粉 / 投花蜜**：把球投进当前选中那边的格子。
- **清空重来**：所有球回原位，HIVE 回正，比赛时钟清零。
- **暂停 / 1× 0.5× 0.1×**：暂停物理、慢放观察翻转过程。
- **开始比赛**：启动比赛时钟（AUTO 30 s → 换场 8 s → TELEOP 120 s，手册 §10），
  再点一次暂停；读数栏会显示当前阶段、剩余时间和比分（每次翻转 20 分）。
- 底部绿字：比分、阶段倒计时、两边的角度、格子里有多少克球、翻了几次、还剩几个球、帧率。

窗口可以随便拉大，画面会跟着变清晰。

### 球怎么才会翻

HIVE 是**真物理**翻的，不是播动画：

- 质心在铰链轴正上方 20 mm → ±30° 两个稳定位，0° 是死点
- 两端 ±30° 硬限位（框架挡块），铰链库仑摩擦 0.46 N·m（挡块 + 阻尼器）
- 朝上格里的球压在格底产生力矩，够了才越过死点；越过后重力接管，自己甩到对侧

标定结果与手册 §9.6 一致：**8 个花粉（199 g）或 5 个花蜜（207 g）才翻**，
7 个花粉（174 g）/ 4 个花蜜（165 g）只把 HIVE 顶离挡块一点，不翻。
翻过去后球会从旧格倒出来，所以可以接着往新的朝上格投、反复翻。

## 开发

```bash
pip install -e ".[dev]"
pytest -q          # 44 个测试，headless，不需要 OpenGL
ruff check src tests run.py
```

目录结构：

```
src/biobuzz_sim/
  physics/mj_match.py     MuJoCo 世界：场地、HIVE、56 个球、物理翻转、计分
  physics/cell_geometry.py CELL 碰撞盒（唯一来源，mj_match 与测试共用）
  physics/mj_scene.py     把 CAD 导出的 OBJ 装进 MJCF（纯视觉）
  physics/nav.py          占用栅格 + A*（机器人已停用，当前不被调用）
  physics/robot_model.py  精细机器人 MJCF（同上，存量代码）
  match.py                比赛时钟/阶段/计分（AUTO → 换场 → TELEOP）
  config/                 physics_config.yaml + 参数加载
  gui/sandbox.py          Tkinter 界面 + 实时渲染循环
assets/field/             CAD 导出的场地/HIVE 网格与碰撞数据
```

## 历史版本

### v0.1.2
- **HIVE 翻转改成真物理**（这是最大的改动）：铰链 ±30° 硬限位 + 库仑摩擦
  0.46 N·m + 质心在铰链轴正上方 20 mm 的双稳布局。球压在格底产生力矩，
  够了才越过死点，越过后重力接管甩到对侧 —— 不再是按曲线写 qpos 的动画。
  起翻时补一次 0.55 s 的「阻尼器松脱」力矩（纯物理在正/反向之间不对称，
  实测反向要 16 个球才翻），之后的翻转全程物理积分。
- 标定结果与手册 §9.6 一致：8 个花粉 / 5 个花蜜才翻，7 个花粉 / 4 个花蜜不翻；
  翻过去后球从旧格倒出，可以继续投新的朝上格、反复翻。
- **投球瞄点改成内腔中心**：原来瞄「格口往里 5 cm」，这个偏移沿格口法线算，
  HIVE 翻到另一侧后落点会偏到格口外沿，导致「翻过去之后再投球推不回来」。
- **比赛层**：新增 `match.py`（`MatchClock`）。AUTO 30 s → 换场 8 s →
  TELEOP 120 s，界面加「开始比赛」按钮，读数栏显示阶段、倒计时和比分
  （每次翻转 20 分），翻转会写进带时间戳和阶段的事件日志。
- 配置：`physics_config.yaml` 新增 `com_offset_in` / `joint_friction_n_m` /
  `joint_limit_solref`；旧的 `overcenter_stiffness` / `stiction` / `hold_torque` /
  `kinetic_torque` / `ballast_*` / `damper_*` 标成「历史标定残留，不参与计算」。
- 测试：44 个（新增物理翻转阈值 / nectar 等价 / 硬限位 / 比赛时钟共 18 个）。

### v0.1.1
- 修复：预设按钮（1/4/7/8/10）只移动滑条、不改实际投放数量
  （`tk.Scale.set()` 不触发 `command`）
- 修复：`score()` 的翻转次数永远是 0 —— 一次翻转只有 60°，按「累计转角 // π」
  计数永远到不了 π；改为状态机计数，读数栏也显示翻转次数
- 修复：每帧 `int(dt / timestep)` 截断少算一个子步，仿真比墙钟慢 12%
  （实测 14 s 墙钟只推进 12.3 s）；改成累计余数，长跑不漂移
- 修复：启动失败（缺依赖 / 无 OpenGL）时静默退出 → 现在弹窗说明原因
- 修复：`collision_parts.json` 的四元数是 xyzw，原来按 wxyz 解包（朝向全错）；
  `wheel_contacts` 找的 geom 名字不存在
- 新增：CI（ruff + pytest，Windows × Python 3.10/3.11/3.12）、
  19 个回归测试、`pyproject` 的 ruff/pytest 配置
- 文档：`sandbox.py` / `mj_match.py` 的文件头不再声称「翻转由刚体动力学产生」
  （实际是状态机动画），并标明机器人模块当前停用

### v0.1.0
- 第一个能用的版本
- 红蓝两个 HIVE，各自独立翻转，可以反复翻
- 花粉（黄）和花蜜（红/蓝）分开投
- 载荷按重量算：8 个花粉或 5 个花蜜触发翻转
