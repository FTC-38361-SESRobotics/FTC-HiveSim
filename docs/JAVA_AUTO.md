# FTC Java 程序在模拟器里运行：端口映射与硬件抽象

> 2026-12-04 制定。对应需求：用户上传**单个 `.java`** 的 FTC AUTO 程序，
> 由模拟器编译运行；**每个端口的用途由用户自己指定**（电机/舵机/传感器）。

---

## 1. 为什么需要映射

真实的 FTC 程序这样拿硬件：

```java
DcMotor leftFront = hardwareMap.get(DcMotor.class, "leftFront");
leftFront.setPower(0.6);
```

`"leftFront"` 是用户在 **Driver Station 配置里起的名字**。它背后是
「哪种设备 + 哪个 Hub + 哪个端口」。而模拟器里对应的是 MuJoCo 的**执行器名/关节名**：

```
m_A0   m_A1   m_A2   m_A3      ← 4 个驱动轮
m_A_intake  m_A_intake2        ← 进料
m_A_launch0 m_A_launch1        ← 发射
```

**两边名字毫无关系，所以必须有一张映射表。**

---

## 2. 决定：用户显式指定（方案 b）

不做「按名字猜」。理由：

- 猜错不会报错，会**静默地转错轮子**，用户很难发现；
- 真实机器人上端口接错是要重新插线的，用户本来就知道自己接了什么；
- 显式表本身就是文档，老师/队员可以直接对照。

---

## 3. 映射表格式

一个 YAML（或 JSON）文件，每个 `RobotConfig` 一份：

```yaml
# robot_config.yaml  —— 用户在 Driver Station 里配置的名字 → 模拟器端口
name: "TeamCode 主控配置"

motors:
  leftFront:
    sim: m_A0
    kind: drive
    inverted: false        # 与真实机器人一致：装反了就填 true
  rightFront:
    sim: m_A1
    kind: drive
    inverted: true
  leftBack:
    sim: m_A2
    kind: drive
    inverted: false
  rightBack:
    sim: m_A3
    kind: drive
    inverted: true
  intake:
    sim: m_A_intake
    kind: intake
  shooter:
    sim: m_A_launch0
    kind: launch
  shooter2:
    sim: m_A_launch1
    kind: launch

servos:
  hood:
    sim: servo_A_hood
    kind: positional
    range_deg: [0, 180]
    max_speed_deg_s: 240
  claw:
    sim: servo_A_claw
    kind: positional
    range_deg: [0, 180]

sensors:
  distanceFront:
    sim: sensor_A_front
    kind: distance
    unit: cm
  colorIntake:
    sim: sensor_A_color
    kind: color
  imu:
    sim: imu_A
    kind: imu
  touchLeft:
    sim: sensor_A_touch
    kind: touch
```

### 字段说明

| 字段 | 必填 | 说明 |
|---|---|---|
| `sim` | ✅ | 模拟器侧的名字（下表列出全部可选值） |
| `kind` | ✅ | 设备类别，决定物理行为 |
| `inverted` | 电机可选 | 与 FTC 的 `setDirection(REVERSE)` 独立，这里表达**接线**反了（`true` → `DcMotorImpl` 的 `wiringSign` 取反） |
| `range_deg` | 舵机必填 | 舵机行程，超出会被夹紧 |
| `max_speed_deg_s` | 舵机可选 | 默认按真实数字舵机 240 °/s |

---

## 4. 模拟器侧可选端口（唯一真源）

**电机**（`kind`：`drive` / `intake` / `launch`）

| `sim` 名 | 关节 | 物理含义 |
|---|---|---|
| `m_<车>0` … `m_<车>3` | `wheel_<车><i>_j` | 4 个驱动轮 |
| `m_<车>_intake` | `intake_<车>0` | 进料辊 1 |
| `m_<车>_intake2` | `intake_<车>1` | 进料辊 2 |
| `m_<车>_launch0/1` | `launch_<车>0/1` | 发射轮 |

`<车>` = `A` / `B`（红队）或 `C` / `D`（蓝队）。

**舵机**（投影到 MuJoCo 需要新增 `position` 执行器，阶段 1 做）

**传感器**（阶段 1 实现，阶段 0 只定名）

| `sim` 名 | kind | 模拟方式 |
|---|---|---|
| `sensor_<车>_front` | `distance` | MuJoCo raycast |
| `sensor_<车>_color` | `color` | 按最近球/地面颜色计算 |
| `imu_<车>` | `imu` | 四元数 → yaw/pitch/roll（3 槽） |
| `sensor_<车>_touch` | `touch` | 接触力 > 阈值 |
| `sensor_<车>_pinpoint` | `pinpoint` | goBILDA Pinpoint 里程计：世界系 x/y/yaw（3 槽，真值） |

---

## 5. 校验规则（编译前就报错）

映射表必须通过以下检查，**不通过就直接拒绝，不进编译**：

1. 每个 `sim` 名必须在上表里存在；
2. 同一个 `sim` 不能被两台设备重复占用；
3. `kind` 必须与 `sim` 的类别匹配（不能把传感器接成电机）；
4. 舵机必须有 `range_deg`；
5. **用户程序里 `hardwareMap.get(...)` 用到的每个名字，都必须在这张表里**
   —— 这一条最有用：它把「程序里写错名字」变成编译期错误，而不是运行时静默失败。

> 第 5 条需要静态扫描 Java 源码里的字符串字面量（阶段 1 做），
> 阶段 0 先用正则粗扫，够用。

---

## 6. 与 shim 的关系

```
用户 .java  ──┐
              ├── javac -cp shim.jar ──► .class ──► JVM（虚拟硬件总线）
映射表 .yaml ─┘                                        │
                                                       ▼
                                            Python 模拟器（MuJoCo）
```

shim 里的 `HardwareMap.get(Class, name)` 只做一件事：
**按 name 去映射表里查 `sim` 名**，查不到就抛异常（对应上面第 5 条）。

---

## 7. 阶段 0 的实际产出（已完成）

| 产物 | 说明 |
|---|---|
| **JDK 17** | Temurin 装在 `C:\Program Files\Eclipse Adoptium\jdk-17.0.21.10002-hotspot` |
| `java_shim/src/` | 7 个 FTC 接口替身：`LinearOpMode` / `Telemetry` / `Autonomous` / `HardwareMap` / `DcMotor` / `Servo` / `DistanceSensor` |
| `tools/robot_config.py` | 端口映射加载 + 校验 + 与 Java 源码交叉检查 |
| `tools/env_check_java.py` | 环境自检：找 JDK、编 shim、编示例 |
| `examples/java/` | 端口配置示例 + FTC 风格 AUTO 程序 |
| `tests/test_java_auto_stage0.py` | 16 个测试 |

### 7.1 阶段 0 实测踩到的两个坑

**坑 1：`javac` 默认按平台编码读源码。**
中文 Windows 上是 GBK，用户源码里的**中文注释会让编译直接失败**：

```
错误: 编码 GBK 的不可映射字符 (0x84)
```

→ 编译管线必须**强制 `-encoding UTF-8`**。

**坑 2：扫描 `hardwareMap.get` 的正则把类名吃成了 `class`。**
`Servo.class` 被拆成 `cls="class"`，导致**类型检查全部失效**（电机当舵机用也不报错）。
→ 正则改成先捕类名、再可选吃掉 `.class`，并加注释剥离。

这两个坑都已写进测试，防止回退。

### 7.2 当前校验能力

```
$ python tools/robot_config.py --list-ports          # 列全部可用端口
$ python tools/robot_config.py my_robot.yaml         # 配置自检
$ python tools/robot_config.py my_robot.yaml --java Auto.java   # 交叉检查
```

实测能抓：

- 端口重名（两台设备抢 `m_A0`）
- 端口不存在（`m_A99`）
- 类别不符（进料电机声明成 `drive`）
- 舵机缺 `range_deg`
- **Java 里写了配置表没有的名字**（`shooterTypo`）
- **Java 里把电机当舵机取**（`hardwareMap.get(Servo.class, "leftFront")`）

---

## 8. 阶段 1：硬件行为与进程通信（已完成）

### 8.1 用法

```bash
python run_java_auto.py examples/java/DriveBack.java \
    --config examples/java/robot_config_A.yaml
```

输出：

```json
{
  "ok": true, "ticks": 361, "returncode": 0,
  "moved_m": 0.135,
  "trace": [{"t": 0.104, "x": -1.2765, "y": -0.4318}, ...]
}
```

### 8.2 链路

```
javac（UTF-8）→ java biobuzz.JavaLauncher
    → 共享内存 cmd.bin / state.bin 严格交替
    → 每 4 ms：Java 写功率 → Python 步进 MuJoCo → 写回编码器
```

| 组件 | 文件 |
|---|---|
| 共享内存协议 | `src/biobuzz_sim/javaauto/bus.py` + `java_shim/.../SharedBus.java` |
| 主循环 / controller 接管 | `src/biobuzz_sim/javaauto/runner.py` |
| 硬件实现 | `java_shim/.../DcMotorImpl.java` / `ServoImpl.java` / `HardwareMap.java` |
| 启动器 | `java_shim/src/biobuzz/JavaLauncher.java` |

### 8.3 阶段 1 踩到的四个坑（都已修 + 加测试）

| # | 坑 | 症状 | 修法 |
|---|---|---|---|
| 1 | **mmap 看不到普通写** | Java 永远等不到 tick，卡死 | Python 也改成 mmap 写 |
| 2 | **JVM stdout 是 GBK** | Python 按 UTF-8 解码抛异常，exit code 丢失 | Java 强制 UTF-8 + `-Dfile.encoding` |
| 3 | **`world.controller` 被内置 AI 覆盖** | 功率送达但车纹丝不动 | 把 Java 驱动挂进 `controller` 回调 |
| 4 | **`communicate()` 调两次** | returncode 被覆盖成 1 | 只在收尾统一读一次 |

另外还修了一个**运动学 bug**：`wz` 乘了 `abs(lin)`，导致「原地转」时角速度为 0。

### 8.4 时钟验证

`SleepTest`：`sleep(1000)` 后 `getRuntime()` = **1.0000000079 s**。
模拟时间严格按控制周期推进，不受墙钟/机器负载影响 —— 这是 AUTO 30 s 可信的前提。

### 8.5 一个必须知道的物理事实

模拟器里 A 车起点 x=−1.245，往 ±x 各只有 ~0.4 m 就撞（蜂箱 / 场地墙）。
**满速 2.19 m/s 会在 0.25 s 内撞上去** —— 这不是 bug，是真实几何。
写测试程序时必须给合理速度与时长。

---

## 8.5 控制中心 GUI（阶段 3a / J1，已完成）

不必记 CLI。打开控制中心后用左侧 **「Java AUTO（FTC OpMode）」** 卡片：

```bash
python run_center.py
```

| 按钮 | 行为 |
|---|---|
| 填示例 | 填入 **双车** `DualShoot.java` + `robot_config_AB.yaml` |
| 校验 | `tools/robot_config.py … --java …`（端口表 + 与源码交叉检查） |
| 只跑 AUTO | `run_java_auto.py --mode auto-only` → `logs/java_auto_*.json` |
| 整场 | `run_java_auto.py --mode full`：AUTO=Java，换场后 TELEOP=内置 AI |
| 实时观看 | `run_java_auto_view.py`（目前只看 AUTO 段；倍速默认 2×） |

环境条会显示 JDK 是否找到。JSON 例程仍用上一张「AUTO 程序（JSON / YAML）」卡片。

---

## 8.6 双车 Java AUTO（J2，已完成）

单车开局预装 **4 花粉**（99.6 g），翻转阈值 **199.2 g = 8 花粉**，
所以 AUTO 要翻 HIVE **必须两台车都开火**。

### 做法（一份 `.java` + 一份 YAML）

不另开进程：YAML 里同时声明 A、B 的电机名 → 模拟器按 `m_A*` / `m_B*`
拆成两套 `(vx, wz)` 与发射。程序里用不同名字取硬件即可。

```bash
python run_java_auto.py examples/java/DualShoot.java \
    --config examples/java/robot_config_AB.yaml --json logs/dual.json
```

| 文件 | 作用 |
|---|---|
| `examples/java/robot_config_AB.yaml` | `leftFrontA`→`m_A0` … `shooterB`→`m_B_launch0` |
| `examples/java/DualShoot.java` | A/B 同步走位后双发射 |

**验收**：AUTO ≥26 分（LEAVE 6 + TIP 20）；`tests/test_java_auto_dual.py`
有分车功率单测 + `@pytest.mark.slow` 端到端。实测 `DualShoot` tip @ ~12 s。

单车示例 `AutoShoot.java` + `robot_config_A.yaml` 仍可用于调试走位；
开局朝上格常有 ~124 g 底载，单车打空 4 花粉有时也能翻 —— 但双车才是稳妥策略。

### 协议坑（2026-12-05）

Java `SharedBus.ackedSeq()` 必须读 **state 头固定偏移 36**
（与 Python `STATE_HEADER` 的 `acked_seq` 对齐）。
曾误写成 `36 + 8*n_motor`，读到编码器位型 → `waitNextTick` 立刻放行 →
程序在墙钟里瞬间跑完、车几乎不动。回归：`tests/test_java_bus_layout.py`。

---

## 8.7 整场接力（J3，已完成）

```bash
# 只跑 AUTO 30 s
python run_java_auto.py examples/java/DualShoot.java \
    --config examples/java/robot_config_AB.yaml --mode auto-only

# AUTO(Java) → 换场 8 s 清功率 → TELEOP(内置 AI) 共 158 s
python run_java_auto.py examples/java/DualShoot.java \
    --config examples/java/robot_config_AB.yaml --mode full \
    --json logs/java_full.json
```

| 阶段 | 谁开车 |
|---|---|
| AUTO 0–30 s | 用户 Java（对手联盟始终是内置 AI） |
| TRANSITION 8 s | 无人；驱动力清零 |
| TELEOP 120 s | 双方都是内置 `ScriptedPolicy` |

报告顶层含 `auto`（与 auto-only 同字段）+ `match`（总分 / RP / teleop_points）。
同 seed 下 `full.auto.*` 必须与 `auto-only.auto.*` 一致
（`tests/test_java_auto_full.py`）。

**实现要点**：AUTO 结束后关掉 Java 的 `_apply_mecanum` 覆盖，
再把用户联盟策略从 `_Null` 换成 `ScriptedPolicy`；
否则 AI 的轮速会被清成 0。

---

## 8.8 准度 / 互扰 / 观感速度（2026-12-05）

| 问题 | 修法 |
|---|---|
| 投球不准 | Java 开火加**站位 + 朝向门禁**；`AutoShoot` 改走真站位 s0≈(-0.62,+1.27) 并对准格口 |
| 双车互撞 | `DualShoot` **分走廊**：B 先南撤东进让路，A 走 AutoShoot 西站位；seed0 ≈ **26 分** |
| 实时窗偏快 | 默认改为 **1×**；窗口内 **暂停 / 0.5×1×2× / 滑条**；控制中心可设初始倍速 |
| 整场观赛 | `--mode full`（控制中心选「整场」）：AUTO 后继续 TELEOP，共用相机预设 |

确定性计分仍用 `run_java_auto.py`（`hold_ticks=1`）。实时窗追求观感，勿与 headless 逐 tick 对比轨迹。
窗口快捷键：**P** 暂停/继续；**1–5** 视角。详见 [`docs/VIEWER.md`](VIEWER.md)。

---

## 9. 阶段 2：跑满 30 秒并出分（已完成）

### 9.1 用法与输出

```bash
python run_java_auto.py examples/java/AutoShoot.java \
    --config examples/java/robot_config_A.yaml --json logs/out.json
```

输出**与 `run_auto.py` 同格式**（顶层 `auto` / `match`）：

```json
{
  "sim_seconds": 30.0,
  "auto": {
    "auto_points": 26,
    "breakdown": {"leave": 2, "leave_points": 6,
                  "park": 0, "park_points": 0,
                  "tips": 1, "tip_points": 20},
    "language": "java", "mode": "auto_only",
    "events": [...], "errors": []
  }
}
```

### 9.2 实测成绩（纯 Java 写的程序）

| 程序 | AUTO 分 | 说明 |
|---|---|---|
| `SimpleDrive` | 6 | 两车 LEAVE |
| `AutoPark` | 11 | LEAVE 6 + PARK 5 |
| **`AutoShoot`** | **26** | LEAVE 6 + **TIP 20（一次翻转）** |

26 分与内置 AUTO 程序基线一致 —— 用户程序与内置 AI 用同一套计分。

### 9.3 传感器回读（`javaauto/sensors.py`）

| 类型 | 算法 |
|---|---|
| `distance` | MuJoCo raycast（车头前方 0.25 m 起） |
| `touch` | 同上，距离 < 6 cm 判为按下 |
| `color` | 车头前方 30 cm 内最近的球决定（花粉/花蜜/地面） |
| `imu` | 车身四元数 → yaw / pitch / roll |

### 9.4 伺服（重要约束）

**舵机是固定的视觉件，不进物理。**

2026-12-04 实测：给舵机加可动关节后，MuJoCo 报
`Nan/Inf or huge value in QACC`，**整车物理被毁，车完全不动**；
改成渐进移动也一样。简化底盘是验证过最稳的组合，
不该为视觉件引入新动力学。

所以 `Servo.setPosition()` 只记录状态、`getPosition()` 原样读回，
语义完整但不影响物理与计分。测试
`test_servo_joints_are_visual_only` / `test_robot_drives_after_servo_addition`
锁死这一点。

### 9.5 超时

| 机制 | 行为 |
|---|---|
| 模拟时钟 | `sleep()` 走模拟时间，程序写多少就推进多少 |
| 跑满 30 s | 程序提前结束后功率清零，**继续模拟到 AUTO 结束** |
| 墙钟安全阀 | `--wall-budget 180`：程序陷入不 `sleep` 的死循环时强杀 |

### 9.6 一个必须知道的设计事实

模拟器的发射**不是「电机一转就出一个球」**，而是真实弹道：
车的位置与朝向决定球能否进格。实测：

- 站位 (−0.62, **1.27**) 处有北墙障碍，车心最多到 y≈1.05
- 从 (−0.68, 1.05) 射，55° 弹道裕度只有 +0.085 —— 打不进
- 从 **(−1.20, 1.05)** 射，裕度 +0.525 —— 一次进格并翻转

这是真实 FTC 里「站位」之所以重要的原因，程序必须考虑。

---

## 10. 阶段 0 的边界

✅ 本阶段做：

- 定下上表的格式与校验规则
- 写 **`tools/robot_config.py`**：加载 + 校验映射表 + 和 Java 源码交叉检查
- 装好 JDK、验证 `javac` 能编一个 FTC 风格的最小示例
- 写环境自检脚本 `tools/env_check_java.py`

❌ 本阶段不做（留给阶段 1）：

- 真正实现 shim 的 `DcMotor` / `Servo`
- 进程间通信
- 把电机功率送进 MuJoCo
