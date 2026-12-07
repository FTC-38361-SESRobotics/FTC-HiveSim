# java_shim 对齐真实 FTC SDK 12（适配 TeamCode 真车代码）

> 2026-12-08。目标：**让 TeamCode 里的真车 OpMode 一行不改就能丢进模拟器跑**，
> 不再需要"模拟器专用简化版"。本页说明改了什么、为什么、有哪些语义要记住、
> 哪些 API 是真身哪些是桩。

---

## 1. 为什么做这次适配

此前 `java_shim` 只覆盖了 7 个接口（LinearOpMode / Telemetry / Autonomous /
HardwareMap / DcMotor / Servo / DistanceSensor），是"够跑玩具示例"的最小集。
把 TeamCode 的真车代码（`RobotBB` / `Play_LeavePark` / `biobuzz/*`，对齐
SDK 12 + Pedro Pathing + Limelight）放进来编译，**一次报出 176 个编译错** ——
缺整块导航类、缺迭代式 OpMode、缺 Gamepad/Range/DcMotorEx、缺定位器等。

结论：**模拟器没坏、真车代码也没坏，只是 shim 的 API 面不够**。
于是把 shim 的 API 面补齐到"真车代码 as-is 能编译、能跑"，而不是反过来削真车代码。

---

## 2. 做了什么

### 2.1 编译面：176 错 → 0 错

以**真实 SDK 12 的签名**为准（用 `javap` 对着
`RobotCore-12.0.0-api.jar` / `Hardware-12.0.0-api.jar` 逐个核对构造器、返回类型、
枚举值），新增/重写了 39 个源文件。全树（TeamCode 31 个源文件 + biobuzz 包）
对 shim 编译 **0 错**，产出 113 个 `.class`。

新增的 API 面（按包）：

| 包 | 新增内容 |
|---|---|
| `...external.navigation` | `AngleUnit` `DistanceUnit` `CurrentUnit` `YawPitchRollAngles` `Pose2D` `Position` `Pose3D` |
| `...eventloop.opmode` | **`OpMode`（迭代式）** `TeleOp` `Disabled`；`Autonomous` 补 `group`/`preselectTeleOp` |
| `...hardware` | `Gamepad`（全字段）`DcMotorSimple.Direction` `DcMotorEx` `Range` `TouchSensor` `IMU` `ServoImplEx` `GoBildaPinpointDriver` |
| `com.qualcomm.hardware.limelightvision` | `Limelight3A` `LLResult` `LLResultTypes` `LLStatus`（桩） |
| `com.pedropathing.*` | `Pose` `PoseFactory` `Paths` `Path` `PathBuilder` `Follower`（桩） |

关键签名纠正（旧 shim 与真机不一致、会误导程序）：

- `DcMotor.getCurrentPosition()` 返回 **`int`**（旧 shim 是 `double`）；
- `Telemetry` 接口在 `org.firstinspires.ftc.robotcore.external`（旧 shim 放错包）；
- `OpMode extends OpModeInternal`：`hardwareMap` / `telemetry` / `gamepad1/2` / `time`
  是父类字段，不是 OpMode 自己的；
- `YawPitchRollAngles` / `Pose2D` 构造器带**单位参数**（`AngleUnit` / `DistanceUnit`）。

### 2.2 运行面：迭代式 OpMode 也能跑

`JavaLauncher` 原来只收 `LinearOpMode`，`Play_LeavePark`（`extends OpMode`
迭代式）根本起不来。现在按真实生命周期驱动：

```
init() → init_loop()×3 → start() → loop()×N（每轮 stepOnce）→ stop()
```

每轮回调后 `stepOnce()` 提交功率并等模拟器走一步，与 `LinearOpMode.sleep()`
的步进节奏一致。`LinearOpMode` 路径不变。

### 2.3 端口映射：`inverted` 与多文件

- **YAML `motors.*.inverted`**：`true` = 接线反了，`DcMotorImpl` 的 `wiringSign`
  取反。经 `ports.json` 的 `motor_inverted` 灌进 `HardwareMap.MOTOR_INVERTED`。
- **多文件编译**：`run_java_auto.py` 的 `compile_program` 加 `-sourcepath`
  （自动带上同包的 `PlayCore.java` / `RobotBB.java`），并支持
  `FTC_EXTRA_SOURCEPATH` 环境变量补源码根。单文件入口即可带上整个工程。
- **`pinpoint` 传感器**：新增 goBILDA Pinpoint 里程计 kind，占 3 槽输出
  世界系 (x 米, y 米, yaw 弧度)，`GoBildaPinpointDriver` 按此约定读。

### 2.4 校验

`tools/robot_config.py`：`_CLASS_TO_SECTION` 补 `GoBildaPinpointDriver` / `Limelight3A`；
`validate` 校验 `inverted` 必须是布尔值；`SENSOR_PORTS` 注册 `pinpoint`。

---

## 3. 必须记住的语义

### 3.1 方向（M2'，写在 `DcMotorImpl` 类注释里）

模拟器总线约定"每轮 `+` = 车头前方贡献"。真实代码里的 `setDirection(REVERSE)`
（安装镜像/接线补偿）在模拟器**不改变功率符号，只翻编码器读数符号**；
只有 YAML `inverted: true` 才是"接线反了"的建模（`wiringSign`，功率上取反）。

这样设计的收益：真车 `RobotBB`（用 `DIR_*` + `setDirection(REVERSE)`）与
模拟器侧"方向重置"写法的 `SimLeavePark`，在总线上得到**同一组值、轨迹一致**。
`RUN_TO_POSITION` 走 `autoPilotAll()` 每步闭环（`bus = dirSign*sign(err)*|power|`）。

### 3.2 时钟

- `LinearOpMode.sleep()` / `getRuntime()` / `OpMode.getRuntime()` → **模拟钟**（可控）。
- `System.nanoTime()` → **墙钟**。短阻塞脉冲（如发射 250ms 忙等）语义与真实一致；
  **长超时会因步进节奏漂移** —— 这是已知保真度缺口，真机上用墙钟做长超时的代码
  在模拟里时长可能略偏。

### 3.3 传感器

| kind | 槽 | 含义 |
|---|---|---|
| `distance` | 1 | 车头 raycast 距离（米） |
| `color` | 1 | 车头最近球/地面颜色 |
| `touch` | 1 | 车头是否接触 |
| `imu` | 3 | yaw/pitch/roll（弧度） |
| `pinpoint` | 3 | 世界系 x(米)/y(米)/yaw(弧度)，**真值**（无轮滑漂移） |

---

## 4. 受支持的 API 子集与桩

**真身（有行为）**：电机（功率/编码器/RTP 闭环）、舵机、触碰、IMU、
Pinpoint 里程计、距离、颜色、Gamepad 字段、Range、Telemetry、导航换算类。

**桩（能编译、恒无效/空转，不报错）**：

- `Limelight3A` —— `getLatestResult()` 恒 `isValid()==false`（模拟器没有视觉）；
- `com.pedropathing.*` —— `Follower` 全空转（Pedro 是纯算法库，需要真里程计喂）。

> 用到视觉/自动瞄准、Pedro 自动路径的代码能编译注册、能跑，但**视觉与路径跟不会生效**。
> 这两块要真效果，得在模拟器里另建相机/路径模型，超出本次范围。

---

## 5. 怎么跑真车代码

```bash
# 单文件入口（自动带上同包 PlayCore/RobotBB）
python run_java_auto.py TeamCode/.../Play_LeavePark.java --config robot38361.yaml

# 跨工程引用时补源码根
FTC_EXTRA_SOURCEPATH=TeamCode/src/main/java python run_java_auto.py ...
```

回归基线（`tools/模拟器/hivesim-bridge/run_hivesim_demo.py`，4 场景全绿）：
纯开环保底 / 闭环降级链 / 闭环收敛 / 名字阴性验证。

---

## 6. 仍然与真机不同的地方（诚实清单）

1. **视觉与 Pedro 路径**：桩化，不生效（见 §4）。
2. **长墙钟超时漂移**（见 §3.2）。
3. **模拟器无横移 `vy`**：`wheels_to_vx_wz` 只解 vx/wz，横移段的闭环到不了
   （PARK 含横移会降级，属预期）。
4. **Pinpoint 是真值**：没有轮滑/漂移/累积误差，闭环收敛比真机理想。
