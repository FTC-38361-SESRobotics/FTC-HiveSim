# goBILDA StarterBot (Mecanum) — 硬件对照

来源：官方 TeleOp `BioBuzzStarterbotTeleopMecanum.java` + CAD 实测
（crossbotics `starter-bot-gobilda-strafer.properties`，2026-11）。

CAD 约定：车头 +X，左侧 +Y，轮底触地相对车架中心 z≈−52 mm。

## 电机（DcMotor）

| Driver Station 名 | 实物 | 规格 | 模拟器端口 (A 车) |
|---|---|---|---|
| `left_front_drive` | 左前麦轮 | 5203 19.2:1 → 312 RPM，经 1:1 伞齿 | `m_A0` |
| `right_front_drive` | 右前麦轮 | 同上 | `m_A1` |
| `left_back_drive` | 左后麦轮 | 同上 | `m_A2` |
| `right_back_drive` | 右后麦轮 | 同上 | `m_A3` |
| `intake` | 进球辊（7×48 mm Gecko） | 5203 50.9:1 → 117 RPM | `m_A_intake` |
| `launcher` | 96 mm Hogback 飞轮 | 1:1（去减速箱）≈6000 RPM | `m_A_launch0` |

官方代码：左两侧 `REVERSE`，右两侧 `FORWARD`。
`launcher` 用 `RUN_USING_ENCODER`，目标 1250 ticks/s（28 CPR ≈ 2680 RPM）。

## 连续旋转舵机（CRServo，仅状态/视觉，不进动力学）

| 名 | 作用 | 方向 |
|---|---|---|
| `left_intake_servo` | 前左角 72 mm Gecko | 默认 |
| `right_intake_servo` | 前右角 72 mm Gecko | REVERSE |
| `windmillServo` | 飞轮喂球风车 | REVERSE |

## 传感器

| 名 | 模拟器 | 读数来源 |
|---|---|---|
| `imu` | `imu_A` | 底盘 freejoint 姿态 |
| （电机编码器） | 随各 `m_*` | 关节角 → ×28 ticks/rev |

## 关键尺寸（m）

| 量 | 值 |
|---|---|
| 轮径 | 0.104（104 mm GripForce） |
| 轮心距（左右） | 0.415 |
| 轴距（前后） | 0.258 |
| 轴组相对车架中心后移 | 0.024 |
| 侧轨长 | 0.384（15 孔 U 槽） |
| 整车外包络 | ≈0.452 × 0.452 × 0.309 |

## 质量（公开规格）

| 项 | 值 | 来源 |
|---|---|---|
| Strafer Chassis Kit 组装 | 4269 g | goBILDA 3209-0001-0007 |
| DECODE 麦轮 StarterBot + REV Hub | 6125 g（13.5 lb） | [DECODE Resource Guide](https://www.gobilda.com/ftc-starter-bot-resource-guide-decode/) Assembled Weight |
| REV 12V Slim Battery | 567 g | REV-31-1302 |
| **上场整备（仿真用）** | **6692 g ≈ 6.69 kg** | 6125 g + 电池（Hub 已含在 Assembled） |

BIOBUZZ（2026–2027）麦轮 StarterBot 同为 Strafer + Starter Kit + Hub；仿真按 DECODE 官方 Assembled + 上场电池分配惯量（`physics/robot_mass.py`），不写死高度钉扎。
