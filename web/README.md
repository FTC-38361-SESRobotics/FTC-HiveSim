# 浏览器网页版（BIOBUZZ Simulator）

> **是什么**：单文件 HTML 的 BIOBUZZ 浏览器模拟器——在网页里开车打整场游戏。
> **怎么用**：双击 `simulator.html` 用浏览器打开即可，无需联网、无需安装（离线单文件，约 1 MB）。
> **放这里的原因**：2026-12-04 并入本仓库，作为 HiveSim 家族的"网页版/开车练手版"统一入口。

## 能做什么

- **开车**：mecanum 底盘 + PIDF，键盘（WASD / 方向键）、触屏、手柄都能控制
- **完整 BIOBUZZ 玩法**：POLLEN / NECTAR / HIVE TIP / CELL / FLOWER / GARDEN / PARK / LEAVE 全套要素
- **比赛流程**：计时、比分 HUD、AUTO 模式（"(AUTO ON)"）、多机器人同场
- **机器人库**：内置 HIVEMIND、goBILDA STARTERBOT 等车型（由 RUCKUS Robotics 147 加入）

## 三份模拟器分工（Team 38361 全家桶）

| 工具 | 位置 | 干什么 |
|---|---|---|
| **网页版（本目录）** | `FTC-HiveSim/web/simulator.html` | 操作手练车感、熟悉场地和得分流程，浏览器即开即玩 |
| **HIVE Sim 引擎（本仓库主体）** | `run.py` / `run_match.py` / `run_batch.py` | 策略推演：真实物理、4 车 AI 对抗、TU09 全量计分+RP、批量仿真出数据 |
| **Java 逻辑测试床** | `BIOBUZZ-Coding` 仓库 `tools/模拟器/03-java` | 自动程序状态机回归（1200+ 断言）+ SimTrace 时间线，上车前验代码 |

## 计分一致性核对（2026-12-04）

与本仓库 `docs/MATCH.md`（TU09 Table 10-2）对照，网页版可见计分常量一致：
LEAVE = 3 分 ✓、HIVE TIP = +20 分 ✓。
（网页版帮助文案里的 "CELL 20 x 14 x 12.04 IN" 是格子**尺寸**、"PARK, 45-65 POINTS" 是示例总分，均非计分值。）

## ⚠️ 来源与授权说明

- 本文件是**第三方作品**，2026-11-24 由队内获得（原始文件 `simulator.html`），原作者未在文件内声明 license 或版权信息。
- 文件内署名：机器人模型 HIVEMIND / goBILDA STARTERBOT 由 **RUCKUS Robotics 147** 加入。
- **离线脱敏（HiveSim 分发）**：已去掉 Supabase 心跳/机器人上报/banwall、GoatCounter、Cloudflare beacon、Google Fonts CDN；社交/Discord 外链已切断。浏览器里可纯离线打开。
- 仅用于 Team 38361 内部教学与练习。**若你是原作者并希望移除或加署名，请联系我们，立即处理。**
- 队内注意：因为无 license，本文件随**公开仓库**分发存在权利瑕疵——如介意，可把本仓库转私有，或把 `web/` 挪到私有仓库。
