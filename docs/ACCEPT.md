# 如何验收（融合终端）

## 一句话

```powershell
cd local
python run_accept.py
```

进入彩色 REPL 后按屏幕上的 **推荐验收路线** 走；或先 `auto all` 再开 GUI。

## 它融合了什么

| 块 | 终端里怎么验 |
|---|---|
| 环境 / 版本 / CAD 开关 | `env` |
| pytest 人手·AIM·视觉·物理 | `auto pytest_manual` / `auto pytest_physics` |
| AutoShoot / Pinpoint / Dual → 26 | `auto java_autoshoot` 等，或 `auto all` |
| 人手座位 A/蓝C/红双车 | `gui match` → 人工 `ok A01` |
| AIM MAP / HUD | 同窗按 **G** / **`** → `ok B01` |
| Java TELEOP 接管 | `gui java-full` → `ok A02` |
| Pinpoint 观赛 | `gui java-pinpoint` → `ok C01` |
| 报告 | `save` → `logs/accept_session_*.json` |

## 常用命令

| 命令 | 作用 |
|---|---|
| `help` / `guide` | 命令表 / 推荐路线 |
| `list` / `list A` / `list TIP` | 清单 |
| `show REG04` | 单条期望 + 看点 + 步骤 |
| `run REG03` | 跑该条（自动则测，GUI 则给步骤） |
| `auto all` | 全部自动项（数分钟） |
| `gui match` | 新开比赛窗 |
| `ok A01` / `bad B01 原因` | 人工记账 |
| `status` / `save` | 进度 / 导出 JSON |

## 非交互

```powershell
python run_accept.py auto all
python run_accept.py run ENV02
python run_accept.py gui java-pinpoint
```

## 判定口诀

- **自动项**：终端打印 `PASS`/`FAIL` 即准（看 `auto_points` / pytest）。
- **GUI 项**：你按 `show` 里的「请确认」逐条看，再 `ok`/`bad`。
- **hybrid**：分数自动 + 观感人工，两笔都记更稳。
