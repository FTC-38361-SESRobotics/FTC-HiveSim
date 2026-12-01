"""启动 BIOBUZZ 控制中心（一个窗口打开全部程序），不需要 pip install。

    python run_center.py

左边：HIVE 沙盒 / AI 比赛 / 批量跑分 / AUTO 程序 / 测试 / 文档；
右边：统一控制台，子进程输出实时回显。
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from biobuzz_sim.gui.control_center import run_center_gui  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(run_center_gui())
