"""直接启动沙盒，不需要 pip install。

    python run.py

也可以双击本文件（Windows 下关联到 Python 时）。
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from biobuzz_sim.gui.sandbox import run_gui  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(run_gui())
