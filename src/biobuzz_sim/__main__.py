"""``python -m biobuzz_sim`` 启动实时沙盒。"""
from __future__ import annotations

from .gui.sandbox import run_gui

if __name__ == "__main__":
    raise SystemExit(run_gui())
