"""BIOBUZZ 融合验收终端。

交互::

    python run_accept.py

单次命令（适合脚本）::

    python run_accept.py env
    python run_accept.py auto all
    python run_accept.py gui match
    python run_accept.py list A
    python run_accept.py run REG03

详见 docs/ACCEPT.md
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from biobuzz_sim.accept.terminal import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
