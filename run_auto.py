"""跑用户上传的 AUTO 程序（不开窗口），不需要 pip install。

    python run_auto.py my_auto.json --validate
    python run_auto.py my_auto.json --seed 7 --auto-only --json out.json
    python run_auto.py my_auto.json --seed 7 --full

支持的格式：JSON / YAML 例程（schema biobuzz.auto/1）。
**不支持直接运行 FTC 的 Java OpMode / Blocks。**
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from biobuzz_sim.auto.cli import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
