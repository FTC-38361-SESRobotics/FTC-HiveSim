"""本机运维大屏（Tk · 真 MuJoCo）—— 非网页。

    python run_ops.py
    python run_ops.py --seed 3

实时视口 + 比分/TIP/四车遥测 + 人手座位 + AIM MAP + Java/验收后台任务。
说明见 docs/OPS_DASHBOARD.md
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="BIOBUZZ 本机运维大屏")
    p.add_argument("--seed", type=int, default=0)
    args = p.parse_args(argv)
    from biobuzz_sim.ops.dashboard import run_ops_dashboard
    run_ops_dashboard(seed=args.seed)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
