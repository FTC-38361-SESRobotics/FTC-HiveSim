"""启动 AI 比赛模式（AI vs AI，可 2×/4× 加速）。

    python run_match.py
    python run_match.py --auto examples/auto/red_2bot.json --mode auto-only

和 run.py（HIVE 翻转沙盒）是两个入口，互不影响。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from biobuzz_sim.gui.match_view import run_match_gui  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="BIOBUZZ 比赛模式（AI vs AI）")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--auto", default=None,
                    help="载入 AUTO 程序（.json / .yaml）")
    ap.add_argument("--mode", choices=["auto-only", "full"], default="full",
                    help="auto-only = 只跑前 30 s；full = AUTO + AI 整场")
    ap.add_argument("--opponent", default="scripted_v020",
                    help="对手策略：scripted_v020 / counter_blocker / "
                         "counter_poacher / counter_mix / counter_utility")
    ap.add_argument("--speed", type=float, default=1.0,
                    help="初始播放倍速（窗口内可再调 / 暂停）")
    args = ap.parse_args(argv)
    return run_match_gui(
        seed=args.seed, auto_path=args.auto,
        auto_mode="auto_only" if args.mode == "auto-only" else "full",
        opponent=args.opponent, speed=args.speed)


if __name__ == "__main__":
    raise SystemExit(main())
