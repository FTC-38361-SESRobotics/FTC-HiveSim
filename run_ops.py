"""BIOBUZZ 运维控制台：现代网页 + 中间 MuJoCo Renderer 视口。

    python run_ops.py
    python run_ops.py --seed 3
    python run_ops.py --tk          # 旧 Tk + OpenGL 观赛窗
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="BIOBUZZ 运维控制台")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--no-browser", action="store_true")
    p.add_argument("--tk", action="store_true",
                   help="旧 Tk 控制台 + pygame 观赛窗")
    args = p.parse_args(argv)
    if args.tk:
        from biobuzz_sim.ops.dashboard import run_ops_dashboard
        run_ops_dashboard(seed=args.seed)
        return 0
    from biobuzz_sim.ops.server import serve_ops
    serve_ops(host=args.host, port=args.port, seed=args.seed,
              open_browser=not args.no_browser)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
