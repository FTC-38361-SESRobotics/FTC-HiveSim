"""参数搜索（随机 + 局部爬山），不需要 pip install。

    python run_search.py --candidates 8 --seeds 4 --jobs 4
    python run_search.py --candidates 8 --seeds 4 --jobs 4 \
        --out logs/search.json --holdout-seeds 16 --holdout-start 32

只用训练种子（默认 0–31）调参，留出种子（默认 32 起）只做最后验收。
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from biobuzz_sim.match.search_cli import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
