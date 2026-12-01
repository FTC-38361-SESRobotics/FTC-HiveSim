"""固定种子批量评估（不开窗口），不需要 pip install。

    python run_eval.py --n 8 --seed 0 --jobs 4
    python run_eval.py --n 32 --seed 0 --jobs 4 --out docs/baselines/baseline_v020.json
    python run_eval.py --n 32 --seed 0 --compare docs/baselines/baseline_v020.json \\
                       --params candidate.json

指标：胜率 / 均分 / RP / TIP / 花 / 花园 / 犯规 / 卡死（代理）/ 单场耗时。
配对比较按 seed 对齐，报逐场差值均值 + 95% t 置信区间。
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from biobuzz_sim.match.eval import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
