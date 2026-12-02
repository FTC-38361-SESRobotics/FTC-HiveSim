"""行为层全量扫描：36 个行为组合各跑 n 场，按配对分差排名。

    python tools/behavior_sweep.py --n 8 --seed 0 --jobs 8 --out logs/bsweep.json

行为是离散结构（4 角色分配 × 3 出手时机 × 3 捡球优先级 = 36 种），
直接全量扫比随机搜索更彻底，也更容易解释「哪个维度真的起作用」。

⚠ 必须作为脚本文件运行：进程池用 spawn，从 stdin 跑会报
  OSError: Invalid argument: '<stdin>'
"""
from __future__ import annotations

import argparse
import collections
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from biobuzz_sim.match.search import sweep_behaviors  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="行为层全量扫描")
    ap.add_argument("--n", type=int, default=8, help="每个组合跑几个种子")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--side", choices=["red", "blue"], default="red")
    ap.add_argument("--limit", type=int, default=None)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    res = sweep_behaviors(seed0=args.seed, n=args.n, jobs=args.jobs,
                          side=args.side, limit=args.limit)

    print("\n=== 按维度看平均效果（obj = 配对分差，越大越好）===")
    buckets = {"角色": collections.defaultdict(list),
               "出手": collections.defaultdict(list),
               "捡球": collections.defaultdict(list)}
    for row in res["rows"]:
        role, shoot, pick = row["key"].split("|")
        buckets["角色"][role].append(row["objective"])
        buckets["出手"][shoot].append(row["objective"])
        buckets["捡球"][pick].append(row["objective"])
    for name, d in buckets.items():
        print(f"{name}:")
        for k, v in sorted(d.items(), key=lambda kv: -sum(kv[1]) / len(kv[1])):
            print(f"   {k:22s} 平均 obj {sum(v) / len(v):+7.2f}  (n={len(v)})")

    print("\n=== TOP 5 ===")
    for row in res["rows"][:5]:
        s = row["summary"]
        print(f"   {row['key']:38s} obj {row['objective']:+7.2f}  "
              f"分差 {s['cand_score_diff']['mean']:+6.1f}  "
              f"胜率 {s['candidate_win_rate']:.0%}")

    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(res, ensure_ascii=False, indent=2),
                     encoding="utf-8")
        print(f"\n结果写入 {p}")
    print(f"总耗时 {res['wall_s']:.0f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
