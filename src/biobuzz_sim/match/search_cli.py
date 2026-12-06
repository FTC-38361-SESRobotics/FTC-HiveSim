"""参数搜索：随机搜索 + 局部爬山（单边替换头对头）。

    python run_search.py --candidates 8 --seeds 4 --jobs 4
    python run_search.py --candidates 8 --seeds 4 --jobs 4 \
        --out logs/search.json --holdout-seeds 16 --holdout-start 32

只用训练种子调参，留出种子只做最后验收。
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Optional

from .search import save_result, search, validate_holdout


def main(argv: Optional[list] = None) -> int:
    ap = argparse.ArgumentParser(description="BIOBUZZ 参数搜索（P3）")
    ap.add_argument("--candidates", type=int, default=4, help="随机采样组数")
    ap.add_argument("--seeds", type=int, default=16,
                    help="每次评估用几个种子（训练种子，从 --seed 起）")
    ap.add_argument("--seed", type=int, default=0, help="训练种子起点")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--side", choices=["red", "blue"], default="red",
                    help="候选控制哪一边（单边替换）")
    ap.add_argument("--hill-rounds", type=int, default=1)
    ap.add_argument("--hill-top", type=int, default=2)
    ap.add_argument("--max-evals", type=int, default=6,
                    help="全局评估预算（每次评估很贵，默认 6）")
    ap.add_argument("--search-seed", type=int, default=0)
    ap.add_argument("--out", default=None, help="结果 JSON")
    ap.add_argument("--from-result", default=None,
                    help="跳过搜索，载入上次的 search JSON，只做留出验证")
    ap.add_argument("--holdout-start", type=int, default=32,
                    help="留出种子起点（默认 32）")
    ap.add_argument("--holdout-seeds", type=int, default=0,
                    help="留出验证场数；0 = 不验证")
    args = ap.parse_args(argv)

    if args.from_result:
        prev = json.loads(Path(args.from_result).read_text(encoding="utf-8"))
        if not prev.get("best"):
            print(f"{args.from_result}: 里面没有 best")
            return 2
        result = prev
        best = prev["best"]
        print(f"载入上次搜索结果：{args.from_result}")
        print(f"  最佳 objective {best['objective']:+.3f}（{best.get('phase')}）")
        print(f"  参数 {json.dumps(best['params'], ensure_ascii=False)}")
    else:
        result = search(candidates=args.candidates, seeds=args.seeds,
                        jobs=args.jobs, seed0=args.seed, side=args.side,
                        hill_rounds=args.hill_rounds, hill_top=args.hill_top,
                        max_evals=args.max_evals, search_seed=args.search_seed)
        best = result["best"]
    print("\n" + "=" * 62)
    if best is None:
        print("没有找到优于基线的候选（预算内）。")
    else:
        print(f"最佳候选  objective {best['objective']:+.3f}（{best['phase']}）")
        print(f"  参数 {json.dumps(best['params'], ensure_ascii=False)}")
        s = best["summary"]
        print(f"  训练种子：候选均分 {s['candidate_score_mean']:.1f} / "
              f"对手 {s['opponent_score_mean']:.1f} / "
              f"分差 {s['cand_score_diff']['mean']:+.1f} / "
              f"RP {s['candidate_rp_mean']:.2f} / "
              f"胜率 {s['candidate_win_rate']:.0%}")

    holdout = None
    if args.holdout_seeds > 0 and best is not None:
        print(f"\n留出验证：seed {args.holdout_start}–"
              f"{args.holdout_start + args.holdout_seeds - 1}，"
              f"共 {args.holdout_seeds} 场（两次配置，约 "
              f"{args.holdout_seeds * 2 * 17 // 60 + 1} 分钟）…")
        holdout_side = result.get("side", args.side) if args.from_result else args.side
        holdout = validate_holdout(best["params"], result["baseline_params"],
                                   args.holdout_start, args.holdout_seeds,
                                   args.jobs, holdout_side)
        c, b = holdout["candidate"], holdout["baseline"]
        print(f"  候选：均分 {c['candidate_score_mean']:.1f} / "
              f"RP {c['candidate_rp_mean']:.2f} / 胜率 {c['candidate_win_rate']:.0%} / "
              f"卡死 {c['stuck_per_match']:.1f}")
        print(f"  基线：均分 {b['candidate_score_mean']:.1f} / "
              f"RP {b['candidate_rp_mean']:.2f} / 胜率 {b['candidate_win_rate']:.0%} / "
              f"卡死 {b['stuck_per_match']:.1f}")
        diff_ci = holdout["compare"]["metrics"]["cand_score_diff"]
        if diff_ci.get("lo") is None:
            print(f"  配对分差 {diff_ci['mean']:+.1f}（样本太少，无 95% CI）")
        else:
            print(f"  配对分差 {diff_ci['mean']:+.1f}  "
                  f"95% CI [{diff_ci['lo']:+.1f}, {diff_ci['hi']:+.1f}]")
        acc = holdout["passed"]
        print(f"  验收：胜率≥60% {'✅' if acc['win_rate_ok'] else '❌'} · "
              f"RP+0.5 {'✅' if acc['rp_ok'] else '❌'} "
              f"({acc['rp_delta']:+.2f}) · "
              f"不退化 {'✅' if acc['no_regression'] else '❌'} "
              f"→ {'通过' if acc['passed'] else '未通过'}")

    if args.out:
        p = save_result(result, args.out, holdout)
        print(f"\n结果写入 {p}")
    print(f"总耗时 {result['wall_s']:.0f} s，用了 "
          f"{result['evals_used']}/{result['max_evals']} 次评估")
    return 0


if __name__ == "__main__":                        # pragma: no cover
    raise SystemExit(main())
