"""行为层参数的留出验证（正式 CLI，可复用）。

    python tools/behavior_eval.py --behavior hive_side --n 16 --seed 32 --jobs 8
    python tools/behavior_eval.py --key "any_any|any|hive_side" --n 32 --seed 0

对照组与候选组都跑同一批种子（单边替换），输出配对分差与 95% CI。

⚠ 必须作为脚本文件运行：进程池用 spawn，从 stdin 跑会报
  OSError: Invalid argument: '<stdin>'
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from biobuzz_sim.match.eval import compare, evaluate  # noqa: E402
from biobuzz_sim.match.search import behavior_from_key  # noqa: E402

# 常用候选（前缀名 → 行为 key）
NAMED = {
    "baseline": "any_any|any|nearest",
    "hive_side": "any_any|any|hive_side",
    "hive_side_window": "any_any|window|hive_side",
    "feeder_finisher": "feeder_finisher|any|nearest",
}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="行为层参数留出验证")
    ap.add_argument("--behavior", choices=sorted(NAMED), default="hive_side")
    ap.add_argument("--key", default=None, help="直接给行为 key，覆盖 --behavior")
    ap.add_argument("--n", type=int, default=16)
    ap.add_argument("--seed", type=int, default=32)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--side", choices=["red", "blue"], default="red")
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    key = args.key or NAMED[args.behavior]
    beh = behavior_from_key(key)
    if key == NAMED["baseline"]:
        print("注意：候选就是基线行为，结果应接近 0（自检用）")

    print(f"候选行为：{key}")
    print(f"留出验证 seed {args.seed}–{args.seed + args.n - 1}，{args.n} 场 × 2 配置…")
    cand = evaluate(args.seed, args.n, args.jobs, None, None, args.side,
                    "scripted_v020", beh)
    base = evaluate(args.seed, args.n, args.jobs, None, None, args.side,
                    "scripted_v020", None)
    cs, bs = cand["summary"], base["summary"]

    print(f"\n  候选：均分 {cs['candidate_score_mean']:.1f} / "
          f"RP {cs['candidate_rp_mean']:.2f} / "
          f"胜率 {cs['candidate_win_rate']:.0%} / "
          f"分差 {cs['cand_score_diff']['mean']:+.1f}")
    print(f"  基线：均分 {bs['candidate_score_mean']:.1f} / "
          f"RP {bs['candidate_rp_mean']:.2f} / "
          f"胜率 {bs['candidate_win_rate']:.0%} / "
          f"分差 {bs['cand_score_diff']['mean']:+.1f}")

    c = compare(base["matches"], cand["matches"])
    m = c["metrics"]["cand_score_diff"]
    print(f"\n  配对分差 {m['mean']:+.2f}  95% CI [{m['lo']:+.2f}, {m['hi']:+.2f}]")
    verdict = ("显著更好 ✅" if m["lo"] > 0 else
               "显著更差 ❌" if m["hi"] < 0 else "无显著差异（CI 跨 0）")
    print(f"  结论：{verdict}")

    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(
            {"key": key, "behavior": beh, "n": args.n, "seed": args.seed,
             "candidate": cs, "baseline": bs, "compare": c},
            ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n  结果写入 {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
