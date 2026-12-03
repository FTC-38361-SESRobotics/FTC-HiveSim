"""P3 粗筛：在**修复后的干净环境**里重测行为组合。

2026-12-03：v0.4.0 修掉了球可见性 bug（整场 25–35 个球不可见），
此前所有搜索结论都在坏环境里取得、一律作废。这是第一次干净重测。

    python tools/p3_screen.py --n 12 --seed 0 --jobs 8
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

# 12 个组合：4 种角色分配 × 3 种捡球优先级（出手时机固定 any —— 上一轮
# "pair" 在坏环境里惨败、"window" 中性，先不引入这个维度）
ROLES = ("any_any", "feeder_finisher", "finisher_feeder", "finisher_finisher")
PICKS = ("nearest", "enemy_first", "hive_side")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="P3 行为粗筛")
    ap.add_argument("--n", type=int, default=12)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    from biobuzz_sim.match.eval import evaluate
    from biobuzz_sim.match.search import behavior_from_key

    base = evaluate(args.seed, args.n, args.jobs, None, None, "both",
                    "scripted_v020", None)["summary"]
    b = base["candidate_score_mean"]
    print(f"基线：均分 {b:.1f} / tip {base['tips_per_match']:.2f} / "
          f"胜率 {base['candidate_win_rate']:.0%}\n")

    rows = []
    for roles in ROLES:
        for pick in PICKS:
            key = f"{roles}|any|{pick}"
            beh = behavior_from_key(key)
            s = evaluate(args.seed, args.n, args.jobs, None, None, "both",
                         "scripted_v020", beh)["summary"]
            d = s["candidate_score_mean"] - b
            rows.append((key, d, s))
            print(f"{key:34s} 均分 {s['candidate_score_mean']:6.1f} "
                  f"({d:+6.1f})  tip {s['tips_per_match']:5.2f}  "
                  f"胜率 {s['candidate_win_rate']:4.0%}")

    rows.sort(key=lambda r: -r[1])
    print("\n=== TOP 3 ===")
    for key, d, s in rows[:3]:
        print(f"  {key:34s} {d:+6.1f}")

    if args.out:
        Path(args.out).write_text(json.dumps(
            {"n": args.n, "seed": args.seed, "baseline": base,
             "rows": [{"key": k, "delta": d, "summary": s}
                      for k, d, s in rows]},
            ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n写入 {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
