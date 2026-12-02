"""行为层的一轮「决定性问题」验证：足够样本 + 基线缓存 + 多候选。

    python tools/behavior_holdout.py --keys hive_side,window_hive_side \
        --seed 32 --n 64 --jobs 8 --out docs/baselines/behavior_holdout64.json

设计要点（2026-12-02 的教训）：
  · **样本量必须匹配效应大小**：单边替换的逐场分差 sd ≈ 40 分，
    要分辨 +10 分的效应，n 需要 ≈ 60；n=16 的 CI 宽 ±28，什么都判不了。
  · **基线只跑一次并缓存**：同一批种子的基线是确定的，可复用给所有候选，
    配对比较靠 seed 对齐。
  · **同时看两指标**：配对分差（连续，敏感）与胜率（二值，稳健）。

⚠ 必须作为脚本文件运行（进程池用 spawn）。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from biobuzz_sim.match.eval import compare, evaluate  # noqa: E402
from biobuzz_sim.match.search import behavior_from_key  # noqa: E402

NAMED = {
    "baseline": "any_any|any|nearest",
    "hive_side": "any_any|any|hive_side",
    "window_hive_side": "any_any|window|hive_side",
    "feeder_finisher": "feeder_finisher|any|nearest",
    "enemy_first": "any_any|any|enemy_first",
}


def _load_cache(path: Path, seed: int, n: int):
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if data.get("seed") != seed or data.get("n") != n:
        return None
    return data.get("matches")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="行为层决定性验证（多候选 + 基线缓存）")
    ap.add_argument("--keys", default="hive_side",
                    help="逗号分隔：hive_side,window_hive_side 或完整 key")
    ap.add_argument("--seed", type=int, default=32)
    ap.add_argument("--n", type=int, default=64)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--side", choices=["red", "blue"], default="red")
    ap.add_argument("--cache", default="logs/_baseline_cache.json",
                    help="基线逐场结果的缓存文件（同 seed/n 复用）")
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    cache = Path(args.cache)
    base_rows = _load_cache(cache, args.seed, args.n)
    if base_rows is None:
        print(f"跑基线（seed {args.seed}–{args.seed + args.n - 1}，{args.n} 场）…")
        base_rows = evaluate(args.seed, args.n, args.jobs, None, None,
                             args.side, "scripted_v020", None)["matches"]
        cache.parent.mkdir(parents=True, exist_ok=True)
        cache.write_text(json.dumps({"seed": args.seed, "n": args.n,
                                     "side": args.side,
                                     "matches": base_rows},
                                    ensure_ascii=False), encoding="utf-8")
        print(f"  基线已缓存到 {cache}")
    else:
        print(f"复用缓存基线（{cache}）")

    from biobuzz_sim.match.eval import summarize
    bs = summarize(base_rows)
    print(f"  基线：均分 {bs['candidate_score_mean']:.1f} / "
          f"胜率 {bs['candidate_win_rate']:.0%} / "
          f"分差 {bs['cand_score_diff']['mean']:+.1f} "
          f"CI [{bs['cand_score_diff']['lo']:+.1f}, {bs['cand_score_diff']['hi']:+.1f}]")

    results = []
    for name in [k.strip() for k in args.keys.split(",") if k.strip()]:
        key = NAMED.get(name, name)
        beh = behavior_from_key(key)
        print(f"\n候选 {key} …")
        cand_rows = evaluate(args.seed, args.n, args.jobs, None, None,
                             args.side, "scripted_v020", beh)["matches"]
        cs = summarize(cand_rows)
        cmp_ = compare(base_rows, cand_rows)
        d = cmp_["metrics"]["cand_score_diff"]
        print(f"  均分 {cs['candidate_score_mean']:.1f} / "
              f"胜率 {cs['candidate_win_rate']:.0%} / "
              f"分差 {cs['cand_score_diff']['mean']:+.1f}")
        print(f"  配对分差 {d['mean']:+.2f}  95% CI [{d['lo']:+.2f}, {d['hi']:+.2f}]")
        wr = cs["candidate_win_rate"]
        print(f"  胜率：候选 {wr:.0%} vs 基线 {bs['candidate_win_rate']:.0%}")
        verdict = ("显著更好 ✅" if d["lo"] > 0 else
                   "显著更差 ❌" if d["hi"] < 0 else "无显著差异（CI 跨 0）")
        print(f"  结论：{verdict}")
        results.append({"key": key, "behavior": beh, "candidate": cs,
                        "compare": cmp_, "verdict": verdict})

    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps({"seed": args.seed, "n": args.n,
                                 "baseline": bs, "results": results},
                                ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n结果写入 {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
