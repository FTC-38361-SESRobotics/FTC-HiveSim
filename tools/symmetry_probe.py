"""对称性诊断：把双方得分按「阶段 × 事件类型」拆开，看差异到底出在哪。

    python tools/symmetry_probe.py --n 32 --seed 0 --jobs 8

输出每个分项的「红 − 蓝」均值与 95% 置信区间。理想情况下所有项都跨 0。

为什么要这个工具：总分差 +9 分看不出问题在哪，拆成
LEAVE / AUTO PARK / AUTO TIP / CELL / FLOWER / GARDEN / TELEOP PARK 之后，
一眼就能看出是哪一项不对称。
"""
from __future__ import annotations

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from biobuzz_sim.match.eval import paired_ci  # noqa: E402

# 事件 kind → 统计项
BUCKETS = ("leave", "park", "tip", "cell_remnant",
           "flower_owned", "flower_bottom", "garden", "foul")


def run_one(seed: int) -> dict:
    from biobuzz_sim.match.runner import MatchRunner

    r = MatchRunner(seed=seed, visuals=False, field_collision=True)
    try:
        r.run()
        result = r.result()
        events = result["events"]
    finally:
        r.close()

    out = {"seed": seed}
    for side in ("red", "blue"):
        out[side] = {f"{kind}_{phase}": 0
                     for kind in BUCKETS for phase in ("AUTO", "TELEOP")}
        out[side]["score"] = result[side]["score"]
    for e in events:
        key = f"{e['kind']}_{e['phase']}"
        side = e["alliance"]
        if side in ("red", "blue") and key in out[side]:
            out[side][key] += e["points"]
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="对称性诊断：按阶段 × 事件拆分")
    ap.add_argument("--n", type=int, default=32)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    seeds = [args.seed + i for i in range(args.n)]
    if args.jobs > 1 and args.n > 1:
        with ProcessPoolExecutor(max_workers=args.jobs) as ex:
            rows = list(ex.map(run_one, seeds))
    else:
        rows = [run_one(s) for s in seeds]

    keys = ["score"] + sorted(rows[0]["red"])
    keys = [k for k in keys if k != "score"]
    print(f"n = {len(rows)} 场，seed {args.seed}–{args.seed + args.n - 1}")
    print(f"{'分项':22s} {'红均':>8s} {'蓝均':>8s} {'红-蓝':>8s}  {'95% CI':>18s}")
    results = {}
    for key in ["score"] + keys:
        d = [r["red"][key] - r["blue"][key] for r in rows]
        ci = paired_ci(d)
        results[key] = ci
        rmean = sum(r["red"][key] for r in rows) / len(rows)
        bmean = sum(r["blue"][key] for r in rows) / len(rows)
        mark = "" if ci["lo"] <= 0 <= ci["hi"] else "  <-- 显著"
        print(f"{key:22s} {rmean:8.2f} {bmean:8.2f} {ci['mean']:+8.2f}  "
              f"[{ci['lo']:+.2f}, {ci['hi']:+.2f}]{mark}")

    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps({"rows": rows, "ci": results},
                                ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n明细写入 {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
