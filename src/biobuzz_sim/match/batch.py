"""headless 批量跑比赛（用于平衡性/参数评估）。

    python -m biobuzz_sim.match.batch --n 20 --seed 0 --out logs/matches.jsonl

输出 JSONL（每场一行）+ 终端汇总（胜率 / 均分 / 平均 TIP / 用时）。
"""
from __future__ import annotations

import argparse
import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Optional


def _run_one(job) -> dict:
    seed, seconds, field_collision = job
    from .runner import MatchRunner

    runner = MatchRunner(seed=seed, visuals=False,
                         field_collision=field_collision)
    try:
        result = runner.run(seconds=seconds)
    finally:
        runner.close()
    return result


def _summarize(results: list[dict]) -> dict:
    n = len(results)
    if n == 0:
        return {"n": 0}
    red = sum(r["red"]["score"] for r in results) / n
    blue = sum(r["blue"]["score"] for r in results) / n
    tips = sum(r["red"]["tips"] + r["blue"]["tips"] for r in results) / n
    rp = sum(r["red"].get("rp", {}).get("rp", 0)
             + r["blue"].get("rp", {}).get("rp", 0) for r in results) / n
    wins = {"red": 0, "blue": 0, "tie": 0}
    for r in results:
        wins[r["winner"]] += 1
    return {
        "n": n,
        "red_mean": round(red, 1),
        "blue_mean": round(blue, 1),
        "tips_per_match": round(tips, 2),
        "rp_per_match": round(rp, 2),
        "win_rate": {k: round(v / n, 3) for k, v in wins.items()},
    }


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="BIOBUZZ AI 对战批量跑分")
    ap.add_argument("--n", type=int, default=10, help="比赛场数")
    ap.add_argument("--seed", type=int, default=0, help="起始随机种子")
    ap.add_argument("--seconds", type=float, default=None,
                    help="只跑前 N 秒（默认整场 158 s）")
    ap.add_argument("--jobs", type=int, default=1, help="并行进程数")
    ap.add_argument("--no-field-collision", action="store_true",
                    help="关闭场地碰撞（更快，但机器人会穿墙，不建议）")
    ap.add_argument("--out", type=str, default="", help="JSONL 输出路径")
    args = ap.parse_args(argv)

    jobs = [(args.seed + i, args.seconds, not args.no_field_collision)
            for i in range(args.n)]
    t0 = time.perf_counter()
    if args.jobs > 1 and args.n > 1:
        with ProcessPoolExecutor(max_workers=args.jobs) as ex:
            results = list(ex.map(_run_one, jobs))
    else:
        results = [_run_one(j) for j in jobs]
    dt = time.perf_counter() - t0

    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        with open(p, "w", encoding="utf-8") as f:
            for r in results:
                f.write(json.dumps(r, ensure_ascii=False) + "\n")
        print(f"写入 {p}（{len(results)} 场）")

    summary = _summarize(results)
    summary["wall_s"] = round(dt, 1)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
