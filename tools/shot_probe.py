"""定位红蓝残余不对称：逐队统计「射了几发 / 进格几发 / 一次进格几发」。

    python tools/shot_probe.py --n 16 --seed 0 --jobs 8

用「命中率 = 进格球数 / 发射球数」区分两类原因：
  · **发射数**不同 → 球经济（谁捡到更多球）
  · **命中率**不同 → 几何/瞄准（格口位置、弹道）

⚠ 必须作为脚本文件运行（进程池用 spawn）。
"""
from __future__ import annotations

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))


def one(seed: int) -> dict:
    import numpy as np

    from biobuzz_sim.match.eval import build_policies
    from biobuzz_sim.match.runner import MatchRunner

    rng = np.random.default_rng(seed)
    pol = build_policies(seed, None, "both", "scripted_v020", None)
    m = MatchRunner(seed=seed, visuals=False, policies=pol)
    out = {a: {"shots": 0, "shots_landed": 0} for a in ("red", "blue")}
    try:
        ts = float(m.world.model.opt.timestep)
        prev = {k: 0 for k in m.executors}
        while not m.finished:
            m.step(ts)
            w = m.world
            for k, ex in m.executors.items():
                d = ex.shots - prev[k]
                if d > 0:
                    prev[k] = ex.shots
                    out[w.robots[k].alliance]["shots"] += d
        res = m.result()
    finally:
        m.close()
    for a in ("red", "blue"):
        out[a]["tips"] = res[a]["tips"]
        out[a]["score"] = res[a]["score"]
    return {"seed": seed, **out}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="红蓝射击统计")
    ap.add_argument("--n", type=int, default=16)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    jobs = list(range(args.seed, args.seed + args.n))
    with ProcessPoolExecutor(max_workers=args.jobs) as ex:
        rows = list(ex.map(one, jobs))

    print(f"{'seed':>5} | {'红射':>4} {'红翻':>4} | {'蓝射':>4} {'蓝翻':>4}")
    for row in rows:
        print(f"{row['seed']:5d} | {row['red']['shots']:4d} {row['red']['tips']:4d} | "
              f"{row['blue']['shots']:4d} {row['blue']['tips']:4d}")

    def tot(team, key):
        return sum(r[team][key] for r in rows) / len(rows)

    print("\n=== 每场平均 ===")
    for team, name in (("red", "红"), ("blue", "蓝")):
        print(f"{name}: 发射 {tot(team, 'shots'):.2f}  翻转 {tot(team, 'tips'):.2f}  "
              f"每翻需 {tot(team, 'shots') / max(tot(team, 'tips'), 1e-9):.2f} 发")
    dr = tot("red", "shots") - tot("blue", "shots")
    dt = tot("red", "tips") - tot("blue", "tips")
    print(f"\n差（红−蓝）：发射 {dr:+.2f} / 场，翻转 {dt:+.2f} / 场")
    if args.out:
        Path(args.out).write_text(json.dumps(rows, ensure_ascii=False, indent=2),
                                  encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
