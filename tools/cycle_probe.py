"""按「翻转周期」切分比赛：一次翻转之间，时间都花在哪了。

    python tools/cycle_probe.py --n 12 --seed 0 --jobs 8

思路：shoot_move 占 23.9% 只是总量。真正要回答的是
**「从这次翻完到下次翻成，中间卡在哪一步」**。

对每个联盟，把比赛时间按 `_tips` 的递增切成若干段：
  · `first`：开局 → 第一次翻转
  · `mid`：每次翻转 → 下一次翻转
  · `tail`：最后一次翻转 → 比赛结束

每段内统计各状态耗时，并记录该段的总时长。

⚠ 必须作为脚本文件运行（进程池用 spawn）。
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

SAMPLE_DT = 0.25
MOVED_EPS = 0.05


def _label(ex, rob, w, p2, moved, picked):
    """给一个采样点打标签（与 failure_probe 同一套口径）。"""
    from biobuzz_sim.match.executor import STANCE_TOL

    a = ex.action
    kind = a.kind
    if kind in ("collect", "goto", "shoot") and moved < MOVED_EPS:
        tgt = ex._target_xy()
        if tgt is not None:
            gd = math.hypot(p2[0] - tgt[0], p2[1] - tgt[1])
            if gd < 0.35:
                return "idle_at_goal"
    if kind in ("collect", "goto") and moved < MOVED_EPS:
        return "stuck"
    if kind == "collect":
        return "collect_ok" if picked else "collect_fail"
    if kind == "goto":
        return "goto"
    if kind == "shoot":
        if a.target is None:
            return "other"
        d = math.hypot(p2[0] - a.target[0], p2[1] - a.target[1])
        return "shoot_move" if d > STANCE_TOL else "shoot_aim"
    if kind == "hold":
        return "idle"
    if kind in ("flower", "garden", "park"):
        return kind
    return "idle" if kind == "idle" else "other"


def one(spec) -> dict:
    import numpy as np

    from biobuzz_sim.match.eval import build_policies
    from biobuzz_sim.match.runner import MatchRunner

    seed, side = spec
    pol = build_policies(seed, None, side, "scripted_v020", None)
    m = MatchRunner(seed=seed, visuals=False, policies=pol)
    try:
        w = m.world
        ts = float(w.model.opt.timestep)
        # 每个联盟：当前段号、段内标签耗时、段时长
        seg_id = {"red": 0, "blue": 0}
        seg_t = {"red": 0.0, "blue": 0.0}
        segs = {a: collections.defaultdict(lambda: collections.defaultdict(float))
                for a in ("red", "blue")}
        tips_seen = {"red": 0, "blue": 0}
        last_pos, last_carry = {}, {}

        while not m.finished:
            m.step(ts)
            if w.time % SAMPLE_DT > ts + 1e-9:
                continue
            for key, ex in m.executors.items():
                rob = w.robots[key]
                alliance = rob.alliance
                pos = w.data.xpos[rob.body]
                p2 = (float(pos[0]), float(pos[1]))
                prev = last_pos.get(key)
                last_pos[key] = p2
                moved = (math.inf if prev is None else
                         math.hypot(p2[0] - prev[0], p2[1] - prev[1]))
                carried_prev = last_carry.get(key, 0)
                last_carry[key] = rob.carried
                picked = len(rob.carried) > len(carried_prev) \
                    if isinstance(carried_prev, list) else False

                # 翻转发生 → 结束当前段，开新段
                now = int(w._tips[alliance])
                if now > tips_seen[alliance]:
                    tips_seen[alliance] = now
                    seg_id[alliance] += 1
                    seg_t[alliance] = 0.0

                label = _label(ex, rob, w, p2, moved, picked)
                segs[alliance][seg_id[alliance]][label] += SAMPLE_DT
                segs[alliance][seg_id[alliance]]["_total"] += SAMPLE_DT

        out = {}
        for a in ("red", "blue"):
            out[a] = {str(k): {kk: round(vv, 2) for kk, vv in v.items()}
                      for k, v in segs[a].items()}
        return {"seed": seed, "segments": out}
    finally:
        m.close()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="按翻转周期切分时间")
    ap.add_argument("--n", type=int, default=12)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    jobs = [(args.seed + i, "both") for i in range(args.n)]
    with ProcessPoolExecutor(max_workers=args.jobs) as ex:
        rows = list(ex.map(one, jobs))

    # 汇总：按段号聚合（0=开局段，1..n=中间段，最后一段单独看）
    agg = collections.defaultdict(float)
    seg_len = collections.defaultdict(float)
    counts = collections.Counter()
    for row in rows:
        for a in ("red", "blue"):
            segs = row["segments"][a]
            keys = sorted(int(k) for k in segs)
            for k in keys:
                kind = "first" if k == 0 else ("last" if k == max(keys)
                                               else "mid")
                for lbl, sec in segs[str(k)].items():
                    if lbl == "_total":
                        seg_len[kind] += sec
                        continue
                    agg[(kind, lbl)] += sec
                counts[kind] += 1

    print(f"n = {len(rows)} 场\n")
    for kind in ("first", "mid", "last"):
        tot = counts[kind]
        if not tot:
            continue
        total_s = seg_len[kind]
        print(f"=== {kind} 段（{tot} 个样本，平均 {total_s / tot:.1f} s/段）===")
        items = sorted(((k[1], v) for k, v in agg.items() if k[0] == kind),
                       key=lambda kv: -kv[1])
        for lbl, sec in items:
            if sec <= 0:
                continue
            print(f"  {lbl:14s} {sec / tot:6.2f} s/段  {sec / total_s:6.1%}")
        print()

    if args.out:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps({"n": len(rows),
                                 "agg": {f"{k[0]}|{k[1]}": v
                                         for k, v in agg.items()},
                                 "counts": dict(counts),
                                 "matches": rows},
                                ensure_ascii=False), encoding="utf-8")
        print(f"明细写入 {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
