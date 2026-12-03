"""失败模式诊断：把每场比赛按「时间片 × 机器人」分类，找出丢分发生在哪一步。

动机（2026-12-03）：前面五轮搜索全部过拟合，根因不是方法，而是**不知道
策略差在哪里** —— 只知道「tip 少、花少」，不知道具体哪段行为错了。

这里不猜参数，而是**测量**：每 0.5 s 给每台车打一个状态标签，最后汇总成
「时间都花在哪了」+「每种状态各自的产出效率」。

标签：

| 标签 | 含义 | 可能的浪费 |
|---|---|---|
| `idle` | 策略没给动作 / 手里有球在等 | 白站 |
| `collect_ok` | 去捡球且捡到了 | 正常 |
| `collect_fail` | 去捡球但没捡到（球被抢/丢了） | 白跑 |
| `goto` | 没有目标球，去游走点 | 白跑 |
| `shoot_move` | 去投篮站位（路上） | 正常 |
| `shoot_aim` | 到了站位在瞄准 | 正常 |
| `shoot_fire` | 到站位且射了 | 正常 |
| `post_tip` | 上格刚翻完，球都清空了 | 需要重新攒 8 个 |
| `flower` / `garden` / `park` | 末段行为 | 正常 |
| `stuck` | 有动作但几乎没动 | 卡死 |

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

SAMPLE_DT = 0.5          # 秒
MOVED_EPS = 0.05         # 0.5 s 内位移小于这个算「卡着」

LABELS = ("idle", "idle_at_goal", "collect_ok", "collect_fail", "goto",
          "shoot_move", "shoot_aim", "shoot_fire", "post_tip", "flower",
          "garden", "park", "stuck", "other")


def one(spec) -> dict:
    """跑一场，返回每台车的时间分布与产出。"""
    import numpy as np

    from biobuzz_sim.match.eval import build_policies
    from biobuzz_sim.match.runner import MatchRunner

    seed, side = spec
    pol = build_policies(seed, None, side, "scripted_v020", None)
    m = MatchRunner(seed=seed, visuals=False, policies=pol)
    try:
        w = m.world
        ts = float(w.model.opt.timestep)
        clock = collections.defaultdict(float)
        last_pos = {}
        last_carry = {}
        prev_kind = {}
        key_alliance = {}
        tips_before = {"red": 0, "blue": 0}
        samples = 0

        while not m.finished:
            m.step(ts)
            if w.time % SAMPLE_DT > ts + 1e-9:
                continue
            samples += 1
            for key, ex in m.executors.items():
                rob = w.robots[key]
                alliance = rob.alliance
                key_alliance[key] = alliance
                pos = w.data.xpos[rob.body]
                p2 = (float(pos[0]), float(pos[1]))
                a = ex.action

                # 检测翻转后的空窗：刚翻完，球全倒掉了
                tips_now = int(w._tips[alliance])
                if tips_now > tips_before[alliance] and rob.carried == 0:
                    clock[(key, "post_tip")] += SAMPLE_DT
                    tips_before[alliance] = tips_now
                    last_pos[key] = p2
                    prev_kind[key] = a.kind
                    continue
                tips_before[alliance] = tips_now

                prev = last_pos.get(key)
                moved = (math.inf if prev is None else
                         math.hypot(p2[0] - prev[0], p2[1] - prev[1]))
                last_pos[key] = p2

                carried_prev = last_carry.get(key, rob.carried)
                picked = rob.carried > carried_prev
                last_carry[key] = rob.carried

                kind = a.kind
                idle_at_goal = False
                if kind in ("collect", "goto", "shoot") and moved < MOVED_EPS:
                    tgt = ex._target_xy()
                    if tgt is not None:
                        gd = math.hypot(p2[0] - tgt[0], p2[1] - tgt[1])
                        # 2026-12-03：执行器在 goto 目标 0.22 m 内会主动停车，
                        # 那不是「卡死」，是「到站了、没别的事」。
                        # collect 也是一样（0.30 m 就停住吸球）。
                        if gd < 0.35:
                            idle_at_goal = True
                if idle_at_goal:
                    label = "idle_at_goal"
                elif kind in ("collect", "goto") and moved < MOVED_EPS:
                    label = "stuck"
                elif kind == "collect":
                    label = "collect_ok" if picked else "collect_fail"
                elif kind == "goto":
                    label = "goto"
                elif kind == "shoot":
                    if a.target is None:
                        label = "other"
                    else:
                        d = math.hypot(p2[0] - a.target[0], p2[1] - a.target[1])
                        from biobuzz_sim.match.executor import STANCE_TOL
                        if d > STANCE_TOL:
                            label = "shoot_move"
                        elif ex.shots > 0 and prev_kind.get(key) == "shoot":
                            err = ex._aim_error()
                            label = ("shoot_fire" if abs(err) < math.radians(30)
                                     else "shoot_aim")
                        else:
                            label = "shoot_aim"
                elif kind == "hold":
                    label = "idle"
                elif kind in ("flower", "garden", "park"):
                    label = kind
                else:
                    label = "idle" if kind == "idle" else "other"
                clock[(key, label)] += SAMPLE_DT
                prev_kind[key] = kind

        res = m.result()
    finally:
        m.close()

    rows = []
    for key in sorted({r for (r, _l) in clock}):
        total = sum(v for (r, _l), v in clock.items() if r == key)
        dist = {lbl: clock[(key, lbl)] for lbl in LABELS
                if clock.get((key, lbl))}
        rows.append({"key": key, "alliance": key_alliance.get(key, "red"),
                     "total_s": total, "dist": dist})
    return {"seed": seed, "rows": rows,
            "tips": {a: res[a]["tips"] for a in ("red", "blue")},
            "scores": {a: res[a]["score"] for a in ("red", "blue")}}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="失败模式诊断")
    ap.add_argument("--n", type=int, default=16)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    jobs = [(args.seed + i, "both") for i in range(args.n)]
    with ProcessPoolExecutor(max_workers=args.jobs) as ex:
        matches = list(ex.map(one, jobs))

    agg = collections.defaultdict(float)
    total_by_key = collections.defaultdict(float)
    for mt in matches:
        for row in mt["rows"]:
            total_by_key[row["key"]] += row["total_s"]
            for lbl, sec in row["dist"].items():
                agg[lbl] += sec

    grand = sum(total_by_key.values())
    print(f"n = {len(matches)} 场，采样 {grand:.0f} 车·秒\n")
    print(f"{'状态':14s} {'车·秒':>9s} {'占比':>7s}")
    for lbl, sec in sorted(agg.items(), key=lambda kv: -kv[1]):
        print(f"{lbl:14s} {sec:9.0f} {sec / grand:7.1%}")

    print("\n=== 每场平均产出 ===")
    n = len(matches)
    for a in ("red", "blue"):
        tips = sum(mt["tips"][a] for mt in matches) / n
        score = sum(mt["scores"][a] for mt in matches) / n
        print(f"{a}: tip {tips:.2f} / 场，得分 {score:.1f} / 场")

    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(
            json.dumps({"n": len(matches), "agg": dict(agg),
                        "by_key": dict(total_by_key), "matches": matches},
                       ensure_ascii=False), encoding="utf-8")
        print(f"\n明细写入 {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
