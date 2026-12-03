"""游走点（roam）单维度实验：验证「车往角落跑」是否浪费产出的假设。

    python tools/roam_probe.py --n 16 --seed 0 --jobs 8

失败模式诊断显示 stuck 占 18.3%，其中 83% 发生在两个角落游走点附近。
这里把游走点沿 180° 旋转对称地往场地中央移动，看分数与卡死时间怎么变。

⚠ 必须作为脚本文件运行（进程池用 spawn），且需要 __main__ 保护。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

CANDS = [
    ("基线（角落）", -1.1, -1.2),
    ("稍内收", -0.9, -0.9),
    ("中场", -0.6, -0.6),
    ("中场偏下", -0.5, -1.0),
    ("中场偏上", -1.0, -0.5),
]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="游走点单维度实验")
    ap.add_argument("--n", type=int, default=16)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=8)
    args = ap.parse_args(argv)

    from biobuzz_sim.match.eval import evaluate

    print(f"{'方案':16s} {'roam':>16s} {'均分':>7s} {'红':>6s} {'蓝':>6s} "
          f"{'tip':>5s} {'卡死':>6s}")
    rows = []
    for name, rx, ry in CANDS:
        params = {"roam_red": [rx, ry], "roam_blue": [-rx, -ry]}
        s = evaluate(args.seed, args.n, args.jobs, params, None, "both")["summary"]
        rows.append((name, rx, ry, s))
        print(f"{name:16s} ({rx:+.1f},{ry:+.1f})  {s['candidate_score_mean']:7.1f} "
              f"{s['red_mean']:6.1f} {s['blue_mean']:6.1f} "
              f"{s['tips_per_match']:5.2f} {s['stuck_per_match']:6.2f}")

    base = rows[0][3]
    print("\n=== 相对基线 ===")
    for name, rx, ry, s in rows[1:]:
        ds = s["candidate_score_mean"] - base["candidate_score_mean"]
        dt = s["tips_per_match"] - base["tips_per_match"]
        dk = s["stuck_per_match"] - base["stuck_per_match"]
        print(f"{name:16s} 均分 {ds:+6.2f}  tip {dt:+5.2f}  卡死 {dk:+6.2f} 车·秒")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
