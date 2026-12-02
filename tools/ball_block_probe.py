"""弹道干扰可行性实验：车身到底能不能挡住 70° 投篮？

    python tools/ball_block_probe.py --shots 12

做法（不猜、不算错）：
  1. 把红队 A 车放到真实发射站位，用 `executor` 的真实弹道解算器发射；
  2. 逐步积分，记录球在「发射点 → 格口」之间的**最低高度**；
  3. 和机器人车体最高点比较（挡板顶 z≈0.2075 m、底盘顶 z≈0.215 m）。

如果球在整段弹道上都高于车体，那**任何地面机器人都挡不住投篮** ——
防守只能靠「占位（不让它射）」或「断粮（不让它凑齐球）」，不能靠「挡弹道」。

结论会直接决定要不要继续投入 blocker 这条线。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

# 车体最高点（robot_model.build_simple_robot 的常量）：
#   挡板 skirt_top = 0.2075（相对车体原点偏移后落在世界 z≈0.2075）
#   底盘 chassis 顶       = 0.215
ROBOT_TOP_Z = 0.215
BALL_R = 0.0356


def measure(stance, mouth, cell_c, w, executor, shots: int, dt: float) -> dict:
    """发射 `shots` 次，统计弹道最低高度与命中率。"""
    from biobuzz_sim.match.actions import Action

    lows, entries, peaks = [], 0, []
    for i in range(shots):
        executor.shot_gate["red"] = 0.0
        executor.slot = i % 4
        executor.rng = np.random.default_rng(1000 + i)   # 固定散布，可复现

        before = set(executor.robot.carried)
        if not executor._maybe_fire():
            continue
        after = set(executor.robot.carried)
        fired = list(before - after)
        if not fired:
            continue
        bid = fired[0]

        # 记录这一发的弹道
        lo = 1e9
        peak = -1e9
        hit = False
        travelled_lo = 1e9
        for _ in range(int(3.0 / dt)):
            w.step(dt)
            p = w.data.xpos[bid].copy()
            lo = min(lo, float(p[2]))
            peak = max(peak, float(p[2]))
            # 只统计「还在发射点到格口之间」的部分
            d0 = float(np.linalg.norm(p[:2] - np.array(stance)))
            if d0 <= float(np.linalg.norm(np.array(mouth[:2]) - np.array(stance))) + 0.15:
                travelled_lo = min(travelled_lo, float(p[2]))
            if w._inside_cell("red", bid, w.up_cell_index("red"), margin=0.0):
                hit = True
        lows.append(travelled_lo if travelled_lo < 1e8 else lo)
        peaks.append(peak)
        entries += int(hit)
        # 把球放回，供下一发使用
        w.elements[bid]["carried"] = True
        w.elements[bid]["disabled"] = False
        w.set_ball_active(bid, False)
        executor.robot.carried.append(bid)

    return {
        "shots": len(lows),
        "entries": entries,
        "hit_rate": round(entries / len(lows), 3) if lows else 0.0,
        "min_altitude_m": round(min(lows), 3) if lows else None,
        "mean_min_altitude_m": round(float(np.mean(lows)), 3) if lows else None,
        "peak_altitude_m": round(float(np.max(peaks)), 3) if peaks else None,
        "robot_top_z": ROBOT_TOP_Z,
        "clearance_m": (round(min(lows) - ROBOT_TOP_Z, 3) if lows else None),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="车身能否挡住 70° 投篮")
    ap.add_argument("--shots", type=int, default=12)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    from biobuzz_sim.match.executor import RobotExecutor
    from biobuzz_sim.physics.mj_match import MjMatch

    w = MjMatch(seed=args.seed, visuals=False, field_collision=True,
                with_robots=True)
    w.build()
    try:
        dt = float(w.model.opt.timestep)
        up = w.up_cell_index("red")
        cell = w._cell_world_centers("red")[up]
        stance = np.array(w._pick_stance("red", cell, prefer_dx=-0.32))
        from biobuzz_sim.physics import cell_geometry
        rot = w.data.xmat[w.hive_body["red"]].reshape(3, 3)
        mouth = (w.data.xpos[w.hive_body["red"]]
                 + rot @ np.array(cell_geometry.mouth_point_local(up)))

        # 把 A 车放到站位（直接写 free joint），发 4 个球
        rob = w.robots["A"]
        qa = w._qpos_adr(rob.body)
        w.data.qpos[qa:qa + 3] = [stance[0], stance[1], 0.160]
        w.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        va = w._qvel_adr(rob.body)
        w.data.qvel[va:va + 6] = 0.0
        mujoco.mj_forward(w.model, w.data)

        free = [bid for bid, rec in w.elements.items()
                if not rec["carried"] and not rec["disabled"]][:4]
        for bid in free:
            w.elements[bid]["carried"] = True
            w.set_ball_active(bid, False)
            rob.carried.append(bid)

        ex = RobotExecutor(w, "A", np.random.default_rng(0),
                           {"red": 0.0, "blue": 0.0})
        res = measure(stance, mouth, cell, w, ex, args.shots, dt)

        print("=== 弹道 vs 车体 ===")
        print(f"  发射站位      ({stance[0]:+.3f}, {stance[1]:+.3f})")
        print(f"  格口中心      ({mouth[0]:+.3f}, {mouth[1]:+.3f}, {mouth[2]:+.3f})")
        print(f"  水平距离      {np.linalg.norm(mouth[:2]-stance[:2]):.3f} m")
        print(f"  发射 {res['shots']} 发，进格 {res['entries']} 发"
              f"（{res['hit_rate']:.0%}）")
        print(f"  弹道最低高度  {res['min_altitude_m']} m")
        print(f"  弹道最高点    {res['peak_altitude_m']} m")
        print(f"  车体最高点    {res['robot_top_z']} m")
        print(f"  净空（最低高度 − 车体）  {res['clearance_m']} m")
        verdict = ("可以挡住" if (res["clearance_m"] or 1) < 0
                   else "挡不住：球全程在车体之上")
        print(f"\n  → {verdict}")

        if args.out:
            p = Path(args.out)
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(json.dumps(res, ensure_ascii=False, indent=2),
                         encoding="utf-8")
            print(f"  结果写入 {p}")
        return 0
    finally:
        w.close()


if __name__ == "__main__":
    raise SystemExit(main())
