"""定点射击命中率：红蓝各射 N 发，直接比几何/弹道，绕开整场比赛的混沌。

    python tools/aim_probe.py --shots 40

做法：每发之前把机器人重置到自家 stances[0]、朝向格口，手里只留 1 个球，
然后直接调用执行器的 `_fire_one()`（真实的瞄准 + 弹道数学），让球飞 1.6 s，
再看**那一颗球**是否落进格内。

如果红蓝命中率一致 → 比赛级的命中率差异是噪声；
如果显著不同 → 几何/弹道里还有不对称，可以继续挖。

⚠ 必须作为脚本文件运行（进程池用 spawn）。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))


def _place(w, key: str, xy, look_at) -> None:
    import mujoco

    robot = w.robots[key]
    yaw = math.atan2(look_at[1] - xy[1], look_at[0] - xy[0])
    qa = w._qpos_adr(robot.body)
    w.data.qpos[qa:qa + 3] = [xy[0], xy[1], 0.055]
    w.data.qpos[qa + 3:qa + 7] = [math.cos(yaw / 2), 0.0, 0.0,
                                  math.sin(yaw / 2)]
    va = w._qvel_adr(robot.body)
    w.data.qvel[va:va + 6] = 0.0
    mujoco.mj_forward(w.model, w.data)


def one(spec) -> dict:
    import numpy as np

    from biobuzz_sim.match.actions import Action
    from biobuzz_sim.match.executor import RobotExecutor
    from biobuzz_sim.physics.mj_match import MjMatch

    alliance, shots, seed, jitter = spec
    w = MjMatch(seed=seed, visuals=False, field_collision=True,
                with_robots=True)
    w.build()
    try:
        key = "A" if alliance == "red" else "C"
        up = w.up_cell_index(alliance)
        cell = w._cell_world_centers(alliance)[up]
        stance = w._pick_stance(alliance, cell, prefer_dx=-0.32)
        rng = np.random.default_rng(seed)
        ex = RobotExecutor(w, key, rng, {"red": 0.0, "blue": 0.0})
        robot = w.robots[key]
        ts = float(w.model.opt.timestep)

        fired = landed = oob = 0
        probe_bid = _free_ball(w)
        jrng = np.random.default_rng(seed + 1000)
        for _ in range(shots):
            if probe_bid is None:
                break
            # 固定用同一颗球：先放回中立位置，再挂到机器人手里
            w.elements[probe_bid]["carried"] = False
            w.elements[probe_bid]["disabled"] = False
            qa = w._qpos_adr(probe_bid)
            w.data.qpos[qa:qa + 3] = [0.0, -1.55, 0.12]
            va = w._qvel_adr(probe_bid)
            w.data.qvel[va:va + 6] = 0.0
            w.set_ball_active(probe_bid, True)
            robot.carried = []

            # 真实比赛里执行器的放行条件是「站位误差 < 0.30 m、朝向误差 < 9°」，
            # 所以在那个范围内随机抖，测的是同样的入射几何。
            if jitter:
                ang = float(jrng.uniform(0.0, 2.0 * math.pi))
                rad = float(jrng.uniform(0.0, 0.30))
                xy = (stance[0] + rad * math.cos(ang),
                      stance[1] + rad * math.sin(ang))
                look = (cell[0] + float(jrng.uniform(-0.35, 0.35)),
                        cell[1] + float(jrng.uniform(-0.35, 0.35)))
            else:
                xy, look = stance, cell
            _place(w, key, xy, look)
            w.elements[probe_bid]["carried"] = True
            w.set_ball_active(probe_bid, False)
            robot.carried = [probe_bid]
            ex.action = Action("shoot", target=stance, hive=alliance)
            if not ex._fire_one():
                break
            fired += 1
            for _ in range(int(1.8 / ts)):
                w.step(ts)
            pos = w.data.xpos[probe_bid]
            if abs(pos[0]) > 1.9 or abs(pos[1]) > 1.9:
                oob += 1
            if w._inside_cell(alliance, probe_bid, up, margin=-0.02):
                landed += 1
        return {"alliance": alliance, "fired": fired, "landed": landed,
                "oob": oob, "jitter": jitter,
                "rate": landed / max(fired, 1)}
    finally:
        w.close()


def _free_ball(w):
    for bid, rec in w.elements.items():
        if not rec["carried"] and not rec["disabled"]:
            return bid
    return None


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="定点射击命中率")
    ap.add_argument("--shots", type=int, default=40)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jitter", action="store_true",
                    help="在站位 ±0.30 m / 朝向 ±9° 内随机抖动（模拟真实比赛）")
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    tasks = [("red", args.shots, args.seed, args.jitter),
             ("blue", args.shots, args.seed, args.jitter)]
    with ProcessPoolExecutor(max_workers=args.jobs) as ex:
        rows = list(ex.map(one, tasks))
    for row in rows:
        print(f"{row['alliance']:5s}: 发射 {row['fired']:3d}  进格 {row['landed']:3d}  "
              f"出界 {row['oob']:2d}  命中率 {row['rate']:.1%}")
    if len(rows) == 2:
        d = rows[0]["rate"] - rows[1]["rate"]
        print(f"\n红 − 蓝 命中率差 {d:+.1%}")
    if args.out:
        Path(args.out).write_text(json.dumps(rows, ensure_ascii=False, indent=2),
                                  encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
