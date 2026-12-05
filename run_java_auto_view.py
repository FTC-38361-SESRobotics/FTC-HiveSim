"""实时可视化运行 Java AUTO 程序 —— **看见车在动**。

    python run_java_auto_view.py examples/java/AutoShoot.java \
        --config examples/java/robot_config_A.yaml

打开一个窗口实时显示 3D 场景：车的运动、球的飞行、HIVE 翻转都看得见。
你也可以不用看任何数字：车动了就是动了。

为什么需要这个（2026-12-04）：分数只能证明「计分代码算出了数」，
不能证明「车真的在那做那件事」。用户不该靠读脚本判断结果对不对。

实现要点：
  · MuJoCo 的 `launch_passive` 是**同步**渲染：主循环每步调 sync()。
  · Java 子进程在后台线程里跑，主线程负责步进 + 渲染，
    所以渲染帧率不会被 Java 拖慢。
  · 支持 `--headless-frames N`：不开窗口，直接把 N 帧拼成图片
    （给没有显示器的环境 / 想看静态回放时用）。
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

ROOT = Path(__file__).resolve().parent


def _run_with_viewer(cfg, seed, java_class, bus_dir, classes, jdk,
                     speed: float, until: float,
                     max_fps: float = 60.0,
                     hold_ticks: int = 5) -> dict:
    """主线程渲染，Java 在子线程里跑。"""
    import mujoco
    import mujoco.viewer
    import numpy as np

    from biobuzz_sim.javaauto.runner import JavaMatch
    from biobuzz_sim.match.actions import Action
    from biobuzz_sim.match.policies import ScriptedPolicy
    from biobuzz_sim.match.runner import MatchRunner

    class _Null:
        def act(self, obs):
            return {k: Action() for k in ("A", "B")}

    rng = np.random.default_rng(seed)
    policies = {"red": _Null(), "blue": ScriptedPolicy("blue", rng)}
    m = MatchRunner(seed=seed, visuals=True, policies=policies)
    w = m.world

    bus_dir.mkdir(parents=True, exist_ok=True)
    jm = JavaMatch(cfg, seed, java_class, bus_dir, classes)
    jm.attach(w, m)
    jm.start_java()

    from biobuzz_sim.javaauto.bus import SharedBus
    bus = SharedBus(bus_dir)
    bus.create()
    jm._write_state(bus, w, m)

    ts = float(w.model.opt.timestep)
    steps_per_tick = max(1, int(round(0.004 / ts)))
    prev_seq = -1
    ticks = 0
    t0 = time.perf_counter()
    last_sync = 0.0

    with mujoco.viewer.launch_passive(w.model, w.data) as viewer:
        # 与 sandbox 保持一致的渲染设置：
        # HIVE 是半透明薄壳，不关背面剔除的话从一侧看会「整块消失」。
        # 少了这一行，场地/HIVE 的观感就和 sandbox 明显不同
        # （2026-12-05 用户反馈材质不一致就是这个）。
        try:
            viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_TEXTURE] = 1
            viewer.opt.flags[mujoco.mjtRndFlag.mjRND_CULL_FACE] = 0
        except Exception:            # noqa: BLE001
            pass
        # 摄像机俯视，方便看全局
        viewer.cam.distance = 4.6
        viewer.cam.elevation = -70
        viewer.cam.azimuth = 70
        while viewer.is_running() and m.clock.phase == "AUTO":
            cmd = None
            if not jm.java_done:
                cmd = jm._wait_cmd(bus, prev_seq, timeout=0.05)
                if cmd is None:
                    jm.java_done = True
                    jm._vx = jm._wz = 0.0
                else:
                    prev_seq = cmd["seq"]
                    jm._acked_seq = cmd["seq"]
                    if cmd["finished"]:
                        jm.java_done = True
                    jm._apply_cmd(w, cmd)
            if cmd is None and not jm.java_done:
                continue
            # 一次 Java 指令驱动多个控制周期：跨进程往返 ~0.2-0.5 ms，
            # 每个 4 ms 周期都往返一次会把 30 s 拖成 90+ s（实测 0.32x）。
            # 这里把 N 个周期合并成一次往返 —— 控制频率仍是 4 ms，
            # 只是「同一份电机指令」连跑 N 拍，与真实 FTC 的 50/100 Hz
            # 电机指令更新率一致，行为不变。
            jm._driving = True
            for _ in range(steps_per_tick * hold_ticks):
                m.step(ts)
            jm._driving = False
            ticks += hold_ticks
            jm._write_state(bus, w, m)
            # 渲染帧率必须**远低于**控制频率：物理一步只要 0.67 ms，
            # 而一次渲染要 11 ms。原来每个 4 ms 周期都 sync() = 要 250 FPS，
            # 实际只能跑到 0.37 倍速（2026-12-05 实测）。
            # 这里限到 max_fps，剩下的时间按 speed 把播放节奏压回实时。
            now = time.perf_counter()
            if now - last_sync >= 1.0 / max(1.0, max_fps):
                viewer.sync()
                last_sync = now
            target = t0 + m.clock.t / max(speed, 1e-6)
            dt = target - time.perf_counter()
            if dt > 0.001:
                time.sleep(min(dt, 0.02))
            if m.clock.t >= until:
                break

    auto = m.auto_result()
    jm.kill()
    return {"ticks": ticks, "auto": auto,
            "sim_seconds": round(float(m.clock.t), 3),
            "wall_s": round(time.perf_counter() - t0, 2),
            "trace": jm.trace}


def _render_frames(cfg, seed, java_class, bus_dir, classes, frames: int,
                   frame_dt: float) -> list:
    """无窗口：渲染若干帧并返回 PIL 图片（用于拼分镜）。"""
    import mujoco
    import numpy as np

    from biobuzz_sim.javaauto.runner import JavaMatch
    from biobuzz_sim.match.actions import Action
    from biobuzz_sim.match.policies import ScriptedPolicy
    from biobuzz_sim.match.runner import MatchRunner

    class _Null:
        def act(self, obs):
            return {k: Action() for k in ("A", "B")}

    rng = np.random.default_rng(seed)
    # 必须 visuals=True：否则不加载真实场地网格（mj_scene 的 20 个 mesh），
    # 地面只剩一块纯色板 —— 观感和 sandbox 完全不同。
    # 2026-12-05 用户反馈「材质和 sandbox 不一样」就是这个原因。
    m = MatchRunner(seed=seed, visuals=True,
                    policies={"red": _Null(),
                              "blue": ScriptedPolicy("blue", rng)})
    w = m.world
    bus_dir.mkdir(parents=True, exist_ok=True)
    jm = JavaMatch(cfg, seed, java_class, bus_dir, classes)
    jm.attach(w, m)
    jm.start_java()
    from biobuzz_sim.javaauto.bus import SharedBus
    bus = SharedBus(bus_dir)
    bus.create()
    jm._write_state(bus, w, m)

    renderer = mujoco.Renderer(w.model, height=480, width=640)
    ts = float(w.model.opt.timestep)
    steps_per_tick = max(1, int(round(0.004 / ts)))
    prev_seq = -1
    out = []
    next_shot = 0.0
    cam = mujoco.MjvCamera()
    cam.distance, cam.elevation, cam.azimuth = 4.6, -70, 70
    try:
        while m.clock.phase == "AUTO" and len(out) < frames:
            cmd = None
            if not jm.java_done:
                cmd = jm._wait_cmd(bus, prev_seq, timeout=0.05)
                if cmd is None:
                    jm.java_done = True
                    jm._vx = jm._wz = 0.0
                else:
                    prev_seq = cmd["seq"]
                    jm._acked_seq = cmd["seq"]
                    if cmd["finished"]:
                        jm.java_done = True
                    jm._apply_cmd(w, cmd)
            if jm.java_done and cmd is None:
                pass
            jm._driving = True
            for _ in range(steps_per_tick):
                m.step(ts)
            jm._driving = False
            jm._write_state(bus, w, m)
            if m.clock.t >= next_shot:
                renderer.update_scene(w.data, camera=cam)
                out.append((round(float(m.clock.t), 2),
                            renderer.render().copy()))
                _pp = w.data.xpos[w.robots["A"].body]
                up = w.up_cell_index("red")
                load = sum(float(r["mass"]) for b, r in w.elements.items()
                           if not r["carried"] and not r["disabled"]
                           and w._inside_cell("red", b, up, strict=True))
                print(f"  [帧] t={m.clock.t:5.1f}s  A=({_pp[0]:+.2f},{_pp[1]:+.2f})  "
                      f"格内={load*1000:.0f}g  翻转={w._tips['red']}",
                      flush=True)
                next_shot += frame_dt
    finally:
        renderer.close()
        jm.kill()
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="实时可视化运行 Java AUTO 程序")
    ap.add_argument("java")
    ap.add_argument("--config", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--speed", type=float, default=1.0,
                    help="播放倍速（1.0 = 实时，2.0 = 两倍速）")
    ap.add_argument("--until", type=float, default=30.0)
    ap.add_argument("--hold-ticks", type=int, default=5,
                    help="一份电机指令连跑几个控制周期（越大越快；"
                         "5 = 20 ms 更新一次，与真实 FTC 电调一致）")
    ap.add_argument("--max-fps", type=float, default=60.0,
                    help="渲染帧率上限（渲染很贵，限帧才不会拖慢模拟）")
    ap.add_argument("--headless-frames", type=int, default=0,
                    help=">0 时不开窗口，渲染这么多帧拼成图片")
    ap.add_argument("--frame-dt", type=float, default=2.0)
    ap.add_argument("--out", default="logs/java_auto_frames.png")
    ap.add_argument("--gif", default=None,
                    help="同时导出 GIF 动画（更快看全过程）")
    args = ap.parse_args(argv)

    java_path = Path(args.java)
    if not java_path.is_file():
        print(f"找不到 {java_path}", file=sys.stderr)
        return 2

    import tempfile

    from run_java_auto import _guess_class, build_shim, compile_program
    from biobuzz_sim.jarobot import port_config_check

    try:
        cfg = port_config_check(Path(args.config), java_path)
    except Exception as exc:                     # noqa: BLE001
        print(f"端口配置不合法：{exc}", file=sys.stderr)
        return 2

    tmp = Path(tempfile.mkdtemp(prefix="ftcviz_"))
    classes = tmp / "classes"
    classes.mkdir()
    ok, msg = build_shim(classes)
    if not ok:
        print(f"shim 编译失败：\n{msg}", file=sys.stderr)
        return 3
    ok, msg = compile_program(java_path, classes, classes)
    if not ok:
        print(f"你的程序编译失败：\n{msg}", file=sys.stderr)
        return 3
    main_cls = _guess_class(java_path)
    print(f"编译通过：{main_cls}", flush=True)

    if args.headless_frames > 0:
        print(f"无窗口渲染 {args.headless_frames} 帧…", flush=True)
        frames = _render_frames(cfg, args.seed, main_cls, tmp / "bus",
                                classes, args.headless_frames, args.frame_dt)
        from PIL import Image, ImageDraw, ImageFont
        if not frames:
            print("没有采到帧", file=sys.stderr)
            return 1
        try:
            f = ImageFont.truetype("msyh.ttc", 18)
        except OSError:
            f = ImageFont.load_default()
        cols = 3
        rows = (len(frames) + cols - 1) // cols
        w0, h0 = frames[0][1].shape[1], frames[0][1].shape[0]
        sheet = Image.new("RGB", (cols * w0, rows * h0), (16, 20, 24))
        d0 = ImageDraw.Draw(sheet)
        for i, (t, arr) in enumerate(frames):
            im = Image.fromarray(arr)
            x, y = (i % cols) * w0, (i // cols) * h0
            sheet.paste(im, (x, y))
            d0.text((x + 8, y + 6), f"t={t:5.1f}s", fill=(250, 230, 120), font=f)
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        sheet.save(out)
        print(f"分镜写入 {out.resolve()}")
        if args.gif:
            gp = Path(args.gif)
            gp.parent.mkdir(parents=True, exist_ok=True)
            imgs = [Image.fromarray(a) for _t, a in frames]
            imgs[0].save(gp, save_all=True, append_images=imgs[1:],
                         duration=int(max(args.frame_dt, 0.2) * 1000),
                         loop=0)
            print(f"GIF 写入 {gp.resolve()}")
        return 0

    print("打开实时窗口…（关闭窗口即结束）", flush=True)
    res = _run_with_viewer(cfg, args.seed, main_cls, tmp / "bus", classes,
                           None, args.speed, args.until, args.max_fps,
                           args.hold_ticks)
    a = res.get("auto") or {}
    wall = res.get("wall_s", 0.0)
    rate = (res["sim_seconds"] / wall) if wall > 0 else 0.0
    print(f"ticks={res['ticks']}  sim={res['sim_seconds']}s  "
          f"墙钟={wall:.1f}s  → {rate:.2f}x 实时  "
          f"AUTO={a.get('auto_points')}  明细={a.get('breakdown')}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
