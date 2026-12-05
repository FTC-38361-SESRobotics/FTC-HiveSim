"""实时可视化运行 Java AUTO 程序 —— 与 sandbox **完全相同的渲染路径**。

    python run_java_auto_view.py examples/java/AutoShoot.java \
        --config examples/java/robot_config_A.yaml --speed 2

## 为什么要自己画窗口

最初用 `mujoco.viewer.launch_passive` 开窗口，结果是：HIVE 半透明外壳
**背面和外侧一圈会直接消失** —— 有些面片看起来完全没有遮挡，像被挖掉。

`biobuzz_model/tools/hive_sandbox.py` 里同样的模型、同样的材质却没有这个问题。
区别在**渲染路径**：

| | 渲染方式 |
|---|---|
| sandbox（正确） | `mujoco.Renderer.render()` → RGB 数组 → Tkinter Canvas |
| launch_passive（有问题） | MuJoCo 内置的实时窗口后端 |

半透明物体的**绘制顺序**在两条路径里不一样。sandbox 那条是逐帧完整重绘，
顺序稳定，所以外壳的每一面都画出来。

所以这里直接复用 sandbox 的做法：**Renderer + Tkinter**。
材质（含 HIVE 的 alpha=0.12）保持与 sandbox 完全一致。

## 用法

```bash
# 实时窗口
python run_java_auto_view.py MyAuto.java --config robot.yaml --speed 2

# 不开窗口：渲染分镜图 + GIF
python run_java_auto_view.py MyAuto.java --config robot.yaml \
    --headless-frames 14 --frame-dt 1.0 --out logs/story.png --gif logs/run.gif
```

鼠标：左键拖动旋转、滚轮缩放。
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

ROOT = Path(__file__).resolve().parent

W, H = 960, 640


# ---------------------------------------------------------------- 相机
class OrbitCam:
    """与 sandbox 同款轨道相机。"""

    def __init__(self):
        self.dist = 3.6
        self.azimuth = 70.0
        self.elevation = -38.0
        self.look = [0.0, 0.0, 0.35]


def _make_renderer(model, w: int, h: int):
    import mujoco
    return mujoco.Renderer(model, height=h, width=w)


def _render(w, renderer, cam: OrbitCam):
    """和 sandbox 的 render() 一模一样。"""
    import mujoco
    c = mujoco.MjvCamera()
    c.distance = cam.dist
    c.azimuth = cam.azimuth
    c.elevation = cam.elevation
    c.lookat[:] = cam.look
    renderer.update_scene(w.data, camera=c)
    try:
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_CULL_FACE] = 0
    except Exception:            # noqa: BLE001
        pass
    return renderer.render()


# ---------------------------------------------------------------- 主循环
def _step_match(m, jm, bus, prev_seq, steps_per_tick, hold_ticks):
    """推进一个控制批次；返回新的 prev_seq。"""
    cmd = None
    if not jm.java_done:
        cmd = jm._wait_cmd(bus, prev_seq, timeout=0.02)
        if cmd is None:
            jm.java_done = True
            jm._vx = jm._wz = 0.0
        else:
            prev_seq = cmd["seq"]
            jm._acked_seq = cmd["seq"]
            if cmd["finished"]:
                jm.java_done = True
            jm._apply_cmd(m.world, cmd)
    jm._driving = True
    for _ in range(steps_per_tick * hold_ticks):
        m.step(float(m.world.model.opt.timestep))
    jm._driving = False
    jm._write_state(bus, m.world, m)
    return prev_seq



def _build_match(cfg, seed, java_class, bus_dir, classes, visuals: bool):
    import numpy as np
    from biobuzz_sim.javaauto.bus import SharedBus
    from biobuzz_sim.javaauto.runner import JavaMatch
    from biobuzz_sim.match.actions import Action
    from biobuzz_sim.match.policies import ScriptedPolicy
    from biobuzz_sim.match.runner import MatchRunner

    class _Null:
        def act(self, obs):
            return {k: Action() for k in ("A", "B")}

    rng = np.random.default_rng(seed)
    m = MatchRunner(seed=seed, visuals=visuals,
                    policies={"red": _Null(),
                              "blue": ScriptedPolicy("blue", rng)})
    bus_dir.mkdir(parents=True, exist_ok=True)
    jm = JavaMatch(cfg, seed, java_class, bus_dir, classes)
    jm.attach(m.world, m)
    bus = SharedBus(bus_dir)
    bus.create()
    jm._write_state(bus, m.world, m)
    jm._world_ref = m.world
    jm.start_java()
    return m, jm, bus


def _run_gui(cfg, seed, java_class, bus_dir, classes, speed: float,
             until: float, hold_ticks: int) -> dict:
    import tkinter as tk

    from PIL import Image, ImageTk

    m, jm, bus = _build_match(cfg, seed, java_class, bus_dir, classes, True)
    w = m.world
    ts = float(w.model.opt.timestep)
    steps_per_tick = max(1, int(round(0.004 / ts)))

    root = tk.Tk()
    root.title("BIOBUZZ · Java AUTO 实时可视化")
    canvas = tk.Canvas(root, width=W, height=H, bg="#14181d",
                       highlightthickness=0)
    canvas.pack()
    info = tk.StringVar(value="准备中…")
    tk.Label(root, textvariable=info, anchor="w", bg="#14181d",
             fg="#cfd8e3", font=("Consolas", 10)).pack(fill="x")

    renderer = _make_renderer(w.model, W, H)
    cam = OrbitCam()
    photo_ref = {"photo": None, "item": None}
    state = {"prev_seq": -1, "t0": time.perf_counter(), "done": False,
             "last": time.perf_counter(), "frames": 0}

    def draw():
        img = _render(w, renderer, cam)
        photo = ImageTk.PhotoImage(Image.fromarray(img))
        if photo_ref["item"] is None:
            photo_ref["item"] = canvas.create_image(0, 0, anchor="nw",
                                                    image=photo)
        else:
            canvas.itemconfig(photo_ref["item"], image=photo)
        photo_ref["photo"] = photo         # 必须持有引用，否则被回收

    def _finish():
        a = m.auto_result()
        print(f"sim={m.clock.t:.2f}s  AUTO={a['auto_points']}  "
              f"明细={a['breakdown']}")
        jm.kill()
        root.destroy()

    def tick():
        if state["done"] or m.clock.phase != "AUTO" or m.clock.t >= until:
            state["done"] = True
            _finish()
            return
        state["prev_seq"] = _step_match(m, jm, bus, state["prev_seq"],
                                        steps_per_tick, hold_ticks)
        draw()
        state["frames"] += 1
        info.set(f"t={m.clock.t:5.2f}s / {until:.0f}s   "
                 f"{m.clock.phase}   翻转 红{w._tips['red']} 蓝{w._tips['blue']}   "
                 f"帧 {state['frames']}   （左键拖动旋转 / 滚轮缩放）")
        # 按 speed 控制播放节奏
        target = state["t0"] + m.clock.t / max(speed, 1e-6)
        delay = max(1, int((target - time.perf_counter()) * 1000))
        root.after(min(delay, 50), tick)

    # 鼠标交互
    def on_press(e):
        state["drag"] = (e.x, e.y)

    def on_drag(e):
        d = state.get("drag")
        if not d:
            return
        cam.azimuth -= (e.x - d[0]) * 0.5
        cam.elevation = max(-89, min(25, cam.elevation + (e.y - d[1]) * 0.35))
        state["drag"] = (e.x, e.y)

    def on_wheel(e):
        cam.dist = max(0.8, min(9.0, cam.dist * (0.9 if e.delta > 0 else 1.1)))

    canvas.bind("<ButtonPress-1>", on_press)
    canvas.bind("<B1-Motion>", on_drag)
    canvas.bind("<MouseWheel>", on_wheel)

    root.after(50, tick)
    root.mainloop()
    try:
        renderer.close()
    except Exception:            # noqa: BLE001
        pass
    return {"sim_seconds": round(float(m.clock.t), 3)}


def _run_frames(cfg, seed, java_class, bus_dir, classes, frames: int,
                frame_dt: float, hold_ticks: int):
    from PIL import Image, ImageDraw, ImageFont

    m, jm, bus = _build_match(cfg, seed, java_class, bus_dir, classes, True)
    w = m.world
    ts = float(w.model.opt.timestep)
    steps_per_tick = max(1, int(round(0.004 / ts)))
    renderer = _make_renderer(w.model, 640, 480)
    cam = OrbitCam()
    prev_seq = -1
    out, nxt = [], 0.0
    try:
        while m.clock.phase == "AUTO" and len(out) < frames:
            prev_seq = _step_match(m, jm, bus, prev_seq, steps_per_tick,
                                   hold_ticks)
            if m.clock.t >= nxt:
                img = _render(w, renderer, cam)
                out.append((round(float(m.clock.t), 2), img.copy()))
                print(f"  [帧] t={m.clock.t:5.1f}s", flush=True)
                nxt += frame_dt
    finally:
        try:
            renderer.close()
        except Exception:        # noqa: BLE001
            pass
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
    ap.add_argument("--hold-ticks", type=int, default=3,
                    help="一份电机指令连跑几个控制周期（越大越快）")
    ap.add_argument("--headless-frames", type=int, default=0,
                    help=">0 时不开窗口，渲染这么多帧拼成图片")
    ap.add_argument("--frame-dt", type=float, default=2.0)
    ap.add_argument("--out", default="logs/java_auto_frames.png")
    ap.add_argument("--gif", default=None)
    args = ap.parse_args(argv)

    java_path = Path(args.java)
    if not java_path.is_file():
        print(f"找不到 {java_path}", file=sys.stderr)
        return 2

    import tempfile

    from biobuzz_sim.jarobot import port_config_check
    from run_java_auto import _guess_class, build_shim, compile_program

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
        print(f"渲染 {args.headless_frames} 帧…", flush=True)
        frames = _run_frames(cfg, args.seed, main_cls, tmp / "bus", classes,
                             args.headless_frames, args.frame_dt,
                             args.hold_ticks)
        if not frames:
            print("没有采到帧", file=sys.stderr)
            return 1
        from PIL import Image, ImageDraw, ImageFont
        try:
            f = ImageFont.truetype("msyh.ttc", 18)
        except OSError:
            f = ImageFont.load_default()
        cols = 3
        rows = (len(frames) + cols - 1) // cols
        h0, w0 = frames[0][1].shape[:2]
        sheet = Image.new("RGB", (cols * w0, rows * h0), (16, 20, 24))
        d0 = ImageDraw.Draw(sheet)
        for i, (t, arr) in enumerate(frames):
            x, y = (i % cols) * w0, (i // cols) * h0
            sheet.paste(Image.fromarray(arr), (x, y))
            d0.text((x + 8, y + 6), f"t={t:5.1f}s", fill=(250, 230, 120),
                    font=f)
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        sheet.save(out)
        print(f"分镜写入 {out.resolve()}")
        if args.gif:
            gp = Path(args.gif)
            gp.parent.mkdir(parents=True, exist_ok=True)
            imgs = [Image.fromarray(a) for _t, a in frames]
            imgs[0].save(gp, save_all=True, append_images=imgs[1:],
                         duration=int(max(args.frame_dt, 0.2) * 1000), loop=0)
            print(f"GIF 写入 {gp.resolve()}")
        return 0

    print("打开实时窗口…（关闭窗口即结束）", flush=True)
    res = _run_gui(cfg, args.seed, main_cls, tmp / "bus", classes,
                   args.speed, args.until, args.hold_ticks)
    print(f"结束：sim={res['sim_seconds']}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
