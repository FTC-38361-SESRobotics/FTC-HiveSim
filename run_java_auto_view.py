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

from biobuzz_sim.gui.camera import (  # noqa: E402
    OrbitCam, PRESET_ORDER, bind_orbit_mouse, letterbox_image, render_rgb,
)
from biobuzz_sim.gui.theme import BG, BTN_BG, BTN_ON, FG, MUTED  # noqa: E402


def _make_renderer(model, w: int, h: int):
    import mujoco
    return mujoco.Renderer(model, height=h, width=w)


def _render(world, renderer, cam: OrbitCam):
    return render_rgb(renderer, world.data, cam, world=world)


# ---------------------------------------------------------------- 主循环
def _step_match(m, jm, bus, prev_seq, steps_per_tick, hold_ticks):
    """推进一个控制批次；返回新的 prev_seq。

    注意：等 cmd 的超时不能太短。旧默认 0.02 s 在渲染卡顿时会误判
    Java 已结束，车停在半路（2026-12-05）。
    """
    if not jm.java_done:
        # 进程已退 → 结束；否则多等一会拿指令
        if jm.proc is not None and jm.proc.poll() is not None:
            jm.java_done = True
            jm.java_exited = True
            jm._vx = jm._wz = 0.0
            jm._cmd_by_car = {}
        else:
            cmd = jm._wait_cmd(bus, prev_seq, timeout=2.0)
            if cmd is None:
                # 暂时没新指令：本批用上一拍功率继续推（追赶模式），不宣告结束
                pass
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



def _build_match(cfg, seed, java_class, bus_dir, classes, visuals: bool,
                 mode: str = "auto_only", hold_ticks: int = 1,
                 alliance: str = "red"):
    import numpy as np
    from biobuzz_sim.javaauto.bus import SharedBus
    from biobuzz_sim.javaauto.runner import JavaMatch
    from biobuzz_sim.match.actions import Action
    from biobuzz_sim.match.policies import ScriptedPolicy
    from biobuzz_sim.match.runner import MatchRunner

    class _Null:
        def act(self, obs):
            keys = ("A", "B") if alliance == "red" else ("C", "D")
            return {k: Action() for k in keys}

    rng = np.random.default_rng(seed)
    opp = "blue" if alliance == "red" else "red"
    m = MatchRunner(seed=seed, visuals=visuals,
                    policies={alliance: _Null(),
                              opp: ScriptedPolicy(opp, rng)},
                    auto_only=(mode == "auto_only"),
                    auto_alliance=alliance)
    bus_dir.mkdir(parents=True, exist_ok=True)
    jm = JavaMatch(cfg, seed, java_class, bus_dir, classes, alliance=alliance)
    jm.attach(m.world, m)
    bus = SharedBus(bus_dir)
    bus.create()
    ts = float(m.world.model.opt.timestep)
    steps_per_tick = max(1, int(round(0.004 / ts)))
    jm._write_state(bus, m.world, m)
    jm._world_ref = m.world
    jm.start_java(step_ms=ts * 1000.0 * steps_per_tick * max(1, int(hold_ticks)))
    return m, jm, bus, rng


def _handoff_to_ai(m, jm, bus, rng):
    """AUTO 结束：停 Java 覆盖，用户联盟交回内置 AI。"""
    from biobuzz_sim.match.policies import ScriptedPolicy
    jm._driving = False
    jm._java_driving = False
    jm._vx = jm._wz = 0.0
    jm._cmd_by_car = {}
    jm._write_state(bus, m.world, m)
    jm._await_java_exit(timeout=8.0)
    jm._collect_java()
    m.policies[jm.alliance] = ScriptedPolicy(jm.alliance, rng)


def _run_gui(cfg, seed, java_class, bus_dir, classes, speed: float,
             until: float, hold_ticks: int, mode: str = "auto_only",
             alliance: str = "red") -> dict:
    import tkinter as tk

    from PIL import Image, ImageTk

    m, jm, bus, rng = _build_match(
        cfg, seed, java_class, bus_dir, classes, True, mode=mode,
        hold_ticks=hold_ticks, alliance=alliance)
    w = m.world
    ts = float(w.model.opt.timestep)
    steps_per_tick = max(1, int(round(0.004 / ts)))
    root = tk.Tk()
    title = "BIOBUZZ · Java 整场观赛" if mode == "full" else "BIOBUZZ · Java AUTO"
    root.title(title)
    root.configure(bg=BG)

    bar = tk.Frame(root, bg=BG)
    bar.pack(fill="x", padx=6, pady=(6, 0))
    canvas = tk.Canvas(root, width=W, height=H, bg="#000000",
                       highlightthickness=0)
    canvas.pack(fill="both", expand=True)
    info = tk.StringVar(value="准备中…")
    tk.Label(root, textvariable=info, anchor="w", bg=BG,
             fg=FG, font=("Consolas", 10)).pack(fill="x")

    renderer = _make_renderer(w.model, W, H)
    cam = OrbitCam("overview")
    photo_ref = {"photo": None, "item": None, "rgb": None}
    state = {
        "prev_seq": -1,
        "t0": time.perf_counter(),
        "done": False,
        "frames": 0,
        "speed": float(speed),
        "paused": False,
        "java_phase": True,       # True=仍在跑 Java AUTO
        "handed_off": False,
    }

    def _resync_clock():
        sp = max(float(state["speed"]), 1e-6)
        state["t0"] = time.perf_counter() - m.clock.t / sp

    def draw():
        img = _render(w, renderer, cam)
        photo_ref["rgb"] = img
        cw = max(1, canvas.winfo_width())
        ch = max(1, canvas.winfo_height())
        pil, ox, oy = letterbox_image(img, cw, ch)
        photo = ImageTk.PhotoImage(pil)
        if photo_ref["item"] is None:
            photo_ref["item"] = canvas.create_image(ox, oy, anchor="nw",
                                                    image=photo)
        else:
            canvas.itemconfig(photo_ref["item"], image=photo)
            canvas.coords(photo_ref["item"], ox, oy)
        photo_ref["photo"] = photo

    def _finish():
        a = m.auto_result()
        print(f"sim={m.clock.t:.2f}s  AUTO={a['auto_points']}  "
              f"明细={a['breakdown']}")
        if m.finished and m.final is not None:
            sc = m.score.summary()
            print(f"整场 红{sc['red']['score']} : 蓝{sc['blue']['score']}")
        jm.kill()
        root.destroy()

    def toggle_pause(_e=None):
        state["paused"] = not state["paused"]
        btn_pause.config(text="继续" if state["paused"] else "暂停")
        if not state["paused"]:
            _resync_clock()

    def set_speed(s, _e=None):
        state["speed"] = float(s)
        speed_var.set(float(s))
        for b in speed_btns:
            b.config(bg=BTN_ON if abs(b.s - state["speed"]) < 1e-6 else BTN_BG)
        if not state["paused"]:
            _resync_clock()

    def on_scale(_v=None):
        set_speed(float(speed_var.get()))

    def set_cam(name):
        cam.apply_preset(name)
        for k, b in cam_btns.items():
            b.config(bg=BTN_ON if k == cam.mode else BTN_BG)

    btn_pause = tk.Button(bar, text="暂停", command=toggle_pause, width=6,
                          bg=BTN_BG, fg="#ffffff", relief="flat")
    btn_pause.pack(side="left", padx=2)
    speed_btns = []
    for s, txt in ((0.5, "0.5×"), (1.0, "1×"), (2.0, "2×")):
        b = tk.Button(bar, text=txt, command=lambda s=s: set_speed(s),
                      width=5, bg=BTN_ON if abs(s - speed) < 1e-6 else BTN_BG,
                      fg="#ffffff", relief="flat")
        b.s = s
        b.pack(side="left", padx=2)
        speed_btns.append(b)
    speed_var = tk.DoubleVar(value=float(speed))
    tk.Scale(bar, from_=0.25, to=4.0, resolution=0.25, orient="horizontal",
             length=140, variable=speed_var, command=on_scale,
             bg=BG, fg=FG, highlightthickness=0,
             troughcolor=BTN_BG, showvalue=0).pack(side="left", padx=6)
    cam_btns = {}
    for name, lab in (("overview", "全景"), ("red", "红"), ("blue", "蓝"),
                      ("topdown", "俯视"), ("follow_A", "A")):
        b = tk.Button(bar, text=lab, command=lambda n=name: set_cam(n),
                      width=4, bg=BTN_ON if name == "overview" else BTN_BG,
                      fg="#ffffff", relief="flat")
        b.pack(side="left", padx=1)
        cam_btns[name] = b
    tk.Label(bar, text="P 暂停 · 1-5 视角", bg=BG, fg=MUTED,
             font=("Microsoft YaHei UI", 9)).pack(side="left", padx=6)

    def _step_once():
        """AUTO：Java 步进；之后：纯 MatchRunner 步进。"""
        if state["java_phase"] and m.clock.phase == "AUTO":
            state["prev_seq"] = _step_match(
                m, jm, bus, state["prev_seq"], steps_per_tick, hold_ticks)
            return
        # TELEOP / TRANSITION
        for _ in range(steps_per_tick):
            if m.finished:
                break
            m.step(ts)

    def tick():
        # 结束条件
        if state["done"] or m.finished or m.clock.t >= until:
            state["done"] = True
            _finish()
            return
        # AUTO→整场交接
        if (mode == "full" and state["java_phase"]
                and m.clock.phase != "AUTO" and not state["handed_off"]):
            _handoff_to_ai(m, jm, bus, rng)
            state["handed_off"] = True
            state["java_phase"] = False
            _resync_clock()
        elif mode != "full" and m.clock.phase != "AUTO":
            state["done"] = True
            _finish()
            return

        sp = max(float(state["speed"]), 1e-6)
        if state["paused"]:
            draw()
            info.set(
                f"t={m.clock.t:5.2f}s / {until:.0f}s   已暂停   "
                f"{m.clock.phase}   ×{sp:g}")
            root.after(33, tick)
            return
        wall = time.perf_counter() - state["t0"]
        target_sim = wall * sp
        steps = 0
        max_catchup = 40
        while (not m.finished and m.clock.t < until
               and m.clock.t < target_sim and steps < max_catchup):
            # 中途可能切出 AUTO
            if (mode == "full" and state["java_phase"]
                    and m.clock.phase != "AUTO" and not state["handed_off"]):
                _handoff_to_ai(m, jm, bus, rng)
                state["handed_off"] = True
                state["java_phase"] = False
                _resync_clock()
                break
            if mode != "full" and m.clock.phase != "AUTO":
                break
            _step_once()
            steps += 1
        if steps == 0 and not m.finished:
            _step_once()
            steps = 1
        draw()
        state["frames"] += 1
        lag = target_sim - m.clock.t
        sc = m.score.summary()
        info.set(
            f"t={m.clock.t:5.2f}/{until:.0f}  {m.clock.phase}  "
            f"红{sc['red']['score']} : 蓝{sc['blue']['score']}  "
            f"TIP {w._tips['red']}:{w._tips['blue']}  "
            f"×{sp:g} 追赶{steps}  lag{lag:+.2f}s")
        if lag > 0.05:
            delay = 1
        else:
            nxt = state["t0"] + m.clock.t / sp
            delay = max(1, int((nxt - time.perf_counter()) * 1000))
        root.after(min(delay, 33), tick)

    bind_orbit_mouse(canvas, cam)
    root.bind("<KeyPress-p>", toggle_pause)
    root.bind("<KeyPress-P>", toggle_pause)
    for i, name in enumerate(PRESET_ORDER[:5]):
        root.bind(f"<KeyPress-{i + 1}>",
                  lambda e, n=name: set_cam(n))

    def _on_close():
        state["done"] = True
        jm.kill()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", _on_close)
    root.after(50, tick)
    try:
        root.mainloop()
    finally:
        jm.kill()
        jm._collect_java()
        try:
            renderer.close()
        except Exception:            # noqa: BLE001
            pass
        try:
            bus.close()
        except Exception:            # noqa: BLE001
            pass
        try:
            m.close()
        except Exception:            # noqa: BLE001
            pass
    return {"sim_seconds": round(float(m.clock.t), 3)}


def _run_frames(cfg, seed, java_class, bus_dir, classes, frames: int,
                frame_dt: float, hold_ticks: int, alliance: str = "red"):
    from PIL import Image, ImageDraw, ImageFont

    m, jm, bus, _rng = _build_match(
        cfg, seed, java_class, bus_dir, classes, True, mode="auto_only",
        hold_ticks=hold_ticks, alliance=alliance)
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
        jm.kill()
        jm._collect_java()
        try:
            renderer.close()
        except Exception:        # noqa: BLE001
            pass
        try:
            bus.close()
        except Exception:        # noqa: BLE001
            pass
        try:
            m.close()
        except Exception:        # noqa: BLE001
            pass
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="实时可视化运行 Java AUTO 程序")
    ap.add_argument("java")
    ap.add_argument("--config", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--speed", type=float, default=1.0,
                    help="播放倍速（1.0 = 实时，默认 1.0；窗口内可再调 / 暂停）")
    ap.add_argument("--mode", choices=["auto-only", "auto_only", "full"],
                    default="auto-only",
                    help="auto-only=只看 AUTO 30s；full=整场 158s（TELEOP=内置 AI）")
    ap.add_argument("--until", type=float, default=None,
                    help="结束仿真时间（默认：auto-only=30，full=158）")
    ap.add_argument("--hold-ticks", type=int, default=4,
                    help="一份电机指令连跑几个控制周期（默认 4；"
                         "要绝对确定性请用 run_java_auto.py）")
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

    import shutil
    import tempfile

    from biobuzz_sim.jarobot import port_config_check
    from run_java_auto import (_detect_alliance, _guess_class, build_shim,
                               compile_program)

    try:
        cfg = port_config_check(Path(args.config), java_path)
    except Exception as exc:                     # noqa: BLE001
        print(f"端口配置不合法：{exc}", file=sys.stderr)
        return 2

    alliance = _detect_alliance(cfg)
    tmp = Path(tempfile.mkdtemp(prefix="ftcviz_"))
    try:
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
                                 args.hold_ticks, alliance=alliance)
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

        mode = "full" if args.mode == "full" else "auto_only"
        until = args.until
        if until is None:
            until = 158.0 if mode == "full" else 30.0
        print("打开实时窗口…（关闭窗口即结束）", flush=True)
        print(f"mode={mode}  until={until:g}s  speed={args.speed:g}×", flush=True)
        res = _run_gui(cfg, args.seed, main_cls, tmp / "bus", classes,
                       args.speed, until, args.hold_ticks, mode=mode,
                       alliance=alliance)
        print(f"结束：sim={res['sim_seconds']}s")
        return 0
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
