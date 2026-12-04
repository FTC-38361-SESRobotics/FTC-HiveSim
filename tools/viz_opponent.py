"""对手「局面识别 + 规划」可视化（俯视图分镜）。

    python tools/viz_opponent.py --seed 3 --opponent counter_blocker --out logs/opp.png
    python tools/viz_opponent.py --seed 3 --opponent counter_poacher --frames 6

每个分镜画一帧俯视图，并回答两个问题：

**它在看什么（识别）**
  · 对手自己的 HIVE 威胁：已进格多少克、还差多少克/几个花粉、威胁等级 0–3
  · 哪台车载荷最多（最可能出手）
  · 它盯上了哪几颗球（按距离排序的前 3 颗，用圈标出）
  · 它已经站住了哪些站位

**它要做什么（规划）**
  · 每台车的角色（rusher / blocker / poacher）
  · 这一帧选中的动作与目标点（箭头）
  · 本场到目前为止的防守事件时间线

采样策略：优先抓「威胁等级变化」「防守角色改变动作」的瞬间，
其余均匀补齐 —— 这些才是决策真正发生的地方。

依赖只有 Pillow（项目本来就没装 matplotlib）。
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from PIL import Image, ImageDraw, ImageFont  # noqa: E402

from biobuzz_sim.match import rules  # noqa: E402
from biobuzz_sim.match.opponent import estimate_threat  # noqa: E402

# ---------------------------------------------------------------- 画布
SCALE = 210              # px / m
PAD = 26
PANEL_W = 430            # 右侧说明栏
FIELD_HALF = rules.FIELD_HALF_M

BG = (14, 18, 22)
FIELD = (24, 34, 30)
LINE = (58, 74, 66)
RED = (214, 72, 74)
BLUE = (78, 132, 214)
POLLEN = (226, 208, 92)
NECTAR_R = (206, 96, 96)
NECTAR_B = (110, 140, 220)
TEXT = (222, 230, 236)
MUTED = (140, 156, 168)
ACCENT = (238, 176, 74)


def _font(size: int):
    """优先用带中文字形的字体，否则中文会渲染成方块。"""
    for name in ("msyh.ttc", "msyhl.ttc", "simhei.ttf", "simsun.ttc",
                 "NotoSansCJK-Regular.ttc", "PingFang.ttc",
                 "consola.ttf", "arial.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


F_TITLE = _font(17)
F_BODY = _font(13)
F_SMALL = _font(11)


def to_px(x: float, y: float):
    """场地坐标（米，中心原点）→ 像素。y 轴翻转，让 +y 朝上。"""
    return (PAD + (x + FIELD_HALF) * SCALE,
            PAD + (FIELD_HALF - y) * SCALE)


def _rect(draw, rect, color, width=1):
    x0, x1, y0, y1 = rect
    a = to_px(x0, y1)
    b = to_px(x1, y0)
    draw.rectangle([a, b], outline=color, width=width)


# ---------------------------------------------------------------- 数据采集
def collect(seed: int, opponent: str, max_frames: int, dt: float,
            seconds: float = 0.0):
    """跑一场，收集决策候选帧，再按时间均匀挑出 max_frames 帧。

    只按「变化即取」会把帧全挤在比赛末段的密集决策里；这里改成
    先收候选、再均匀采样，并强制包含「威胁等级最高」的那一帧，
    因为它才是对手真正被触发的时刻。
    """
    import numpy as np

    from biobuzz_sim.match.opponents import make_opponent
    from biobuzz_sim.match.policies import ScriptedPolicy
    from biobuzz_sim.match.runner import MatchRunner

    rng = np.random.default_rng(seed)
    red = ScriptedPolicy("red", rng)
    blue = make_opponent(opponent, "blue", rng)
    m = MatchRunner(seed=seed, visuals=False,
                    policies={"red": red, "blue": blue})
    cands = []
    try:
        w = m.world
        ts = float(w.model.opt.timestep)
        last_sig = None
        last_take = -99.0
        while not m.finished:
            m.step(ts)
            if seconds and w.time >= seconds:
                break
            if w.time - last_take < 0.5:
                continue
            obs = m.observe()
            threat = estimate_threat(obs, red.alliance)
            acts = {k: m.executors[k].action for k in ("C", "D")}
            sig = (threat.level,
                   tuple(sorted((k, a.kind, a.ball, a.target)
                                for k, a in acts.items())))
            changed = sig != last_sig
            if not changed and (w.time - last_take) < 8.0:
                continue
            last_sig = sig
            last_take = w.time
            cands.append(_snapshot(w, obs, m, blue, threat, acts))
            if len(cands) >= 240:
                break
    finally:
        m.close()

    if not cands:
        return []
    if len(cands) <= max_frames:
        return cands

    # 均匀按时间挑 max_frames 个
    step = len(cands) / float(max_frames)
    picked = [cands[min(len(cands) - 1, int(i * step))]
              for i in range(max_frames)]
    # 强制纳入威胁最高的帧（若不在里面就替换掉最接近的一个）
    peak = max(cands, key=lambda c: (c["threat"]["level"],
                                     -c["threat"]["grams_to_tip"]))
    if peak not in picked and peak["threat"]["level"] >= 1:
        nearest = min(range(len(picked)),
                      key=lambda i: abs(picked[i]["t"] - peak["t"]))
        picked[nearest] = peak
    picked.sort(key=lambda c: c["t"])
    return picked


def _snapshot(w, obs, m, blue, threat, acts):
    """把这一帧要画的全部信息取出来（脱离 world 之后仍可用）。"""
    robots = []
    for key, r in obs.robots.items():
        pos = w.data.xpos[w.robots[key].body]
        robots.append({"key": key, "alliance": r.alliance,
                       "x": float(pos[0]), "y": float(pos[1]),
                       "carried": len(w.robots[key].carried),
                       "action": acts.get(key)})
    balls = [{"x": b.x, "y": b.y, "kind": b.kind} for b in obs.balls]
    hives = {}
    for a in ("red", "blue"):
        up = w.up_cell_index(a)
        cells = w._cell_world_centers(a)
        hives[a] = {
            "up": up,
            "cells": [(float(c[0]), float(c[1])) for c in cells],
            "load_g": obs.hives[a].load_g if a in obs.hives else 0.0,
            "stance": [tuple(s) for s in obs.hives[a].stances] if a in obs.hives else [],
        }
    return {
        "t": float(w.time),
        "phase": m.clock.phase,
        "remaining": float(m.clock.remaining),
        "robots": robots,
        "balls": balls,
        "hives": hives,
        "threat": {
            "level": threat.level, "cell_g": threat.cell_g,
            "hands_g": threat.hands_g, "grams_to_tip": threat.grams_to_tip,
            "balls_to_tip": threat.balls_to_tip,
            "loaded_key": threat.loaded_key,
            "target_balls": list(threat.target_balls),
            "stances_taken": list(threat.stances_taken),
            "alliance": threat.alliance,
        },
        "roles": list(blue.roles),
        "events": list(blue.events),
        "scores": dict(obs.scores),
    }


# ---------------------------------------------------------------- 绘制
def draw_frame(fr, opponent: str) -> Image.Image:
    size = int(2 * (FIELD_HALF * SCALE + PAD))
    img = Image.new("RGB", (size + PANEL_W, size), BG)
    d = ImageDraw.Draw(img)

    # --- 场地
    a = to_px(-FIELD_HALF, FIELD_HALF)
    b = to_px(FIELD_HALF, -FIELD_HALF)
    d.rectangle([a, b], fill=FIELD, outline=LINE, width=2)
    for gx in (-0.9, 0.9):
        p0 = to_px(gx, -FIELD_HALF)
        p1 = to_px(gx, FIELD_HALF)
        d.line([p0, p1], fill=(38, 52, 46), width=1)
    d.text((PAD + 4, PAD + 4), f"t={fr['t']:5.1f}s  {fr['phase']}  "
                               f"剩余 {fr['remaining']:.0f}s",
           fill=MUTED, font=F_SMALL)

    # --- 区域
    _rect(d, rules.LOADING_ZONE["red"], (120, 40, 44))
    _rect(d, rules.LOADING_ZONE["blue"], (40, 70, 120))
    _rect(d, rules.GARDEN["red"], (120, 100, 40))
    _rect(d, rules.GARDEN["blue"], (40, 90, 120))
    for fx, fy in rules.FLOWER_BASES:
        p = to_px(fx, fy)
        d.ellipse([p[0] - 11, p[1] - 11, p[0] + 11, p[1] + 11],
                  outline=(150, 128, 60), width=1)

    # --- HIVE 两个格 + 站位
    for alliance, color in (("red", RED), ("blue", BLUE)):
        h = fr["hives"][alliance]
        for i, (cx, cy) in enumerate(h["cells"]):
            p = to_px(cx, cy)
            r = 0.16 * SCALE
            up = (i == h["up"])
            d.rectangle([p[0] - r, p[1] - r * 0.75, p[0] + r, p[1] + r * 0.75],
                        outline=color if up else (90, 90, 90),
                        width=3 if up else 1)
            if up:
                d.text((p[0] - 8, p[1] - 6), "UP", fill=color, font=F_SMALL)
        for si, s in enumerate(h["stance"]):
            p = to_px(s[0], s[1])
            taken = si in fr["threat"]["stances_taken"]
            d.line([p[0] - 6, p[1], p[0] + 6, p[1]],
                   fill=ACCENT if taken else (86, 96, 104), width=2)
            d.line([p[0], p[1] - 6, p[0], p[1] + 6],
                   fill=ACCENT if taken else (86, 96, 104), width=2)

    # --- 球
    targets = set(fr["threat"]["target_balls"])
    for bid, b in enumerate(fr["balls"]):
        p = to_px(b["x"], b["y"])
        col = (POLLEN if b["kind"] == "POLLEN"
               else (NECTAR_R if b["kind"].endswith("red") else NECTAR_B))
        d.ellipse([p[0] - 3, p[1] - 3, p[0] + 3, p[1] + 3], fill=col)
        if bid in targets:
            d.ellipse([p[0] - 8, p[1] - 8, p[0] + 8, p[1] + 8],
                      outline=ACCENT, width=2)

    # --- 机器人 + 规划箭头
    for r in fr["robots"]:
        p = to_px(r["x"], r["y"])
        col = RED if r["alliance"] == "red" else BLUE
        rad = 0.23 * SCALE
        d.ellipse([p[0] - rad, p[1] - rad, p[0] + rad, p[1] + rad],
                  outline=col, width=3)
        d.text((p[0] - 5, p[1] - 7), r["key"], fill=TEXT, font=F_SMALL)
        d.text((p[0] - 5, p[1] + 5), str(r["carried"]), fill=col, font=F_SMALL)
        a = r["action"]
        if a is None:
            continue
        # 目标点（collect 用球的位置）
        tgt = a.target
        if a.kind == "collect" and a.ball is not None and a.ball < len(fr["balls"]):
            tgt = (fr["balls"][a.ball]["x"], fr["balls"][a.ball]["y"])
        if tgt is not None:
            q = to_px(tgt[0], tgt[1])
            colr = ACCENT if r["alliance"] == "blue" else (120, 120, 120)
            d.line([p, q], fill=colr, width=2)
            d.ellipse([q[0] - 4, q[1] - 4, q[0] + 4, q[1] + 4], outline=colr)

    # --- 右侧说明栏
    x0 = size + 14
    y = PAD
    th = fr["threat"]

    def line(txt, col=TEXT, font=F_BODY, gap=17):
        nonlocal y
        d.text((x0, y), txt, fill=col, font=font)
        y += gap

    line(f"对手：{opponent}（蓝方）", ACCENT, F_TITLE, 22)
    line("说明：本栏是**蓝方眼里**的红方局势 + 蓝方自己的计划", MUTED,
         F_SMALL, 16)
    line("图例：黄圈=它盯上的球  十字=站位  箭头=它的目标", MUTED, F_SMALL, 22)

    line("─ 局面识别（蓝方看红方）─", MUTED, F_SMALL, 20)
    total = th["cell_g"] + th["hands_g"]
    line(f"威胁等级 L{th['level']} / 3" +
         ("  ★手里就够翻" if th["level"] >= 3 else ""),
         ACCENT if th["level"] >= 2 else TEXT)
    line(f"格内已进 {th['cell_g']:.0f} g", TEXT)
    line(f"手里载荷 {th['hands_g']:.0f} g（合计 {total:.0f} g）", TEXT)
    line(f"还差 {th['grams_to_tip']:.0f} g ≈ {th['balls_to_tip']} 个花粉",
         ACCENT if th["grams_to_tip"] <= 50 else TEXT)
    line(f"最可能出手：{th['loaded_key'] or '—'}", TEXT)
    tbl = th["target_balls"][:3]
    line(f"它盯上的球：{tbl if tbl else '—'}", MUTED)
    line(f"它已占的站位：{th['stances_taken'] or '—'}", MUTED)

    y += 8
    line("─ 规划（蓝方自己）─", MUTED, F_SMALL, 20)
    for r in fr["robots"]:
        if r["alliance"] != "blue":
            continue
        idx = 0 if r["key"] == "C" else 1
        role = fr["roles"][idx] if idx < len(fr["roles"]) else "?"
        a = r["action"]
        desc = "—" if a is None else a.kind
        if a is not None and a.target is not None:
            desc += f" →({a.target[0]:+.2f},{a.target[1]:+.2f})"
        elif a is not None and a.ball is not None:
            desc += f" →球 #{a.ball}"
        line(f"{r['key']} [{role}] 载{r['carried']} {desc}", TEXT)

    y += 8
    line("─ 防守事件 ─", MUTED, F_SMALL, 20)
    evs = [e for e in fr["events"] if e["kind"] in ("block", "poach")][-4:]
    if not evs:
        line("（无）", MUTED, F_SMALL)
    for e in evs:
        line(f"{e['t']:5.1f}s {e['robot']} {e['detail'][:34]}", MUTED, F_SMALL)

    y += 10
    line(f"比分  红 {fr['scores'].get('red', 0)} : {fr['scores'].get('blue', 0)} 蓝",
         TEXT, F_BODY)
    return img


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="对手识别与规划可视化")
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--opponent", default="counter_blocker",
                    help="counter_blocker / counter_poacher / counter_mix / searcher …")
    ap.add_argument("--frames", type=int, default=6)
    ap.add_argument("--out", default="logs/opponent_viz.png")
    ap.add_argument("--cols", type=int, default=2)
    ap.add_argument("--open", dest="open", action="store_true", default=True,
                    help="跑完自动打开图片（默认开）")
    ap.add_argument("--no-open", dest="open", action="store_false",
                    help="跑完不自动打开")
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="只跑前 N 秒（0=整场）；测试用短场会快很多")
    args = ap.parse_args(argv)

    print(f"正在跑一场比赛（seed={args.seed}, 对手={args.opponent}）…",
          flush=True)
    print("  说明：要模拟整场 158 s，约需 40–60 秒，请稍等。", flush=True)
    frames = collect(args.seed, args.opponent, args.frames, 0.5,
                     args.seconds)
    if not frames:
        print("没有采到帧（比赛太短？）")
        return 1
    print(f"采到 {len(frames)} 帧：t = "
          + ", ".join(f"{f['t']:.1f}" for f in frames), flush=True)
    print("正在绘制分镜…", flush=True)

    imgs = [draw_frame(f, args.opponent) for f in frames]
    cols = max(1, args.cols)
    rows = (len(imgs) + cols - 1) // cols
    w, h = imgs[0].size
    sheet = Image.new("RGB", (cols * w, rows * h), BG)
    for i, im in enumerate(imgs):
        sheet.paste(im, ((i % cols) * w, (i // cols) * h))

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out)
    print(f"分镜写入 {out.resolve()}  ({sheet.size[0]}×{sheet.size[1]})",
          flush=True)

    # 2) 跑完自动打开图 —— 否则双击运行的人看不到任何结果
    if args.open:
        _open_image(out)
    return 0


def _open_image(path: Path) -> None:
    """用系统默认看图程序打开结果（Windows 用 startfile）。"""
    try:
        import os
        if hasattr(os, "startfile"):
            os.startfile(str(path))
        else:                                   # pragma: no cover
            import subprocess
            opener = "open" if sys.platform == "darwin" else "xdg-open"
            subprocess.Popen([opener, str(path)])
        print("已用系统看图程序打开。", flush=True)
    except Exception as exc:                    # 打开失败不该影响主流程
        print(f"（自动打开失败：{exc}；请手动打开上面的路径）", flush=True)


def _is_double_click() -> bool:
    """双击 .py 时 sys.argv 通常只有脚本名，且控制台是新建的。"""
    return len(sys.argv) <= 1


if __name__ == "__main__":
    code = main()
    if _is_double_click():
        try:
            input("\n按回车关闭窗口…")
        except (EOFError, RuntimeError):
            pass
    raise SystemExit(code)
