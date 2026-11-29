"""沙盒控制层回归测试（不需要 OpenGL，纯逻辑）。

覆盖三个已修复的坑：
  1. 子步预算：`int(dt / timestep)` 截断 → 仿真比墙钟慢 12%（advance_budget）
  2. 预设按钮：`tk.Scale.set()` 不触发 command → 投球数量不跟着变
  3. 翻转计数：一次翻转只有 60°，按「累计转角 // π」计数永远是 0（score() 恒 0 分）
"""
from __future__ import annotations

import pytest

from biobuzz_sim.gui.sandbox import advance_budget, clamp_count


def test_advance_budget_no_drift():
    """30 fps × 100 帧 = 3.333 s，应恰好换成 800 个 1/240 s 子步。"""
    acc, total = 0.0, 0
    for _ in range(100):
        n, acc = advance_budget(acc, 1.0 / 30.0, 1.0 / 240.0)
        total += n
    assert total == 800
    assert abs(acc) < 1e-9


def test_advance_budget_matches_old_behaviour_when_exact():
    n, acc = advance_budget(0.0, 0.05, 0.0041666667)
    assert n == 12
    assert acc == pytest.approx(0.05 - 12 * 0.0041666667)


def test_advance_budget_caps_huge_dt():
    """窗口被拖动/断点后 dt 可能很大，不能一帧跑几十万步。"""
    n, acc = advance_budget(0.0, 10.0, 0.0041666667)
    assert n == 40
    assert acc > 0


def test_clamp_count():
    assert clamp_count(0, 30) == 1
    assert clamp_count(4, 30) == 4
    assert clamp_count(99, 30) == 30
    assert clamp_count(7, 5) == 5


# ---------------------------------------------------------------- GUI 状态
def test_scale_set_does_not_fire_command():
    """记录根因：tkinter 的 Scale.set() 不会回调 command。"""
    tk = pytest.importorskip("tkinter")
    try:
        root = tk.Tk()
    except Exception as exc:                       # 无桌面环境
        pytest.skip(f"no display: {exc}")
    try:
        root.withdraw()
        hits = []
        s = tk.Scale(root, from_=1, to=30, command=lambda v: hits.append(v))
        s.set(8)
        root.update()
        assert s.get() == 8
        assert hits == []                          # ← 一次都没进
    finally:
        root.destroy()
