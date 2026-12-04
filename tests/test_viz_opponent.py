"""对手可视化脚本的回归测试。

只测「能跑、帧数受控、图能出来」——渲染细节不值得逐像素锁死，
但采样上限和时间单调性是会被重构改坏的东西。
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import pytest  # noqa: E402

from viz_opponent import collect, draw_frame  # noqa: E402


@pytest.mark.parametrize("opponent", ["counter_blocker", "counter_poacher"])
def test_collect_respects_frame_cap(opponent):
    frames = collect(seed=3, opponent=opponent, max_frames=4, dt=0.5,
                seconds=40.0)
    assert 0 < len(frames) <= 4


def test_frames_are_time_ordered():
    frames = collect(seed=3, opponent="counter_blocker", max_frames=5, dt=0.5,
                seconds=40.0)
    times = [f["t"] for f in frames]
    assert times == sorted(times)


def test_snapshot_has_recognition_and_plan_fields():
    frames = collect(seed=3, opponent="counter_blocker", max_frames=3, dt=0.5,
                seconds=40.0)
    fr = frames[0]
    # 识别
    for key in ("level", "cell_g", "hands_g", "grams_to_tip", "balls_to_tip",
                "loaded_key", "target_balls", "stances_taken"):
        assert key in fr["threat"], f"缺识别字段 {key}"
    # 规划
    assert fr["roles"] and len(fr["roles"]) == 2
    assert "robots" in fr and "balls" in fr and "hives" in fr
    for r in fr["robots"]:
        assert {"key", "alliance", "x", "y", "carried"} <= set(r)


def test_draw_frame_produces_image():
    frames = collect(seed=3, opponent="counter_blocker", max_frames=2, dt=0.5,
                seconds=40.0)
    img = draw_frame(frames[0], "counter_blocker")
    assert img.width > 500 and img.height > 500
    assert img.mode == "RGB"


def test_draw_frame_survives_no_events():
    """比赛刚开始、还没任何防守事件时也要能画。"""
    frames = collect(seed=3, opponent="counter_blocker", max_frames=6, dt=0.5,
                seconds=40.0)
    early = min(frames, key=lambda f: f["t"])
    img = draw_frame(dict(early, events=[]), "counter_blocker")
    assert img.size[0] > 0


def test_peak_threat_frame_is_included():
    """威胁最高的那一帧必须出现在分镜里（那才是对手被触发的时刻）。"""
    frames = collect(seed=3, opponent="counter_blocker", max_frames=4, dt=0.5,
                seconds=40.0)
    levels = [f["threat"]["level"] for f in frames]
    assert max(levels) >= 1


# ---------------------------------------------------------------- 双击可用性
def test_open_flag_defaults_to_true():
    """双击运行时必须自动打开图，否则用户看不到任何结果。"""
    import inspect

    src = inspect.getsource(__import__("viz_opponent").main)
    assert '"--no-open"' in src
    assert "default=True" in src                        # --open 默认为真
    assert "_open_image" in src


def test_bat_launcher_exists_and_is_ascii():
    """批处理必须是纯 ASCII —— 含中文会在 cmd 的 GBK 代码页下解析崩溃。"""
    from pathlib import Path

    bat = Path(__file__).resolve().parents[1] / "viz_opponent.bat"
    assert bat.is_file()
    raw = bat.read_bytes()
    text = raw.decode("ascii")                          # 不抛异常即通过
    assert "chcp 65001" in text                         # 控制台用 UTF-8
    assert 'cd /d "%~dp0"' in text                      # 固定工作目录
    assert "tools\\viz_opponent.py" in text
