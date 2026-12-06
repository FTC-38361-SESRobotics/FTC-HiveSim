"""共享相机与 MatchView 墙钟节奏（无 Tk）。"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from biobuzz_sim.gui.camera import (  # noqa: E402
    CAMERAS, FOLLOW_KEYS, OrbitCam, PRESET_ORDER, copy_preset,
)
from biobuzz_sim.gui.hud import format_event, phase_title  # noqa: E402
from biobuzz_sim.gui.match_view import MatchView  # noqa: E402


def test_presets_cover_keys():
    assert len(PRESET_ORDER) >= 7
    for name in PRESET_ORDER:
        assert name in CAMERAS
        p = copy_preset(name)
        assert "dist" in p and "look" in p


def test_orbit_follow_keys():
    cam = OrbitCam("follow_B")
    assert cam.follow_key == "B"
    cam.apply_preset("topdown")
    assert cam.follow_key is None
    cam.orbit(10, -5)
    cam.zoom(0.9)
    assert cam.dist > 0


def test_hud_helpers():
    assert "自动" in phase_title("AUTO")
    line = format_event({"t": 1.2, "alliance": "red", "kind": "tip",
                         "points": 20, "detail": "HIVE TIP"})
    assert "红" in line and "20" in line


def test_match_view_tick_realtime():
    import pytest
    from biobuzz_sim.gui.camera import letterbox_image
    try:
        v = MatchView(seed=0, width=320, height=240)
    except Exception as exc:  # noqa: BLE001
        pytest.skip(f"需要可用的 OpenGL：{exc}")
    try:
        assert (v.W, v.H) == (320, 240)
        v.set_camera("follow_A")
        assert v.camera_mode == "follow_A"
        n = v.tick_realtime(max_catchup=5)
        assert n >= 1
        v.paused = True
        assert v.tick_realtime() == 0
        img = v.render()
        assert img.ndim == 3
        pil, ox, oy = letterbox_image(img, 640, 200)
        # 宽画布：高度受限，左右应有黑边偏移
        assert pil.size[1] <= 200
        assert ox >= 0 and oy >= 0
        # resize 不得改渲染缓冲尺寸
        v.resize(800, 600)
        assert (v.W, v.H) == (320, 240)
    finally:
        v.close()
