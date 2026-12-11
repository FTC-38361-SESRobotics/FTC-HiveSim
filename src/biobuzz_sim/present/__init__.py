"""独立 OpenGL 呈现：MuJoCo 只算物理，大屏不走 Renderer。"""
from __future__ import annotations

from biobuzz_sim.present.gl_window import (
    PresentWindow, default_present_size, try_open_present,
)

__all__ = ["PresentWindow", "default_present_size", "try_open_present"]
