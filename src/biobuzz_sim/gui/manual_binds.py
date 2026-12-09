"""人机对战键位：HiveSim MANUAL · 麦轮全向。

布局参考 turtle-sim MANUAL V1，语义按麦轮：WASD 平移、Q/E 转向。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Set


HELP_ROWS = (
    ("W / S", "前进 / 后退（主驾）"),
    ("A / D", "左移 / 右移（主驾）"),
    ("Q / E", "左转 / 右转（主驾）"),
    ("I / K", "前进 / 后退（副驾·红B）"),
    ("J / L", "左移 / 右移（副驾·红B）"),
    ("U / O", "左转 / 右转（副驾·红B）"),
    ("SHIFT / J", "进球（主驾；双车时建议用 SHIFT）"),
    ("K / CTRL", "吐球（主驾）"),
    ("SPACE / X", "就地投篮（主驾）"),
    ("L / Y", "就地放花（主驾）"),
    ("B", "自动炮台（锁 HIVE + 飞轮）"),
    ("N / M", "炮台微调偏航"),
    ("G", "AIM MAP 站位/扇区"),
    ("F", "跟随主驾"),
    ("C", "切换相机"),
    ("滚轮 / 0", "缩放 / 复位"),
    ("ESC / P", "暂停"),
    ("Z", "隐藏面板"),
    ("R", "重开"),
    ("` / H", "键位说明"),
)


@dataclass
class ManualIntent:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    intake: bool = False
    outtake_edge: bool = False
    shoot_edge: bool = False
    force_edge: bool = False
    flower_edge: bool = False
    lock_edge: bool = False
    aim_nudge: float = 0.0          # -1 / 0 / +1
    drive_focus_edge: bool = False
    camera_edge: bool = False
    map_edge: bool = False
    details_edge: bool = False
    pause_edge: bool = False
    hide_ui_edge: bool = False
    reset_edge: bool = False
    spawn_edge: bool = False
    help_edge: bool = False
    precision: bool = False


@dataclass
class ManualBinder:
    """按住集合 + 边沿；每帧 poll() 得到 ManualIntent。"""

    keys: Set[str] = field(default_factory=set)
    edges: Set[str] = field(default_factory=set)
    max_vx: float = 1.15
    max_vy: float = 1.15
    max_wz: float = 2.0

    def press(self, code: str) -> None:
        c = code.lower()
        if c not in self.keys:
            self.edges.add(c)
        self.keys.add(c)

    def release(self, code: str) -> None:
        self.keys.discard(code.lower())

    def blur(self) -> None:
        self.keys.clear()
        self.edges.clear()

    def _down(self, *codes: str) -> bool:
        return any(c in self.keys for c in codes)

    def _edge(self, *codes: str) -> bool:
        return any(c in self.edges for c in codes)

    def poll(self, scheme: str = "primary") -> ManualIntent:
        """scheme=primary → WASD/QE；secondary → IJKL/UO（红双车副驾）。"""
        if scheme == "secondary":
            fwd = ((1.0 if self._down("i") else 0.0)
                   + (-1.0 if self._down("k") else 0.0))
            strafe = ((1.0 if self._down("j") else 0.0)
                      + (-1.0 if self._down("l") else 0.0))
            turn = ((1.0 if self._down("u") else 0.0)
                    + (-1.0 if self._down("o") else 0.0))
        else:
            fwd = ((1.0 if self._down("w") else 0.0)
                   + (-1.0 if self._down("s") else 0.0))
            # 麦轮：A 左移(+vy)、D 右移(-vy)；Q/E 转向
            strafe = ((1.0 if self._down("a") else 0.0)
                      + (-1.0 if self._down("d") else 0.0))
            turn = ((1.0 if self._down("q") else 0.0)
                    + (-1.0 if self._down("e") else 0.0))
        scale = 0.45 if self._down("alt_l", "alt") else 1.0
        mag = math.hypot(fwd, strafe)
        if mag > 1.0:
            fwd /= mag
            strafe /= mag
        # 动作键主要挂在主驾；副驾只开车
        intent = ManualIntent(
            vx=fwd * self.max_vx * scale,
            vy=strafe * self.max_vy * scale,
            wz=turn * self.max_wz * scale,
            intake=(scheme == "primary"
                    and self._down("shift_l", "shift", "j")),
            outtake_edge=(scheme == "primary"
                          and self._edge("k", "control_l", "control")),
            shoot_edge=scheme == "primary" and self._edge("space"),
            force_edge=scheme == "primary" and self._edge("x"),
            flower_edge=(scheme == "primary"
                         and self._edge("l", "y")),
            lock_edge=scheme == "primary" and self._edge("b"),
            aim_nudge=((1.0 if self._down("n") else 0.0)
                       + (-1.0 if self._down("m") else 0.0)),
            drive_focus_edge=self._edge("f"),
            camera_edge=self._edge("c"),
            map_edge=self._edge("g"),
            details_edge=self._edge("tab"),
            pause_edge=self._edge("escape", "p"),
            hide_ui_edge=self._edge("z"),
            reset_edge=self._edge("r"),
            spawn_edge=self._edge("t"),
            help_edge=self._edge("grave", "backquote", "`", "h", "slash", "?"),
            precision=self._down("alt_l", "alt"),
        )
        if scheme == "primary":
            self.edges.clear()
        return intent


def tk_key_to_code(event) -> str:
    """Tk KeyPress/Release → 稳定短码。"""
    keysym = (event.keysym or "").lower()
    char = event.char or ""
    mapping = {
        "space": "space",
        "shift_l": "shift_l", "shift_r": "shift", "shift": "shift",
        "control_l": "control_l", "control_r": "control", "control": "control",
        "alt_l": "alt_l", "alt_r": "alt", "alt": "alt",
        "escape": "escape", "tab": "tab",
        "grave": "grave", "quotedbl": "grave",
        "plus": "plus", "equal": "equal", "minus": "minus",
        "left": "left", "right": "right", "up": "up", "down": "down",
    }
    if keysym in mapping:
        return mapping[keysym]
    if keysym in ("w", "a", "s", "d", "q", "e", "j", "k", "x", "l", "y",
                  "b", "n", "m", "f", "c", "g", "z", "r", "t", "h", "p",
                  "i", "u", "o", "semicolon", "apostrophe",
                  "0", "1", "2", "3", "4", "5", "6", "7", "8", "9"):
        return keysym
    if char == "`":
        return "grave"
    if char == ";":
        return "semicolon"
    if char == "'":
        return "apostrophe"
    if char and char.isalpha():
        return char.lower()
    return keysym or char
