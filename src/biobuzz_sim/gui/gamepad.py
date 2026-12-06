"""可选 XInput 手柄读取（无依赖；读不到就当没有）。"""
from __future__ import annotations

import ctypes
import sys
from typing import Optional, Tuple

_xinput = None
if sys.platform == "win32":
    import ctypes.wintypes as wt

    class _XINPUT_GAMEPAD(ctypes.Structure):
        _fields_ = [
            ("wButtons", wt.WORD),
            ("bLeftTrigger", wt.BYTE),
            ("bRightTrigger", wt.BYTE),
            ("sThumbLX", wt.SHORT),
            ("sThumbLY", wt.SHORT),
            ("sThumbRX", wt.SHORT),
            ("sThumbRY", wt.SHORT),
        ]

    class _XINPUT_STATE(ctypes.Structure):
        _fields_ = [("dwPacketNumber", wt.DWORD), ("Gamepad", _XINPUT_GAMEPAD)]

    for _name in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
        try:
            _xinput = ctypes.WinDLL(_name)
            break
        except (OSError, AttributeError):
            continue


def _axis(v: int, dead: float = 0.18) -> float:
    n = max(-1.0, min(1.0, float(v) / 32767.0))
    return 0.0 if abs(n) < dead else n


def read_axes(index: int = 0) -> Optional[Tuple[float, float, float]]:
    """返回 (lx, ly, rx)：左摇杆 XY、右摇杆 X。失败或未接返回 None。

    约定：ly>0 前进，lx>0 右转意向（与键盘 A/D 一致用 rx/lx 转），
    实际组合由调用方决定。
    """
    if _xinput is None:
        return None
    state = _XINPUT_STATE()
    if int(_xinput.XInputGetState(index, ctypes.byref(state))) != 0:
        return None
    g = state.Gamepad
    return (_axis(g.sThumbLX), _axis(g.sThumbLY), _axis(g.sThumbRX))
