"""人机接管座位：红 A / 蓝 C / 红 A+B。"""
from __future__ import annotations

from typing import Dict, Optional, Sequence, Tuple

# mode → (玩家车 keys, 默认主驾, 标签)
SEAT_MODES: Dict[str, Tuple[Tuple[str, ...], str, str]] = {
    "red_a": (("A",), "A", "人机·红A"),
    "blue_c": (("C",), "C", "人机·蓝C"),
    "red_ab": (("A", "B"), "A", "人机·红双车"),
}

SEAT_ORDER = ("red_a", "blue_c", "red_ab")


def resolve_seat(mode: str) -> Tuple[Tuple[str, ...], str, str]:
    return SEAT_MODES.get(mode, SEAT_MODES["red_a"])


def alliance_of_key(key: str) -> str:
    return "red" if key in ("A", "B") else "blue"


def human_alliance_for(keys: Sequence[str]) -> Optional[str]:
    if not keys:
        return None
    return alliance_of_key(keys[0])
