"""比赛风 HUD 文案与事件条。"""
from __future__ import annotations

from typing import List, Sequence

from .theme import KIND_CN, PHASE_CN


def format_event(ev) -> str:
    """ScoreEvent 或 dict → 一行中文。"""
    if hasattr(ev, "as_dict"):
        d = ev.as_dict()
    else:
        d = ev
    side = "红" if d.get("alliance") == "red" else "蓝"
    kind = KIND_CN.get(d.get("kind", ""), d.get("kind", "?"))
    pts = d.get("points", 0)
    t = d.get("t", 0.0)
    detail = d.get("detail") or ""
    tip = f" · {detail}" if detail and detail not in ("HIVE TIP", "left perimeter",
                                                      "in loading zone") else ""
    return f"t={t:5.1f}  {side}{kind} +{pts}{tip}"


def recent_events(events: Sequence, n: int = 6) -> List[str]:
    return [format_event(e) for e in list(events)[-n:]]


def phase_title(phase: str) -> str:
    return PHASE_CN.get(phase, phase)
