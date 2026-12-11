"""机器人动作（策略输出）。"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

# idle: 停住；collect: 追球 + 吸球；goto: 去某点；
# shoot: 去站位、对准、发射；hold: 去站位等待（不发射，等队友装满）
# flower: 去花口上方放球；garden: 去本联盟 GARDEN 放球；park: 去 LOADING ZONE 停车
# drive: 机体系速度指令（玩家真开车；vx 前进、vy 侧移预留、wz 偏航）
KINDS = ("idle", "collect", "goto", "shoot", "hold", "flower", "garden", "park",
         "drive")


@dataclass(frozen=True)
class Action:
    kind: str = "idle"
    ball: Optional[int] = None
    target: Optional[Tuple[float, float]] = None
    hive: Optional[str] = None
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    # AUTO：直线开到点 / 原地做事。禁止 A*、侧移、倒车和中途改目标。
    direct: bool = False

    def __post_init__(self):
        if self.kind not in KINDS:
            raise ValueError(f"未知动作 {self.kind!r}（允许：{KINDS}）")
