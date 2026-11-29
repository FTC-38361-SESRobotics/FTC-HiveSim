"""一场 BIOBUZZ 比赛的时钟 / 阶段 / 计分。

手册 §10 的节奏：AUTO 30 s → TRANSITION 8 s → TELEOP 120 s。
沙盒原来只有一个物理世界，没有「比赛」的概念——投多少球都算自由实验。
这里补上比赛状态机，让沙盒能真正跑一场：

    clock = MatchClock.from_config(cfg.match)
    clock.start()
    while clock.running:
        clock.tick(dt)          # 跨阶段时返回事件，可以打日志
        world.step(dt)

计分只算 HIVE 翻转（§9.6：每次翻转 20 分），球停在格子里不给分——
这与手册一致：球要「LAUNCHED into the upwards-facing CELL」并把 HIVE 翻过去。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Tuple

# 阶段顺序与中文名（界面直接用）
PHASE_LABELS: Dict[str, str] = {
    "idle": "待开始",
    "auto": "自动",
    "transition": "换场",
    "teleop": "手动",
    "done": "结束",
}

TIP_POINTS = 20          # 手册 §9.6：每次翻转 20 分


@dataclass
class MatchClock:
    """比赛时钟。时间只在 `running=True` 时推进，阶段由累计时间推出。"""

    auto_s: float = 30.0
    transition_s: float = 8.0
    teleop_s: float = 120.0
    elapsed: float = 0.0
    running: bool = False
    events: List[dict] = field(default_factory=list)

    # ---------------------------------------------------------------- 构造
    @classmethod
    def from_config(cls, m) -> "MatchClock":
        """从 `PhysicsConfig.match` 建时钟。"""
        return cls(auto_s=float(m.auto_s), transition_s=float(m.transition_s),
                   teleop_s=float(m.teleop_s))

    # ---------------------------------------------------------------- 查询
    @property
    def total_s(self) -> float:
        return self.auto_s + self.transition_s + self.teleop_s

    @property
    def phase(self) -> str:
        if not self.running and self.elapsed <= 0.0:
            return "idle"
        t = self.elapsed
        if t < self.auto_s:
            return "auto"
        if t < self.auto_s + self.transition_s:
            return "transition"
        if t < self.total_s:
            return "teleop"
        return "done"

    @property
    def phase_start(self) -> float:
        p = self.phase
        if p == "auto":
            return 0.0
        if p == "transition":
            return self.auto_s
        if p == "teleop":
            return self.auto_s + self.transition_s
        return self.total_s

    @property
    def phase_elapsed(self) -> float:
        return max(0.0, min(self.elapsed, self.total_s) - self.phase_start)

    @property
    def phase_remaining(self) -> float:
        p = self.phase
        if p in ("auto", "transition", "teleop"):
            length = {"auto": self.auto_s, "transition": self.transition_s,
                      "teleop": self.teleop_s}[p]
            return max(0.0, length - self.phase_elapsed)
        return 0.0

    @property
    def label(self) -> str:
        return PHASE_LABELS.get(self.phase, self.phase)

    # ---------------------------------------------------------------- 控制
    def start(self) -> None:
        if self.phase == "done":
            self.reset()
        self.running = True

    def pause(self) -> None:
        self.running = False

    def reset(self) -> None:
        self.elapsed = 0.0
        self.running = False
        self.events.clear()

    def tick(self, dt: float) -> List[Tuple[str, str]]:
        """推进 dt 秒，返回本次跨过的阶段：[(旧阶段, 新阶段), ...]。"""
        if not self.running or dt <= 0.0:
            return []
        before = self.phase
        self.elapsed = min(self.total_s, self.elapsed + float(dt))
        after = self.phase
        if after == before:
            return []
        if after == "done":
            self.running = False
        return [(before, after)]

    # ---------------------------------------------------------------- 记录
    def log(self, kind: str, **detail) -> None:
        self.events.append({"t": round(self.elapsed, 2), "phase": self.phase,
                            "kind": kind, **detail})

    def events_of(self, kind: str) -> List[dict]:
        return [e for e in self.events if e["kind"] == kind]

    # ---------------------------------------------------------------- 计分
    @staticmethod
    def score(tips: Dict[str, int]) -> Dict[str, int]:
        """把翻转次数换成比分（红/蓝各 20 分/次）。"""
        return {a: int(tips.get(a, 0)) * TIP_POINTS for a in ("red", "blue")}
