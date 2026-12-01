"""AUTO 程序的数据结构（JSON/YAML 例程，schema `biobuzz.auto/1`）。

设计原则：
  · 声明式 —— 只有「动作 + 结束条件 + 超时」，没有代码；
  · 可校验 —— 所有字段在加载期校验，未知字段直接报错；
  · 可回放 —— 同一文件 + 同一 seed 得到同一结果。

单位：长度 m（场地中心原点），时间 s。
"""
from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

SCHEMA_ID = "biobuzz.auto/1"

# 每个动作允许的参数；未知参数一律报错（不做静默忽略）
ACTIONS: Dict[str, Tuple[Tuple[str, ...], Tuple[str, ...]]] = {
    # do: (必填参数, 可选参数)
    "drive_to": (("x", "y"), ()),
    "collect": ((), ("kind",)),
    "shoot_hive": ((), ()),
    "park": ((), ()),
    "wait": (("seconds",), ()),
    "stop": ((), ()),
}

COLLECT_KINDS = ("any", "pollen", "nectar", "own_nectar")

# 动作没写 until 时的默认结束条件
DEFAULT_UNTIL = {
    "drive_to": "arrived",
    "collect": "never",
    "shoot_hive": "carried==0",
    "park": "arrived",
    "wait": "elapsed>=0",
    "stop": "never",
}

# 动作没写 timeout 时的默认值（秒）
DEFAULT_TIMEOUT = {
    "drive_to": 4.0,
    "collect": 5.0,
    "shoot_hive": 6.0,
    "park": 5.0,
    "wait": 5.0,
    "stop": 1.0,
}

MAX_STEPS = 100
TIMEOUT_MIN, TIMEOUT_MAX = 0.1, 30.0
STEP_SECONDS_MAX = 30.0
ARRIVE_TOL_M = 0.25
MAX_CLAIM_RADIUS_M = 2.6      # 场地对角线 5.06 m 的一半；超出不认领

UNTIL_KINDS = ("arrived", "carried_ge", "carried_eq", "elapsed_ge", "never")


@dataclass(frozen=True)
class Until:
    """一步的结束条件。"""

    kind: str
    value: float = 0.0

    def as_text(self) -> str:
        if self.kind == "carried_ge":
            return f"carried>={self.value:g}"
        if self.kind == "carried_eq":
            return f"carried=={self.value:g}"
        if self.kind == "elapsed_ge":
            return f"elapsed>={self.value:g}"
        return self.kind


@dataclass(frozen=True)
class AutoStep:
    do: str
    until: Until
    timeout: float
    x: Optional[float] = None
    y: Optional[float] = None
    kind: str = "any"
    seconds: float = 0.0
    note: str = ""

    @property
    def target(self) -> Optional[Tuple[float, float]]:
        if self.x is None or self.y is None:
            return None
        return (self.x, self.y)

    def describe(self) -> str:
        bits = [self.do]
        if self.target is not None:
            bits.append(f"({self.x:.2f}, {self.y:.2f})")
        if self.do == "collect":
            bits.append(f"kind={self.kind}")
        if self.do == "wait":
            bits.append(f"{self.seconds:g}s")
        bits.append(f"until={self.until.as_text()}")
        bits.append(f"timeout={self.timeout:g}s")
        return " ".join(bits)

    def as_dict(self) -> dict:
        out: dict = {"do": self.do, "until": self.until.as_text(),
                     "timeout": self.timeout}
        if self.x is not None:
            out["x"] = self.x
        if self.y is not None:
            out["y"] = self.y
        if self.do == "collect":
            out["kind"] = self.kind
        if self.do == "wait":
            out["seconds"] = self.seconds
        if self.note:
            out["note"] = self.note
        return out


@dataclass(frozen=True)
class AutoRobot:
    key: str
    steps: Tuple[AutoStep, ...]
    index: Optional[int] = None

    def as_dict(self) -> dict:
        out: dict = {"steps": [s.as_dict() for s in self.steps]}
        if self.index is not None:
            out["index"] = self.index
        return out


@dataclass(frozen=True)
class AutoProgram:
    schema: str
    name: str
    alliance: str
    robots: Dict[str, AutoRobot]
    on_timeout: str = "next"          # next | fail
    description: str = ""
    source: str = ""
    fingerprint: str = ""

    # ---------------------------------------------------------- 查询
    @property
    def my_keys(self) -> Tuple[str, ...]:
        return ("A", "B") if self.alliance == "red" else ("C", "D")

    def robot(self, key: str) -> Optional[AutoRobot]:
        return self.robots.get(key)

    def total_steps(self) -> int:
        return sum(len(r.steps) for r in self.robots.values())

    def as_dict(self) -> dict:
        return {
            "schema": self.schema,
            "name": self.name,
            "alliance": self.alliance,
            "on_timeout": self.on_timeout,
            "description": self.description,
            "source": self.source,
            "fingerprint": self.fingerprint,
            "robots": {k: r.as_dict() for k, r in self.robots.items()},
        }


def canonical_json(obj) -> str:
    return json.dumps(obj, ensure_ascii=False, sort_keys=True,
                      separators=(",", ":"))


def fingerprint_of(obj) -> str:
    return hashlib.sha256(canonical_json(obj).encode("utf-8")).hexdigest()[:16]
