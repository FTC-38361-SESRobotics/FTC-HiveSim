"""策略可调参数（`PolicyParams`）。

P0 的目的：把 `ScriptedPolicy` 里散落的硬编码阈值收成一份可序列化的参数表，
这样「参数搜索 / 效用策略」才能在不改代码的前提下试不同配置。

**默认值必须与 v0.2.0 的硬编码值逐字相同** —— 改默认值等于改基线，
`tests/test_policy_params.py` 会锁住这一点。

字段单位：距离 m、时间 s、数量个。
"""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, fields
from pathlib import Path
from typing import Any, Dict, Tuple, Union

from . import rules

# 每个字段的允许范围（含端点），加载时校验
RANGES: Dict[str, Tuple[float, float]] = {
    "carry_limit": (1, rules.CONTROL_LIMIT),
    "farm_timeout_s": (5.0, 120.0),
    "force_attack_remaining_s": (0.0, 60.0),
    "park_remaining_s": (0.0, 60.0),
    "garden_remaining_s": (0.0, 60.0),
    "garden_max_total": (0, 8),
    "flower_reach_m": (0.30, 1.50),
}

_ROAM_LIMIT = rules.FIELD_HALF_M


@dataclass(frozen=True)
class PolicyParams:
    """`ScriptedPolicy` 的全部可调阈值。"""

    # 单台车携带上限（G407 规定 4）
    carry_limit: int = 4
    # farm 状态持续超过这么久、且有球 → 强制转进攻，避免饿死
    farm_timeout_s: float = 40.0
    # 剩余时间少于这么多秒且有球 → 强制进攻
    force_attack_remaining_s: float = 20.0
    # 最后这么多秒 → 回 LOADING ZONE 停车
    park_remaining_s: float = 10.0
    # 最后这么多秒 → 把多余 POLLEN 放自家 GARDEN
    garden_remaining_s: float = 12.0
    # 只有总携带数小于这个值才值得放花园（够翻转就去翻转）
    garden_max_total: int = 8
    # 距离花口多近算「这基花放过了」（一台车只放 1 个 NECTAR）
    flower_reach_m: float = 0.75
    # 没有可捡的球时两台车的游走点。**必须 180° 旋转对称**：
    # (−1.1, −1.2) → (1.1, +1.2)。
    #
    # 2026-12-02 更正：这里曾写成 (1.1, −1.2)（V1 时代蓝色 LOADING 还在东南的
    # 遗留值），当时实测「镜像后蓝方少 8 分」所以留着了 —— 但那个测量是在
    # nectar 落错格、站位未镜像等 bug 还没修的情况下做的，结论不可靠。
    # 全部几何修完后重测（64 场 seed 32–95）：默认不对称时红−蓝 +11.41
    # [+4.0,+18.9]（显著），改成镜像后 +3.58 [−2.6,+9.8]（跨 0），
    # 蓝方得分 +6.23。即这处不对称本身就解释了 ~8 分的红方优势。
    roam_red: Tuple[float, float] = (-1.1, -1.2)
    roam_blue: Tuple[float, float] = (1.1, 1.2)

    # ---------------------------------------------------------- 派生
    def __post_init__(self) -> None:
        # 允许 from_dict / JSON 传 list，统一归一化成 tuple，保证可比较
        for name in ("roam_red", "roam_blue"):
            value = getattr(self, name)
            object.__setattr__(self, name, (float(value[0]), float(value[1])))

    def roam_xy(self, alliance: str) -> Tuple[float, float]:
        return self.roam_blue if alliance == "blue" else self.roam_red

    def as_dict(self) -> dict:
        out = asdict(self)
        out["roam_red"] = list(self.roam_red)
        out["roam_blue"] = list(self.roam_blue)
        return out

    @classmethod
    def from_dict(cls, raw: Any, source: str = "") -> "PolicyParams":
        """从 dict 构建并校验；任何问题抛 ValueError（带字段路径）。"""
        if not isinstance(raw, dict):
            raise ValueError(f"{source or '<root>'}: 必须是对象（{{...}}）")
        known = {f.name for f in fields(cls)}
        issues = []
        for key in sorted(set(raw) - known):
            issues.append(f"{key}: 未知字段（允许：{', '.join(sorted(known))}）")

        kwargs: Dict[str, Any] = {}
        for key, value in raw.items():
            if key not in known:
                continue
            if key in ("roam_red", "roam_blue"):
                pair = _as_pair(value, key, issues)
                if pair is not None:
                    kwargs[key] = pair
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                issues.append(f"{key}: 必须是数字，实际 {value!r}")
                continue
            lo, hi = RANGES[key]
            if not (lo <= float(value) <= hi):
                issues.append(f"{key}: {value} 超出 [{lo:g}, {hi:g}]")
                continue
            kwargs[key] = int(value) if key in ("carry_limit",
                                                "garden_max_total") else float(value)

        if issues:
            raise ValueError(f"{source}: " + "；".join(issues))
        return cls(**kwargs)

    @classmethod
    def load(cls, path: Union[str, Path]) -> "PolicyParams":
        p = Path(path)
        text = p.read_text(encoding="utf-8")
        if p.suffix.lower() in (".yaml", ".yml"):
            import yaml
            raw = yaml.safe_load(text)
        else:
            raw = json.loads(text)
        return cls.from_dict(raw, source=str(p))

    def save(self, path: Union[str, Path]) -> None:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(self.as_dict(), ensure_ascii=False, indent=2),
                     encoding="utf-8")


def _as_pair(value: Any, key: str, issues: list):
    if (isinstance(value, (list, tuple)) and len(value) == 2
            and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                    for v in value)):
        x, y = float(value[0]), float(value[1])
        if abs(x) > _ROAM_LIMIT or abs(y) > _ROAM_LIMIT:
            issues.append(f"{key}: 超出场地范围 ±{_ROAM_LIMIT:g} m")
            return None
        return (x, y)
    issues.append(f"{key}: 必须是 [x, y] 两个数字")
    return None
