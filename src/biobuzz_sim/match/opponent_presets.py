"""参数化对手预设：不写新类，用现有的 `BehaviorParams` 造出不同风格。

为什么要这一层（2026-12-03 结论）：
  · 已有的 `CounterPolicy` / `UtilityOpponent`（716 行）全靠"角色分配"加工，
    但底层引擎不变 —— 三次实测净值全部不显著。
  · 更根本的是：**对手的复杂度不该超过被评估策略的复杂度**。
    我方策略 238 行规则，配 700 行对手框架，是把复杂度花在设想敌人上。

所以这里只做最便宜的一件事：**一张表 + 一个函数**。
风格差异全部来自已经存在的 `BehaviorParams` 字段，零新概念。

用法：

    from biobuzz_sim.match.opponents import make_preset_opponent
    blue = make_preset_opponent("aggressive", "blue", rng)

    # 或者拿到全部名字（GUI 下拉、CLI 补全）
    for name in preset_names():
        ...
"""
from __future__ import annotations

from typing import TYPE_CHECKING, Dict, Optional, Tuple

if TYPE_CHECKING:
    from .params import PolicyParams

# 名字 → (说明, BehaviorParams 的字段)
# 只列**已经实现并有测试**的字段，不发明新概念。
PRESETS: Dict[str, Tuple[str, dict]] = {
    "baseline": (
        "规则策略（= 我方默认行为，镜像自己）",
        {},
    ),
    "aggressive": (
        "更早进入进攻：手上有一点球就往站位跑",
        {"shoot_mode": "window"},
    ),
    "feeder": (
        "一台专职攒球、一台专职投篮",
        {"role0": "feeder", "role1": "finisher"},
    ),
    "greedy": (
        "优先抢对手附近的球（断粮打法）",
        {"pick_mode": "enemy_first"},
    ),
    "searcher": (
        "没球可认领时主动贴近最近的球，而不是回游走点",
        {"search_when_idle": True},
    ),
}

DEFAULT_PRESET = "baseline"


def preset_names() -> Tuple[str, ...]:
    return tuple(PRESETS)


def preset_behavior(name: str) -> dict:
    """取某个预设的 BehaviorParams 字段；未知名字直接报错。"""
    item = PRESETS.get(name)
    if item is None:
        raise KeyError(f"未知对手预设 {name!r}（允许：{', '.join(preset_names())}）")
    return dict(item[1])


def preset_description(name: str) -> str:
    item = PRESETS.get(name)
    if item is None:
        raise KeyError(f"未知对手预设 {name!r}")
    return item[0]


def make_preset_opponent(name: str, alliance: str, rng,
                         params: Optional["PolicyParams"] = None):
    """造一个预设对手：就是 `ScriptedPolicy` + 不同的 `BehaviorParams`。"""
    from .behavior import BehaviorParams
    from .policies import ScriptedPolicy

    beh = BehaviorParams.from_dict(preset_behavior(name))
    return ScriptedPolicy(alliance, rng, params=params, behavior=beh)


# 让 make_opponent 也能识别预设名（避免两套入口）
def is_preset(name: str) -> bool:
    return name in PRESETS
