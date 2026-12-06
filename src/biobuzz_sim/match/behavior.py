"""行为层参数（`BehaviorParams`）：把写死的「规则选择」变成可搜的维度。

和 `PolicyParams` 的区别：
  · `PolicyParams` 是**阈值**（多少秒、多少米）—— 改它只是微调时机；
  · `BehaviorParams` 是**行为结构**（谁负责什么、什么时候出手、先捡哪颗）——
    改它改变的是策略在做什么。

2026-12-02 的教训：调 6 个阈值三轮全部过拟合（留出 −10.9），而修一个
「站位顺序」bug 就值 10 分。大效应在行为层，所以搜索要往这里来。

默认值必须**逐字等于** v0.2.0/v0.3.x 现有行为，否则基线就不再可比。
`tests/test_behavior_params.py` 锁死这一点。
"""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, fields
from pathlib import Path
from typing import Any, Dict, Tuple

# 角色
ROLE_ANY = "any"              # 两台车都能攒球，谁满了谁去射（= 现状）
ROLE_FEEDER = "feeder"        # 专职攒球，满了也不射，交给 finisher
ROLE_FINISHER = "finisher"    # 不捡球，只在站位等队友装满后出手

ROLES = (ROLE_ANY, ROLE_FEEDER, ROLE_FINISHER)

# 出手时机
SHOOT_WHEN_ANY = "any"        # 手里有球、进入进攻模式就射（= 现状）
SHOOT_WHEN_PAIR = "pair"      # 两台车合计够 8 个才射，否则先攒
SHOOT_WHEN_WINDOW = "window"  # 只在「能凑成一次翻转」的时间窗内射

SHOOT_MODES = (SHOOT_WHEN_ANY, SHOOT_WHEN_PAIR, SHOOT_WHEN_WINDOW)

# 捡球优先级
PICK_NEAREST = "nearest"      # 最近的（= 现状）
PICK_ENEMY_FIRST = "enemy_first"   # 先抢对手附近的球（断粮）
PICK_HIVE_SIDE = "hive_side"       # 先捡靠近本方 HIVE 一侧的球（少跑路）

PICK_MODES = (PICK_NEAREST, PICK_ENEMY_FIRST, PICK_HIVE_SIDE)


@dataclass(frozen=True)
class BehaviorParams:
    """策略的**行为结构**：默认值 = 现有 ScriptedPolicy 的真实行为。"""

    # 两台车的角色分配（对应 my_keys 的顺序：A/B 或 C/D）
    role0: str = ROLE_ANY
    role1: str = ROLE_ANY
    # 出手时机
    shoot_mode: str = SHOOT_WHEN_ANY
    # 捡球优先级
    pick_mode: str = PICK_NEAREST
    # 末段是否允许「先放花再考虑翻 HIVE」
    flower_before_tip: bool = False
    # 进攻时是否等两台车都到位（现状：各自到位各自射）
    wait_for_partner: bool = False
    # H3（2026-12-03）：没有可认领的球时，改为朝最近的球开过去（而不是回游走点）。
    # 失败模式诊断显示空等占 17.5%，且 100% 的采样场上都有球可捡。
    search_when_idle: bool = False

    @property
    def roles(self) -> Tuple[str, str]:
        return (self.role0, self.role1)

    def as_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, raw: Any, source: str = "") -> "BehaviorParams":
        if not isinstance(raw, dict):
            raise ValueError(f"{source or '<root>'}: 必须是对象（{{...}}）")
        known = {f.name for f in fields(cls)}
        issues = []
        for key in sorted(set(raw) - known):
            issues.append(f"{key}: 未知字段")

        checks = {
            "role0": ROLES, "role1": ROLES,
            "shoot_mode": SHOOT_MODES, "pick_mode": PICK_MODES,
        }
        kwargs: Dict[str, Any] = {}
        for key, value in raw.items():
            if key not in known:
                continue
            if key in checks:
                if value not in checks[key]:
                    issues.append(f"{key}: {value!r} 不在 {checks[key]}")
                else:
                    kwargs[key] = value
            else:
                if not isinstance(value, bool):
                    issues.append(f"{key}: 必须是 true/false")
                else:
                    kwargs[key] = value
        if issues:
            raise ValueError(f"{source}: " + "；".join(issues))
        return cls(**kwargs)

    @classmethod
    def load(cls, path) -> "BehaviorParams":
        p = Path(path)
        text = p.read_text(encoding="utf-8")
        raw = json.loads(text) if p.suffix.lower() == ".json" else _yaml(text)
        return cls.from_dict(raw, source=str(p))

    def save(self, path) -> None:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(self.as_dict(), ensure_ascii=False, indent=2),
                     encoding="utf-8")


def _yaml(text: str):
    try:
        import yaml
    except ImportError as exc:                     # pragma: no cover
        raise ValueError("未安装 PyYAML") from exc
    return yaml.safe_load(text)
