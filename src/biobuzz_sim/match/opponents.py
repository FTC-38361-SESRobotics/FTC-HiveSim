"""反应式对手（M1）：三种角色，不是同一份代码换参数。

    rusher   闷头攒球、双车齐射（= v0.2.0 的行为，作为对照组）
    blocker  对方快能翻时，去占住对方的发射站位（车-车碰撞真实存在）
    poacher  抢「对方也想拿、但我更快到」的球，断它的粮

`CounterPolicy` 在 `ScriptedPolicy` 之上做**覆盖**：攒球/投篮仍然走原来的逻辑，
只在需要防守时把某一台车的动作换掉，所以它天然会继续得分，不是纯挨打。
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

from .actions import Action
from .observation import Observation, RobotObs
from .opponent import (ThreatModel, block_target, enemy_of, estimate_threat,
                       poach_ball)
from .params import PolicyParams
from .policies import ScriptedPolicy
from .utility import DEFAULT as DEFAULT_UTILITY, UtilityParams, choose_actions

ROLES = ("rusher", "blocker", "poacher")

# 对手注册表：名字 → 两台车的角色（下标与 my_keys 一致）
OPPONENTS: Dict[str, Tuple[str, str]] = {
    "scripted_v020": ("rusher", "rusher"),     # 基线：镜像自己
    "counter_blocker": ("blocker", "rusher"),  # 一台封站位，一台继续攒球
    "counter_poacher": ("poacher", "rusher"),  # 一台抢球，一台继续攒球
    "counter_mix": ("blocker", "poacher"),     # 两台都防守，靠自己少得分换压制
}

DEFAULT_OPPONENT = "scripted_v020"


class CounterPolicy:
    """带防守角色的对手。`Policy` 协议实现：`act(obs) -> {key: Action}`。"""

    def __init__(self, alliance: str, rng, roles: Tuple[str, str] = ("rusher", "rusher"),
                 params: Optional[PolicyParams] = None,
                 defend_from_level: int = 3,
                 poach_radius_m: float = 1.6,
                 poach_detour_m: float = 0.8,
                 max_events: int = 400):
        for role in roles:
            if role not in ROLES:
                raise ValueError(f"未知角色 {role!r}（允许：{ROLES}）")
        self.alliance = alliance
        self.rng = rng
        self.roles = tuple(roles)
        self.enemy = enemy_of(alliance)
        self.my_keys = ("A", "B") if alliance == "red" else ("C", "D")
        self.defend_from_level = int(defend_from_level)
        self.poach_radius_m = float(poach_radius_m)
        self.poach_detour_m = float(poach_detour_m)
        self.base = ScriptedPolicy(alliance, rng, params=params)
        self.threat: Optional[ThreatModel] = None
        self.events: List[dict] = []
        self._max_events = max_events
        self._last_action: Dict[str, str] = {}
        self._last_kind: Dict[str, str] = {}
        self.blocks = 0
        self.poaches = 0

    # ------------------------------------------------------------ 兼容
    @property
    def params(self) -> PolicyParams:
        return self.base.params

    def _event(self, t: float, key: str, kind: str, detail: str) -> None:
        if len(self.events) >= self._max_events:
            return
        self.events.append({"t": round(float(t), 2), "robot": key,
                            "kind": kind, "detail": detail})

    # ------------------------------------------------------------ 决策
    def act(self, obs: Observation) -> Dict[str, Action]:
        acts = self.base.act(obs)
        threat = estimate_threat(obs, self.enemy)
        self.threat = threat

        for key, role in zip(self.my_keys, self.roles):
            if role == "rusher":
                continue
            robot = obs.robots.get(key)
            if robot is None:
                continue
            current = acts.get(key)

            if role == "blocker":
                if threat.level < self.defend_from_level:
                    self._release(key)
                    continue
                target = block_target(obs, self.enemy)
                if target is None or not self._may_override(robot, current, obs):
                    self._release(key)
                    continue
                if self._set(acts, key, Action("goto", target=target), obs,
                             "block", f"L{threat.level} 占对方站位 "
                                      f"({target[0]:+.2f},{target[1]:+.2f})"):
                    self.blocks += 1

            elif role == "poacher":
                mates = [r for r in obs.robots.values()
                         if r.alliance == self.alliance]
                ball = poach_ball(obs, self.enemy, mates, self.poach_radius_m,
                                  self.poach_detour_m)
                if ball is None or not self._may_override(robot, current, obs):
                    self._release(key)
                    continue
                if self._set(acts, key, Action("collect", ball=ball.id), obs,
                             "poach", f"抢球#{ball.id}（对方在盯）"):
                    self.poaches += 1

        return acts

    # ------------------------------------------------------------ 辅助
    def _may_override(self, robot: RobotObs, current: Optional[Action],
                      obs: Observation) -> bool:
        """什么时候不该打断它：正在投篮/在站位等队友、已满载、末段该停车。"""
        if current is not None and current.kind in ("shoot", "hold"):
            return False
        if robot.carried >= self.base.params.carry_limit:
            return False
        if obs.remaining <= self.base.params.park_remaining_s:
            return False
        return True

    def _set(self, acts: Dict[str, Action], key: str, action: Action,
             obs: Observation, kind: str, detail: str) -> bool:
        """返回「这是一次新的防守回合」——只有回合开始才计数和记事件。

        目标点会随对方位置不停变，如果按变化计数，一场能刷出几十次，
        看起来像在乱跑。按回合计数才反映「真的去防守了几次」。
        """
        started = self._last_kind.get(key) != kind
        if started:
            self._last_kind[key] = kind
            self._event(obs.time, key, kind, detail)
        self._last_action[key] = f"{kind}:{action.ball if action.ball is not None else action.target}"
        acts[key] = action
        return started

    def _release(self, key: str) -> None:
        """这一 tick 没有防守动作 → 结束该车的防守回合。"""
        self._last_kind.pop(key, None)

    # ------------------------------------------------------------ 报告
    def snapshot(self) -> dict:
        t = self.threat
        return {
            "alliance": self.alliance,
            "roles": list(self.roles),
            "blocks": self.blocks,
            "poaches": self.poaches,
            "threat": None if t is None else {
                "level": t.level,
                "balls_to_tip": t.balls_to_tip,
                "grams_to_tip": t.grams_to_tip,
                "loaded": t.loaded_key,
            },
            "events": list(self.events),
        }


def make_opponent(name: str, alliance: str, rng,
                  params: Optional[PolicyParams] = None):
    """按名字造一个对手；未知名字直接报错（不静默退回基线）。

    名字可以是：
      · `OPPONENTS` 里的角色组合（scripted_v020 / counter_*）
      · `counter_utility`
      · `opponent_presets.PRESETS` 里的参数化预设（baseline / aggressive / …）
    """
    from .opponent_presets import is_preset, make_preset_opponent
    if is_preset(name):
        return make_preset_opponent(name, alliance, rng, params)
    if name == "counter_utility":
        return UtilityOpponent(alliance, rng, params=params)
    roles = OPPONENTS.get(name)
    if roles is None:
        raise KeyError(f"未知对手 {name!r}（允许：{', '.join(opponent_names())}）")
    if roles == ("rusher", "rusher"):
        return ScriptedPolicy(alliance, rng, params=params)
    return CounterPolicy(alliance, rng, roles=roles, params=params)


def opponent_names() -> Tuple[str, ...]:
    from .opponent_presets import preset_names
    return tuple(OPPONENTS) + ("counter_utility",) + preset_names()


class UtilityOpponent:
    """M2：用 `utility.choose_actions` 对基础策略的动作做效用重排。

    不重新发明攒球/投篮/放花的逻辑 —— 那部分沿用 `ScriptedPolicy`，
    只在「有没有更值的动作」上做一次一阶比较。
    """

    def __init__(self, alliance: str, rng,
                 params: Optional[PolicyParams] = None,
                 utility: Optional[UtilityParams] = None,
                 max_events: int = 400):
        self.alliance = alliance
        self.rng = rng
        self.enemy = enemy_of(alliance)
        self.my_keys = ("A", "B") if alliance == "red" else ("C", "D")
        self.base = ScriptedPolicy(alliance, rng, params=params)
        self.uparams = utility or DEFAULT_UTILITY
        self.events: List[dict] = []
        self._max_events = max_events
        self.swaps = 0
        self.defences = 0
        self.last_utility: Dict[str, float] = {}
        self.last_threat = None
        self._last_kind: Dict[str, str] = {}

    @property
    def params(self) -> PolicyParams:
        return self.base.params

    def act(self, obs: Observation) -> Dict[str, Action]:
        base = self.base.act(obs)
        self.last_threat = estimate_threat(obs, self.enemy)
        chosen, best = choose_actions(obs, self.my_keys, base, self.uparams)

        for key, action in chosen.items():
            before = base.get(key) or Action()
            if action.kind != before.kind:
                started = self._last_kind.get(key) != action.kind
                if started:
                    self.swaps += 1          # 只数「改写」的回合，不数 tick
                    if len(self.events) < self._max_events:
                        self.events.append({
                            "t": round(float(obs.time), 2), "robot": key,
                            "kind": action.kind,
                            "detail": f"{before.kind} → {action.kind}"})
                    if action.kind == "goto":
                        self.defences += 1
                self._last_kind[key] = action.kind
            else:
                self._last_kind.pop(key, None)
            opt = best.get(key)
            if opt is not None:
                self.last_utility[key] = round(opt.utility, 2)
        return chosen

    def snapshot(self) -> dict:
        t = self.last_threat
        return {
            "alliance": self.alliance,
            "roles": ["utility", "utility"],
            "utility_swaps": self.swaps,
            "defences": self.defences,
            # 与 CounterPolicy 对齐的字段名，让评估汇总能统一读
            "blocks": self.defences,
            "poaches": 0,
            "utility": dict(self.last_utility),
            "threat": None if t is None else {
                "level": t.level,
                "balls_to_tip": t.balls_to_tip,
            },
            "events": list(self.events),
        }
