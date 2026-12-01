"""对手 AI（也是我方 AI）：脚本策略 + 玩家操控预留接口。

策略只看 `Observation`，不碰 MuJoCo。v1 用"脚本 + 效用"：
  · 两台车都装满 4 个元素 → 一起去同一边 HIVE，各自占一个站位；
  · 8 个花粉刚好 199.2 g = 翻转阈值，所以**必须双车协同**；
  · 10 s 内没有出手机会 / 终场前 20 s → 有球就投，避免饿死。
"""
from __future__ import annotations

from typing import Dict, Optional, Protocol

from . import rules
from .actions import Action
from .observation import BallObs, Observation, RobotObs
from .params import PolicyParams


class Policy(Protocol):
    def act(self, obs: Observation) -> Dict[str, Action]:
        ...


class ScriptedPolicy:
    def __init__(self, alliance: str, rng, label: str = "rusher",
                 params: PolicyParams | None = None):
        self.alliance = alliance
        self.rng = rng
        self.label = label
        self.params = params or PolicyParams()
        self.my_keys = ("A", "B") if alliance == "red" else ("C", "D")
        self.mode = "farm"            # farm：攒球；attack：去投
        self.claims: Dict[int, str] = {}
        self.farm_t = 0.0
        self.last_t = 0.0
        self.flower_claims: Dict[int, str] = {}
        self.placed_flowers: set = set()

    # ------------------------------------------------ 主决策
    def act(self, obs: Observation) -> Dict[str, Action]:
        dt = max(0.0, obs.time - self.last_t)
        self.last_t = obs.time
        my = [obs.robots[k] for k in self.my_keys if k in obs.robots]
        if not my:
            return {}
        hive = obs.hives.get(self.alliance)
        carried = {r.key: r.carried for r in my}
        total = sum(carried.values())
        params = self.params
        limit = params.carry_limit

        # 认领清理
        live = {b.id for b in obs.balls}
        self.claims = {bid: k for bid, k in self.claims.items()
                       if bid in live and k in self.my_keys and k in carried}

        # 模式迟滞：两台都装满 → 进攻；都空 → 回农场
        if self.mode == "farm" and all(c >= limit for c in carried.values()):
            self.mode = "attack"
        elif self.mode == "attack" and total == 0:
            self.mode = "farm"
        if (obs.remaining < params.force_attack_remaining_s
                or self.farm_t > params.farm_timeout_s) and total > 0:
            self.mode = "attack"
        if self.mode == "farm":
            self.farm_t += dt
        else:
            self.farm_t = 0.0

        acts: Dict[str, Action] = {}
        for i, r in enumerate(my):
            stance = (hive.stances[i] if hive is not None else None)
            # v2 末段：先花（NECTAR），最后 10 s 停车
            has_nectar = any("NECTAR" in k for k in r.carrying)
            if obs.remaining <= params.park_remaining_s:
                acts[r.key] = Action("park", target=self._loading_center())
                continue
            if obs.remaining <= rules.NECTAR_UNLOCK_REMAINING_S and has_nectar:
                fl = self._claim_flower(obs, r)
                if fl is not None:
                    acts[r.key] = Action("flower", target=(fl.x, fl.y))
                    # 到花口附近就算"这基花已放过了"，一台车只放 1 个 NECTAR：
                    # 花筒容量有限，堆多了会把前面的 NECTAR 顶出 scoring volume
                    if (fl.x - r.x) ** 2 + (fl.y - r.y) ** 2 < params.flower_reach_m ** 2:
                        self.placed_flowers.add(fl.idx)
                    continue
            # 花园：末段没有 NECTAR、球又不够翻 HIVE 时，把 POLLEN 放进自家 GARDEN
            if (obs.remaining <= params.garden_remaining_s and not has_nectar
                    and any(k == "POLLEN" for k in r.carrying)
                    and sum(rr.carried for rr in my) < params.garden_max_total):
                acts[r.key] = Action("garden", target=self._garden_center())
                continue
            if self.mode == "attack" and r.carried > 0 and stance is not None:
                acts[r.key] = Action("shoot", target=stance, hive=self.alliance)
            elif r.carried >= limit and stance is not None:
                acts[r.key] = Action("hold", target=stance, hive=self.alliance)
            else:
                ball = self._claim_nearest(obs, r)
                if ball is not None:
                    acts[r.key] = Action("collect", ball=ball.id)
                else:
                    acts[r.key] = Action("goto", target=self._roam_xy())
        return acts

    # ------------------------------------------------ 分球
    def _claim_nearest(self, obs: Observation, robot: RobotObs) -> Optional[BallObs]:
        best = None
        best_d = 1e9
        unlocked = obs.remaining <= rules.NECTAR_UNLOCK_REMAINING_S
        for b in obs.balls:
            # G408：不认领对手的 NECTAR
            if b.kind.startswith("NECTAR_") and b.kind != f"NECTAR_{self.alliance}":
                continue
            # T-60 前只捡 POLLEN；解锁后优先 NECTAR（花的收益更高）
            if b.kind.startswith("NECTAR_") != unlocked:
                continue
            owner = self.claims.get(b.id)
            if owner is not None and owner != robot.key:
                continue
            d = (b.x - robot.x) ** 2 + (b.y - robot.y) ** 2
            if d < best_d:
                best, best_d = b, d
        if best is not None:
            self.claims[best.id] = robot.key
        return best


    def _loading_center(self):
        x0, x1, y0, y1 = rules.LOADING_ZONE[self.alliance]
        return (0.5 * (x0 + x1), 0.5 * (y0 + y1))

    def _garden_center(self):
        x0, x1, y0, y1 = rules.GARDEN[self.alliance]
        return (0.5 * (x0 + x1), 0.5 * (y0 + y1))

    def _claim_flower(self, obs: Observation, robot: RobotObs):
        """选最近的、没被队友认领的花；同一基花只让一台车去放。"""
        if not obs.flowers:
            return None
        live = {f.idx for f in obs.flowers}
        self.flower_claims = {i: k for i, k in self.flower_claims.items()
                              if i in live and k in self.my_keys}
        best = None
        best_d = 1e9
        for f in obs.flowers:
            if f.idx in self.placed_flowers:
                continue
            owner = self.flower_claims.get(f.idx)
            if owner is not None and owner != robot.key:
                continue
            d = (f.x - robot.x) ** 2 + (f.y - robot.y) ** 2
            if d < best_d:
                best, best_d = f, d
        if best is not None:
            self.flower_claims[best.idx] = robot.key
        return best

    def _roam_xy(self):
        return self.params.roam_xy(self.alliance)


class ManualPolicy:
    """预留玩家操控：外部把 Action 写进 `intents`，其余车保持 idle。"""

    def __init__(self, keys):
        self.keys = tuple(keys)
        self.intents: Dict[str, Action] = {k: Action() for k in self.keys}

    def set(self, key: str, action: Action) -> None:
        if key in self.intents:
            self.intents[key] = action

    def act(self, obs: Observation) -> Dict[str, Action]:
        return dict(self.intents)


class PhasePolicy:
    """分阶段策略：AUTO 用上传的例程，换场与 TELEOP 交回 AI。

    不改 `Policy` 协议 —— 只是按 `obs.phase` 转发 `act()`。
    """

    def __init__(self, auto: Policy, ai: Policy):
        self.auto = auto
        self.ai = ai
        self.alliance = getattr(auto, "alliance",
                                getattr(ai, "alliance", None))

    def act(self, obs: Observation) -> Dict[str, Action]:
        if obs.phase == "AUTO":
            return self.auto.act(obs)
        return self.ai.act(obs)
