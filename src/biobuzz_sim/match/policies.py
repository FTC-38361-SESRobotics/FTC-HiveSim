"""对手 AI（也是我方 AI）：脚本策略 + 玩家操控预留接口。

策略只看 `Observation`，不碰 MuJoCo。v1 用"脚本 + 效用"：
  · 两台车都装满 4 个元素 → 一起去同一边 HIVE，各自占一个站位；
  · 8 个花粉刚好 199.2 g = 翻转阈值，所以**必须双车协同**；
  · 10 s 内没有出手机会 / 终场前 20 s → 有球就投，避免饿死。
"""
from __future__ import annotations

import math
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
                 params: PolicyParams | None = None,
                 behavior: "BehaviorParams | None" = None):
        self.alliance = alliance
        self.rng = rng
        self.label = label
        self.params = params or PolicyParams()
        # 行为层参数（2026-12-02）：默认值 = 原有写死行为
        from .behavior import BehaviorParams
        self.behavior = behavior or BehaviorParams()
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
        beh = self.behavior
        for i, r in enumerate(my):
            role = beh.roles[i] if i < len(beh.roles) else "any"
            stance = (hive.stances[i] if hive is not None else None)
            # v2 末段：先花（NECTAR），最后 10 s 停车
            has_nectar = any("NECTAR" in k for k in r.carrying)
            if obs.remaining <= params.park_remaining_s:
                acts[r.key] = Action("park", target=self._loading_center())
                continue
            if (obs.remaining <= rules.NECTAR_UNLOCK_REMAINING_S and has_nectar):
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
            if self._should_shoot(obs, r, role, total, stance):
                acts[r.key] = Action("shoot", target=stance, hive=self.alliance)
            elif r.carried >= limit and stance is not None:
                acts[r.key] = Action("hold", target=stance, hive=self.alliance)
            elif role == "finisher":
                # finisher 不捡球：留在站位附近等队友
                acts[r.key] = (Action("hold", target=stance, hive=self.alliance)
                               if stance is not None else Action())
            else:
                ball = self._claim_nearest(obs, r)
                if ball is not None:
                    acts[r.key] = Action("collect", ball=ball.id)
                elif beh.search_when_idle:
                    # H3（2026-12-03）：没有可认领的球时，不要回游走点站着，
                    # 改为朝最近的一颗「不管谁认领了」的球开过去 —— 车贴住球堆，
                    # 等球一被释放就能立刻捡到。
                    near = self._nearest_ball_any(obs, r)
                    if near is not None:
                        acts[r.key] = Action("goto", target=(near.x, near.y))
                    else:
                        acts[r.key] = Action("goto", target=self._roam_xy())
                else:
                    acts[r.key] = Action("goto", target=self._roam_xy())
        return acts

    # ------------------------------------------------ 行为层决策
    def _should_shoot(self, obs: Observation, r: RobotObs, role: str,
                      total: int, stance) -> bool:
        """是否让这台车现在就去射。默认 = 「进攻模式 + 有球」。"""
        if stance is None or r.carried <= 0:
            return False
        beh = self.behavior
        if role == "finisher":
            # finisher 只在「能凑成一次翻转」时出手
            return total >= 8 or self.mode == "attack"
        if role == "feeder" and self.mode != "attack":
            return False
        if self.mode != "attack":
            return False
        mode = beh.shoot_mode
        if mode == "pair":
            return total >= 8
        if mode == "window":
            # 只在剩余时间落在「还能跑一个来回」的窗口里
            return obs.remaining > self.params.park_remaining_s + 6.0
        return True

    def _nearest_ball_any(self, obs: Observation,
                          robot: RobotObs) -> Optional[BallObs]:
        """最近一颗「本联盟可捡」的球，**不管有没有被认领**。

        用于 `search_when_idle`：没球可认领时，先开到最近的球旁边等着，
        比停在游走点强 —— 诊断显示空等时有 100% 的采样场上都有球。
        """
        unlocked = obs.remaining <= rules.NECTAR_UNLOCK_REMAINING_S
        best, best_d = None, 1e18
        for b in obs.balls:
            if b.kind.startswith("NECTAR_") and b.kind != f"NECTAR_{self.alliance}":
                continue
            if b.kind.startswith("NECTAR_") != unlocked:
                continue
            d = (b.x - robot.x) ** 2 + (b.y - robot.y) ** 2
            if d < best_d:
                best, best_d = b, d
        return best

    def _claim_nearest(self, obs: Observation, robot: RobotObs) -> Optional[BallObs]:
        best = None
        best_key = 1e18
        unlocked = obs.remaining <= rules.NECTAR_UNLOCK_REMAINING_S
        pick = self.behavior.pick_mode
        enemy = "blue" if self.alliance == "red" else "red"
        enemy_xy = [(r.x, r.y) for r in obs.robots.values() if r.alliance == enemy]
        hive = obs.hives.get(self.alliance)
        hive_xy = (tuple(hive.mouth_xy) if hive is not None else (0.0, 0.0))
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
            if pick == "enemy_first":
                # 离对手越近越优先（断粮），距离作为次序
                de = min((math.hypot(b.x - ex, b.y - ey) for ex, ey in enemy_xy),
                         default=9.9)
                key = de + 0.25 * math.sqrt(d)
            elif pick == "hive_side":
                dh = math.hypot(b.x - hive_xy[0], b.y - hive_xy[1])
                key = math.sqrt(d) * 0.5 + dh
            else:
                key = d
            if key < best_key:
                best, best_key = b, key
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
