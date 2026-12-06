"""对手意图建模：从 `Observation` 估计「对方离翻转还有多远」。

M1 的核心：让防守方**看见威胁**，而不只是闷头攒球。

只用观测里已有、且真实比赛也能拿到的信息（机器人位置/携带、HIVE 载荷、
比分、球的位置）。不读 MuJoCo 内部状态，不偷看对方策略。

关于「封线」的物理现实：投篮是 70° 仰角的抛物线，弹道最高点远高于车高，
**地面机器人挡不住弹道**。所以这里的防守是两件真事：
  1. 占住对方的发射站位（车-车碰撞真实存在，能逼它换边、多跑一趟）；
  2. 抢对方的球（断粮，让它凑不齐 8 个）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

from ..config.units import NECTAR_MASS_KG, POLLEN_MASS_KG
from . import rules
from .observation import Observation

# 翻转阈值：上格载荷达到 8 个花粉的等效重量（physics_config.tip_threshold_pollen: 8）
TIP_MASS_G = 8 * POLLEN_MASS_KG * 1000.0      # 199.2 g

# 球在我方车多近算「正在被追」
CONTEST_RADIUS_M = 1.5
# 站位被占用的判定半径
STANCE_TAKEN_M = 0.45


def ball_mass_g(kind: str) -> float:
    return NECTAR_MASS_KG * 1000.0 if kind.startswith("NECTAR") else POLLEN_MASS_KG * 1000.0


def grams_in_hand(carrying) -> float:
    return sum(ball_mass_g(k) for k in carrying)


@dataclass(frozen=True)
class ThreatModel:
    """对方（`alliance` 那一队）的威胁快照。"""

    alliance: str
    total_carried: int
    hands_g: float                 # 两台车手里的载荷
    cell_g: float                  # 已经进上格的载荷
    grams_to_tip: float            # 还差多少克能翻
    balls_to_tip: int              # 折算成「还差几个花粉」
    level: int                     # 0 无威胁 … 3 一台车装满就能翻
    loaded_key: str                # 手里最多的那台车（最可能出手）
    target_balls: Tuple[int, ...]  # 它们最可能去追的球（按距离升序）
    stances_taken: Tuple[int, ...]  # 它们已经站住的站位索引

    @property
    def can_tip_soon(self) -> bool:
        """两台车都装满就能翻 —— 这是最危险的时刻。"""
        return self.level >= 3


def estimate_threat(obs: Observation, alliance: str) -> ThreatModel:
    """估计 `alliance` 这一队的翻转威胁。"""
    hive = obs.hives.get(alliance)
    cell_g = float(hive.load_g) if hive is not None else 0.0

    mine = [r for r in obs.robots.values() if r.alliance == alliance]
    hands = grams_in_hand(k for r in mine for k in r.carrying)
    total = sum(r.carried for r in mine)
    grams_to_tip = max(0.0, TIP_MASS_G - cell_g - hands)
    pollen_g = POLLEN_MASS_KG * 1000.0
    balls_to_tip = int(math.ceil(grams_to_tip / pollen_g)) if grams_to_tip > 0 else 0

    if grams_to_tip <= 4 * pollen_g:
        level = 3                      # 一台车满载（4 个）就能翻
    elif grams_to_tip <= 6 * pollen_g:
        level = 2                      # 两车都装也差一点，但快了
    elif grams_to_tip < 8 * pollen_g:
        level = 1                      # 已经有进展
    else:
        level = 0                      # 开局状态

    loaded_key = ""
    if mine:
        best = max(mine, key=lambda r: r.carried)
        loaded_key = best.key if best.carried > 0 else ""

    # 它们可能去追的球：离它们某台车足够近的
    targets = []
    for b in obs.balls:
        d = min((math.hypot(b.x - r.x, b.y - r.y) for r in mine), default=1e9)
        if d <= CONTEST_RADIUS_M:
            targets.append((d, b.id))
    targets.sort()
    target_balls = tuple(i for _d, i in targets[:4])

    taken = []
    if hive is not None:
        for idx, st in enumerate(hive.stances):
            if any(math.hypot(r.x - st[0], r.y - st[1]) <= STANCE_TAKEN_M
                   for r in mine):
                taken.append(idx)

    return ThreatModel(
        alliance=alliance,
        total_carried=total,
        hands_g=round(hands, 1),
        cell_g=round(cell_g, 1),
        grams_to_tip=round(grams_to_tip, 1),
        balls_to_tip=balls_to_tip,
        level=level,
        loaded_key=loaded_key,
        target_balls=target_balls,
        stances_taken=tuple(taken),
    )


def enemy_of(alliance: str) -> str:
    return "blue" if alliance == "red" else "red"


def stance_index_for(hive, key: str, keys: Tuple[str, ...]) -> int:
    """站位索引 = 该车在本联盟里的次序（与 `MatchRunner` 的取法一致）。"""
    try:
        return keys.index(key)
    except ValueError:
        return 0


def block_target(obs: Observation, enemy_alliance: str
                 ) -> Optional[Tuple[float, float]]:
    """防守方要占的点：对方**最可能要用的那个发射站位**。

    选「离对方手里最多的那台车最近」的站位；如果那个已经被它自己占住，
    就去占另一个（逼它换边要多跑一趟）。
    """
    hive = obs.hives.get(enemy_alliance)
    if hive is None or not hive.stances:
        return None
    enemy = [r for r in obs.robots.values() if r.alliance == enemy_alliance]
    if not enemy:
        return None
    loaded = max(enemy, key=lambda r: r.carried)
    order = sorted(range(len(hive.stances)),
                   key=lambda i: math.hypot(loaded.x - hive.stances[i][0],
                                            loaded.y - hive.stances[i][1]))
    for idx in order:
        taken = any(math.hypot(r.x - hive.stances[idx][0],
                               r.y - hive.stances[idx][1]) <= STANCE_TAKEN_M
                    for r in enemy)
        if not taken:
            return tuple(hive.stances[idx])
    return tuple(hive.stances[order[0]])


def poach_ball(obs: Observation, enemy_alliance: str,
               my_robots, max_radius_m: float = CONTEST_RADIUS_M,
               max_detour_m: float = 0.8):
    """挑一颗「对方也想拿、但我更快到、而且不顺路太远」的球。

    两条约束：
      1. 我方某台车到球的距离 < 对方最近那台车的距离（抢得到）；
      2. 这颗球距离「我方原本最近的球」不超过 `max_detour_m`（不绕远）。

    第 2 条是实测出来的：只按「抢得到」挑球，会为了抢一颗远处的球
    放弃脚边的球，净收益是负的。
    """
    if not my_robots or not obs.balls:
        return None
    # 过滤 G408 对手 NECTAR 与 T-60 前未解锁的 NECTAR，避免抢不可捡的球
    my_alliance = "blue" if enemy_alliance == "red" else "red"
    own_nectar = f"NECTAR_{my_alliance}"
    unlocked = obs.remaining <= rules.NECTAR_UNLOCK_REMAINING_S
    legal = [
        b for b in obs.balls
        if not b.kind.startswith("NECTAR_")
        or (b.kind == own_nectar and unlocked)
    ]
    if not legal:
        return None
    nearest = min(min(math.hypot(b.x - r.x, b.y - r.y) for r in my_robots)
                  for b in legal)
    best = None
    best_gain = -1e9
    for b in legal:
        my_d = min(math.hypot(b.x - r.x, b.y - r.y) for r in my_robots)
        if my_d > nearest + max_detour_m:
            continue                      # 绕太远，不如拿脚边那颗
        opp_d = min((math.hypot(b.x - r.x, b.y - r.y)
                     for r in obs.robots.values() if r.alliance == enemy_alliance),
                    default=1e9)
        if opp_d > max_radius_m:
            continue                      # 对方根本没在盯它
        gain = opp_d - my_d
        if gain > 0 and gain > best_gain:
            best, best_gain = b, gain
    return best
