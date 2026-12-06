"""效用型对手（M2）：把「该不该防守」变成一个可计算的账。

M1 的教训：写死 `level >= 3 就派人去封站位`，结果防守方少 14 分、对手一分没少。
原因是它只问「有没有威胁」，没问「防守值不值」。

这里改成**同一把尺子量所有动作**：

    U(动作) = 期望收益(分) − λ·预计耗时(秒) − 风险

λ 是机会成本（每秒本来能拿几分）。防守要跟「我这 8 秒去捡球」比，
而不是跟「什么也不做」比。

全部是解析式，不做 rollout，所以一 tick 微秒级 —— 一场比赛上千次决策也不会拖慢仿真。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

from . import rules
from .actions import Action
from .observation import Observation, RobotObs
from .opponent import (TIP_MASS_G, ball_mass_g, block_target, enemy_of,
                       estimate_threat, poach_ball)
from .params import PolicyParams


@dataclass(frozen=True)
class UtilityParams:
    """成本模型。所有常数都来自实测或规则表，改这里就能改行为。"""

    # 走位速度：纯跟踪折线，实测约 0.6 m/s；1.4 是折线绕行的惩罚系数
    speed_mps: float = 0.62
    path_factor: float = 1.4
    pickup_s: float = 0.6              # 到球后吸附耗时
    shot_setup_s: float = 1.2          # 到站位 + 对准
    fire_interval_s: float = 0.62      # 同联盟两车共用（executor.FIRE_INTERVAL）
    flower_place_s: float = 0.8
    garden_place_s: float = 0.4

    # 机会成本：基线两队合计约 100 分 / 158 s ≈ 0.63 分/秒；单车分摊 ≈ 0.32
    lam_pts_per_s: float = 0.35

    # 防守：占站位能真的挡住这次投篮的概率（M1 实测接近 0，这里给个保守值）
    block_prevent_p: float = 0.12
    block_dwell_s: float = 6.0         # 占住之后预计要待多久

    # 抢球：对方本来能拿到的概率（保守 0.5）
    poach_deny_p: float = 0.5

    # 到站位/到球的距离超过这个值就不值得为它跑（m）
    max_chase_m: float = 6.0


DEFAULT = UtilityParams()

# 规则表里的分值（TELEOP 阶段）
V_TIP = float(rules.POINTS["tip"][1])                 # 20
V_LEAVE = float(rules.POINTS["leave"][1])             # 0
V_PARK = float(rules.POINTS["park"][1])               # 5
V_FLOWER_OWNED = float(rules.POINTS["flower_owned"][1])   # 2
V_FLOWER_BOTTOM = float(rules.POINTS["flower_bottom"][1])  # 5
V_GARDEN = float(rules.POINTS["garden"][1])           # 1

POLLEN_PER_TIP = 8


def train_s(dist_m: float, p: UtilityParams = DEFAULT) -> float:
    return max(0.0, dist_m) * p.path_factor / p.speed_mps


def _dist(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def pollen_value(p: UtilityParams = DEFAULT) -> float:
    """一颗花粉对「凑齐 8 个翻转」的边际价值。"""
    return V_TIP / POLLEN_PER_TIP      # 2.5


# ---------------------------------------------------------------- 各动作估价
@dataclass(frozen=True)
class Option:
    action: Action
    utility: float
    time_s: float
    reason: str


def _score_shoot(obs: Observation, robot: RobotObs, action: Action,
                 mate: Optional[RobotObs], cell_balls: float,
                 p: UtilityParams) -> Option:
    target = action.target
    travel = train_s(_dist((robot.x, robot.y), target), p) if target else 1.0
    n = robot.carried
    t = travel + p.shot_setup_s + n * p.fire_interval_s

    mate_carried = mate.carried if mate is not None else 0
    total_after = cell_balls + n + 0.0
    # 这一轮打完之后能不能翻（含队友手里、以及下次齐射）
    soon = cell_balls + n + mate_carried >= POLLEN_PER_TIP
    tip_now = cell_balls + n >= POLLEN_PER_TIP

    if tip_now:
        gain = V_TIP
    elif soon:
        # 队友也满了 → 这一轮大概率凑成一次翻转
        gain = V_TIP * 0.75
    else:
        # 打空但没有翻转：只是腾出仓位，价值约等于「这几颗球将来的一半」
        gain = n * pollen_value(p) * 0.5
    return Option(action, gain - p.lam_pts_per_s * t, t,
                  f"shoot n={n} cell={cell_balls:.0f} soon={soon}")


def _score_collect(obs: Observation, robot: RobotObs, ball, p: UtilityParams,
                   enemy_alliance: str, deny_p: float = 0.0) -> Option:
    d = _dist((robot.x, robot.y), (ball.x, ball.y))
    t = train_s(d, p) + p.pickup_s
    gain = pollen_value(p)
    if ball.kind.startswith("NECTAR"):
        gain = max(gain, V_FLOWER_OWNED + V_FLOWER_BOTTOM * 0.35)   # 花蜜主要换所有权
    gain += deny_p
    return Option(Action("collect", ball=ball.id),
                  gain - p.lam_pts_per_s * t, t, f"collect#{ball.id}")


def _score_block(obs: Observation, robot: RobotObs, target, threat,
                 p: UtilityParams) -> Option:
    d = _dist((robot.x, robot.y), target)
    t = train_s(d, p) + p.block_dwell_s
    # 只有在对方「一台车装满就能翻」时，封站位才有意义
    gain = p.block_prevent_p * V_TIP if threat.level >= 3 else 0.0
    return Option(Action("goto", target=target),
                  gain - p.lam_pts_per_s * t, t, f"block L{threat.level}")


def _score_flower(obs, robot: RobotObs, action: Action, p: UtilityParams) -> Option:
    d = _dist((robot.x, robot.y), action.target) if action.target else 1.0
    t = train_s(d, p) + p.flower_place_s
    gain = V_FLOWER_OWNED + V_FLOWER_BOTTOM * 0.35
    return Option(action, gain - p.lam_pts_per_s * t, t, "flower")


def _score_garden(obs, robot: RobotObs, action: Action, p: UtilityParams) -> Option:
    d = _dist((robot.x, robot.y), action.target) if action.target else 1.0
    t = train_s(d, p) + p.garden_place_s
    gain = V_GARDEN * max(1, robot.carried)
    return Option(action, gain - p.lam_pts_per_s * t, t, "garden")


def _score_misc(robot: RobotObs, action: Action, p: UtilityParams) -> Option:
    if action.kind == "park":
        return Option(action, V_PARK, 1.0, "park")
    if action.kind == "hold":
        return Option(action, 0.0, 0.0, "hold")
    if action.kind == "idle":
        return Option(action, -p.lam_pts_per_s * 1.0, 1.0, "idle")
    # goto / 其它：当作空转
    return Option(action, -p.lam_pts_per_s * 2.0, 2.0, "move")


def score_action(obs: Observation, robot: RobotObs, action: Action,
                 mate: Optional[RobotObs] = None,
                 p: UtilityParams = DEFAULT) -> Option:
    """给一个动作打分。所有分支都必须覆盖，别让某个 kind 静默变成 0 分。"""
    hive = obs.hives.get(robot.alliance)
    cell_g = hive.load_g if hive is not None else 0.0
    cell_balls = cell_g / ball_mass_g("POLLEN")
    threat = estimate_threat(obs, enemy_of(robot.alliance))

    if action.kind == "shoot":
        return _score_shoot(obs, robot, action, mate, cell_balls, p)
    if action.kind == "collect":
        ball = next((b for b in obs.balls if b.id == action.ball), None)
        if ball is None:
            return Option(action, -1e3, 0.0, "collect 目标不存在")
        return _score_collect(obs, robot, ball, p, enemy_of(robot.alliance))
    if action.kind == "flower":
        return _score_flower(obs, robot, action, p)
    if action.kind == "garden":
        return _score_garden(obs, robot, action, p)
    if action.kind == "goto" and action.target is not None and threat.level >= 3:
        # goto 也可能是在封锁站位，按 block 估一次，取高的
        base = _score_misc(robot, action, p)
        blk = _score_block(obs, robot, action.target, threat, p)
        return blk if blk.utility > base.utility else base
    return _score_misc(robot, action, p)


# ---------------------------------------------------------------- 候选生成
def candidates(obs: Observation, robot: RobotObs,
               p: UtilityParams = DEFAULT) -> List[Action]:
    """给一台车生成一组候选动作（不含基础策略，那是调用方给的另一路）。"""
    out: List[Action] = []
    hive = obs.hives.get(robot.alliance)
    threat = estimate_threat(obs, enemy_of(robot.alliance))

    if hive is not None:
        idx = 0 if robot.key in ("A", "C") else 1
        stance = tuple(hive.stances[idx]) if idx < len(hive.stances) else None
        if stance is not None and robot.carried > 0:
            out.append(Action("shoot", target=stance, hive=robot.alliance))

    # 满仓时不再生成 collect 候选，避免打断 hold/shoot；且排除 G408 对手 NECTAR 与未解锁 NECTAR
    if robot.carried < rules.CONTROL_LIMIT:
        own_nectar = f"NECTAR_{robot.alliance}"
        unlocked = obs.remaining <= rules.NECTAR_UNLOCK_REMAINING_S
        legal_balls = [
            b for b in obs.balls
            if not b.kind.startswith("NECTAR_")
            or (b.kind == own_nectar and unlocked)
        ]
        mine = sorted(legal_balls,
                      key=lambda b: _dist((robot.x, robot.y), (b.x, b.y)))
        for ball in mine[:2]:
            d = _dist((robot.x, robot.y), (ball.x, ball.y))
            if d <= p.max_chase_m:
                out.append(Action("collect", ball=ball.id))

        poach = poach_ball(obs, enemy_of(robot.alliance),
                           [r for r in obs.robots.values()
                            if r.alliance == robot.alliance])
        if poach is not None:
            out.append(Action("collect", ball=poach.id))

    target = block_target(obs, enemy_of(robot.alliance))
    if target is not None and threat.level >= 3:
        out.append(Action("goto", target=target))
    return out


# ---------------------------------------------------------------- 决策
def choose_actions(obs: Observation, my_keys: Tuple[str, ...],
                   base_actions: dict, p: UtilityParams = DEFAULT
                   ) -> Tuple[dict, dict]:
    """基础策略给一份动作，这里再用效用重排。

    每台车比较「基础动作」和「自己生成的候选」，取效用最高；
    然后做一次**冲突消解**：两台车不能抢同一颗球、不能抢同一个站位。
    返回 (最终动作, 每台车的最优 Option)。
    """
    mates = [obs.robots.get(k) for k in my_keys if k in obs.robots]
    scored = {}
    for key in my_keys:
        robot = obs.robots.get(key)
        if robot is None:
            continue
        mate = next((m for m in mates if m is not None and m.key != key), None)
        base = base_actions.get(key) or Action()
        options = [score_action(obs, robot, base, mate, p)]
        for cand in candidates(obs, robot, p):
            if cand == base:
                continue
            options.append(score_action(obs, robot, cand, mate, p))
        options.sort(key=lambda o: -o.utility)
        scored[key] = options

    chosen: dict = {}
    picked_opts: dict = {}
    used_balls: set = set()
    used_targets: List[Tuple[float, float]] = []
    order = sorted(scored, key=lambda k: -(scored[k][0].utility if scored[k] else 0))

    for key in order:
        pick = None
        for opt in scored[key]:
            if opt.utility <= -1e2:
                continue
            a = opt.action
            if a.ball is not None and a.ball in used_balls:
                continue
            if a.target is not None and any(
                    _dist(a.target, t) < 0.35 for t in used_targets):
                continue
            pick = opt
            break
        if pick is None:
            # 所有选项都跟队友冲突 → 宁可空转，也不要两车抢同一颗球
            pick = Option(Action(), -1.0, 0.0, "无冲突选项")
        chosen[key] = pick.action
        picked_opts[key] = pick
        if pick.action.ball is not None:
            used_balls.add(pick.action.ball)
        if pick.action.target is not None:
            used_targets.append(pick.action.target)

    return chosen, picked_opts
