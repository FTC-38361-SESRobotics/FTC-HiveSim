"""把 AutoProgram 解释成 Policy：每 tick 返回本联盟各车的 Action。

语义（与 `NEXT_AI_AUTO_PLAN.md` §4 一致）：
  · 每台车独立步进，互不阻塞；两台车共享一张「认领表」（不会同时追同一颗球）；
  · 条件在 5 Hz 策略 tick 上判断，满足就进下一步；
  · 超时按 `on_timeout`：`next` 跳过并记事件，`fail` 记录错误并让该车停住；
  · AUTO 阶段只有 LEAVE / PARK / TIP 能得分，因此不提供放花 / 放花园动作。

安全默认：**永不认领对手的 NECTAR**（G408 犯规）。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from ..match import rules
from ..match.actions import Action
from ..match.observation import BallObs, Observation, RobotObs
from .spec import ARRIVE_TOL_M, AutoProgram, AutoRobot, AutoStep, Until

MAX_TRANSITIONS_PER_TICK = 64      # 防止「条件恒真」的步骤串成死循环
MAX_EVENTS = 800


@dataclass
class _RobotState:
    key: str
    step: int = 0
    start_t: float = 0.0
    finished: bool = False
    failed: bool = False
    error: str = ""
    transitions: int = 0
    # 步骤开始时锁定的实际目标点（park / shoot_hive）。
    # HIVE 翻转后 up_cell 会换边，站位跟着跳到场地对面；如果在步骤中途跟着跳，
    # 机器人会被从站位上拽走、开火中断，然后超时。所以按步锁定。
    target_cache: Dict[int, Tuple[float, float]] = field(default_factory=dict)


def _rect_center(rect) -> Tuple[float, float]:
    x0, x1, y0, y1 = rect
    return (0.5 * (x0 + x1), 0.5 * (y0 + y1))


class AutoInterpreter:
    """`Policy` 协议的实现；一个实例管本联盟的 1–2 台车。"""

    def __init__(self, program: AutoProgram):
        self.program = program
        self.alliance = program.alliance
        self.my_keys = program.my_keys
        self.states: Dict[str, _RobotState] = {
            key: _RobotState(key=key) for key in program.robots
        }
        self.claims: Dict[int, str] = {}       # ball_id -> robot key（两队各自一份）
        self.events: List[dict] = []
        self.started = False
        self.failed = False

    # ------------------------------------------------------------ 事件
    def _event(self, t: float, robot: str, kind: str, step: int, detail: str) -> None:
        if len(self.events) >= MAX_EVENTS:
            return
        self.events.append({"t": round(float(t), 3), "robot": robot,
                            "kind": kind, "step": step, "detail": detail})

    # ------------------------------------------------------------ 主入口
    def act(self, obs: Observation) -> Dict[str, Action]:
        if not self.started:
            self.started = True
            for st in self.states.values():
                st.start_t = obs.time

        self._clean_claims(obs)

        acts: Dict[str, Action] = {}
        for key in self.my_keys:
            st = self.states.get(key)
            if st is None:
                # 程序没提到的本联盟机器人：显式 idle，避免沿用上一 tick 的动作
                acts[key] = Action()
                continue
            if st.finished or st.failed:
                acts[key] = Action()
                continue
            acts[key] = self._act_robot(obs, st)

        # 本联盟其它车（程序未覆盖）也显式 idle
        for key, rob in obs.robots.items():
            if rob.alliance == self.alliance and key not in acts:
                acts[key] = Action()
        return acts

    # ------------------------------------------------------------ 单台车
    def _act_robot(self, obs: Observation, st: _RobotState) -> Action:
        robot = obs.robots.get(st.key)
        if robot is None:
            return Action()

        ar: AutoRobot = self.program.robots[st.key]
        steps = ar.steps
        guard = 0

        while st.step < len(steps):
            step = steps[st.step]
            if step.do == "stop":
                st.finished = True
                st.step += 1
                self._event(obs.time, st.key, "stop", st.step, "程序终态 stop")
                return Action()

            if self._cond_met(step, st, robot, obs):
                self._event(obs.time, st.key, "done", st.step, step.describe())
                st.step += 1
                st.start_t = obs.time
                guard += 1
                if guard >= MAX_TRANSITIONS_PER_TICK:
                    self._event(obs.time, st.key, "error", st.step,
                                "单 tick 内步骤推进过多，疑似条件恒真")
                    st.failed = True
                    self.failed = True
                    return Action()
                continue

            waited = obs.time - st.start_t
            if waited >= step.timeout:
                if self.program.on_timeout == "fail":
                    st.failed = True
                    st.error = (f"step {st.step} 超时 {waited:.2f}s > "
                                f"{step.timeout:g}s（{step.describe()}）")
                    self.failed = True
                    self._event(obs.time, st.key, "error", st.step, st.error)
                    return Action()
                self._event(obs.time, st.key, "timeout", st.step,
                            f"{waited:.2f}s > {step.timeout:g}s，跳过（{step.describe()}）")
                st.step += 1
                st.start_t = obs.time
                guard += 1
                if guard >= MAX_TRANSITIONS_PER_TICK:
                    st.failed = True
                    self.failed = True
                    return Action()
                continue

            return self._action_for(step, st, robot, obs)

        if not st.finished:
            st.finished = True
            self._event(obs.time, st.key, "finish", st.step, "步骤执行完毕")
        return Action()

    # ------------------------------------------------------------ 条件
    def _cond_met(self, step: AutoStep, st: _RobotState,
                  robot: RobotObs, obs: Observation) -> bool:
        u: Until = step.until
        if u.kind == "never":
            return False
        if u.kind == "arrived":
            # drive_to 用显式坐标；park / shoot_hive 的目标由 _resolved_target 解析并锁定
            target = step.target if step.target is not None else self._resolved_target(step, st, obs)
            if target is None:
                return False
            return ((target[0] - robot.x) ** 2
                    + (target[1] - robot.y) ** 2) <= ARRIVE_TOL_M ** 2
        if u.kind == "carried_ge":
            return robot.carried >= u.value
        if u.kind == "carried_eq":
            return robot.carried == int(u.value)
        if u.kind == "elapsed_ge":
            return (obs.time - st.start_t) >= u.value
        return False

    # ------------------------------------------------------------ 目标点
    def _resolved_target(self, step: AutoStep, st: _RobotState,
                         obs: Observation) -> Optional[Tuple[float, float]]:
        """把动作解析成实际要去的点（park / shoot_hive 依赖场地常量与站位）。

        park / shoot_hive 的目标在**步开始时锁定**：HIVE 翻转后 up_cell 换边，
        站位会跳到场地对面，跟着跳会把机器人从站位上拽走。
        """
        if step.do in ("drive_to", "collect"):
            return step.target
        if step.do not in ("park", "shoot_hive"):
            return None
        cached = st.target_cache.get(st.step)
        if cached is not None:
            return cached

        target: Optional[Tuple[float, float]] = None
        if step.do == "park":
            target = _rect_center(rules.LOADING_ZONE[self.alliance])
        else:
            hive = obs.hives.get(self.alliance)
            if hive is not None:
                idx = self.my_keys.index(st.key) if st.key in self.my_keys else 0
                target = tuple(hive.stances[idx]) if idx < len(hive.stances) else None
        if target is not None:
            st.target_cache[st.step] = target
        return target

    # ------------------------------------------------------------ 动作
    def _action_for(self, step: AutoStep, st: _RobotState,
                    robot: RobotObs, obs: Observation) -> Action:
        do = step.do
        if do == "drive_to":
            return Action("goto", target=step.target)
        if do == "park":
            return Action("park", target=_rect_center(rules.LOADING_ZONE[self.alliance]))
        if do == "wait":
            return Action()
        if do == "shoot_hive":
            target = self._resolved_target(step, st, obs)
            return Action("shoot", target=target, hive=self.alliance)
        if do == "collect":
            ball = self._claim_ball(obs, st, robot, step.kind)
            if ball is None:
                return Action()          # 没有可认领的球：原地等条件/超时
            return Action("collect", ball=ball.id)
        return Action()

    # ------------------------------------------------------------ 认领
    def _clean_claims(self, obs: Observation) -> None:
        live = {b.id for b in obs.balls}
        active_collectors = {
            key for key, st in self.states.items()
            if (not st.finished and not st.failed
                and key in self.program.robots
                and st.step < len(self.program.robots[key].steps)
                and self.program.robots[key].steps[st.step].do == "collect")
        }
        self.claims = {bid: k for bid, k in self.claims.items()
                       if bid in live and k in active_collectors}

    def _claim_ball(self, obs: Observation, st: _RobotState,
                    robot: RobotObs, kind: str) -> Optional[BallObs]:
        from .spec import MAX_CLAIM_RADIUS_M
        max_r2 = MAX_CLAIM_RADIUS_M ** 2
        best: Optional[BallObs] = None
        best_d = 1e18
        for b in obs.balls:
            if not self._kind_ok(b, kind):
                continue
            owner = self.claims.get(b.id)
            if owner is not None and owner != st.key:
                continue
            d = (b.x - robot.x) ** 2 + (b.y - robot.y) ** 2
            if d > max_r2:
                continue
            if d < best_d:
                best, best_d = b, d
        # 切换目标或无球可认领时，释放本车旧认领，避免锁死多颗球饿死队友
        for bid in [bid for bid, k in self.claims.items() if k == st.key]:
            if best is None or bid != best.id:
                del self.claims[bid]
        if best is not None:
            self.claims[best.id] = st.key
        return best

    def _kind_ok(self, ball: BallObs, kind: str) -> bool:
        k = ball.kind
        own_nectar = f"NECTAR_{self.alliance}"
        is_nectar = k.startswith("NECTAR_")
        # G408：对手 NECTAR 一律不碰，任何 kind 都不例外
        if is_nectar and k != own_nectar:
            return False
        if kind == "pollen":
            return k == "POLLEN"
        if kind in ("nectar", "own_nectar"):
            return k == own_nectar
        return k == "POLLEN" or k == own_nectar      # any

    # ------------------------------------------------------------ 报告
    def snapshot(self) -> dict:
        return {
            "program": self.program.name,
            "fingerprint": self.program.fingerprint,
            "on_timeout": self.program.on_timeout,
            "failed": bool(self.failed),
            "robots": {
                key: {
                    "step": st.step,
                    "total_steps": len(self.program.robots[key].steps),
                    "finished": st.finished,
                    "failed": st.failed,
                    "error": st.error,
                }
                for key, st in self.states.items()
            },
            "events": list(self.events),
        }
