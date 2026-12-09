"""一场比赛：时钟 + 观测 + 策略 + 执行器 + 事件计分（MuJoCo 内核）。"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

from biobuzz_sim.physics.mj_match import MjMatch

from .actions import Action
from .clock import MatchClock
from .executor import RobotExecutor
from .observation import BallObs, FlowerObs, HiveObs, Observation, RobotObs
from .policies import ManualPolicy, Policy, ScriptedPolicy
from . import rules
from .scoring import Scoreboard

POLICY_DT = 0.2          # 策略 5 Hz
MAX_SUBSTEPS = 240


class MatchRunner:
    def __init__(self, seed: int = 7, visuals: bool = True,
                 field_collision: bool = True,
                 human_alliance: Optional[str] = None,
                 human_cars: Optional[Sequence[str]] = None,
                 policies: Optional[Dict[str, Policy]] = None,
                 auto_only: bool = False,
                 auto_policy: Optional[object] = None,
                 auto_alliance: Optional[str] = None):
        self.seed = int(seed)
        self.rng = np.random.default_rng(self.seed)
        # auto_only：跑到 AUTO 结束（30 s）就结算并停，不跑换场/ TELEOP
        self.auto_only = bool(auto_only)
        # 上传的 AUTO 解释器（用于 auto_result() 的步骤/错误报告）
        self.auto_policy = auto_policy
        self.auto_alliance = auto_alliance
        self.mode = "auto_only" if self.auto_only else "full"
        self.world = MjMatch(seed=self.seed, visuals=visuals,
                             field_collision=field_collision,
                             with_robots=True)
        self.world.build()
        self.clock = MatchClock.from_config(self.world.cfg.match)
        self.score = Scoreboard()
        self.shot_gate: Dict[str, float] = {"red": 0.0, "blue": 0.0}
        self.executors: Dict[str, RobotExecutor] = {
            key: RobotExecutor(self.world, key, self.rng, self.shot_gate)
            for key in self.world.robots
        }
        self.manual: Optional[ManualPolicy] = None
        if policies is None:
            policies = {
                "red": ScriptedPolicy("red", self.rng),
                "blue": ScriptedPolicy("blue", self.rng),
            }
        cars: Optional[Tuple[str, ...]] = None
        if human_cars:
            cars = tuple(str(k) for k in human_cars if k in ("A", "B", "C", "D"))
        elif human_alliance in ("red", "blue"):
            # 兼容旧接口：红→A，蓝→C
            cars = ("A",) if human_alliance == "red" else ("C",)
        if cars:
            self.manual = ManualPolicy(cars)
        self.policies = policies
        self.world.controller = self._control

        self._policy_accum = 0.0
        self._accum = 0.0
        self._prev_tips = dict(self.world._tips)
        self._auto_scored = False
        self._g410_seen: set = set()
        self.obs: Optional[Observation] = None
        self.finished = False
        self.final: Optional[dict] = None

    # -----------------------------------------------------------------
    def _freeze_robots(self) -> None:
        """换场：硬刹 —— 清动作、滤波速度、平面速度。"""
        for ex in self.executors.values():
            ex.human_locked = False
            ex.manual_intake = None
            ex.set_action(Action())
            ex.speed = 0.0
            ex.path = []
            ex.goal = None
            ex.recover_t = 0.0
            ex.stuck_t = 0.0
            ex.prog_t = 0.0
            ex.prog_pos = None
            ex.replan_t = 0.0
            r = ex.robot
            r.drv_vx = r.drv_vy = r.drv_wz = 0.0
            va = self.world._qvel_adr(r.body)
            self.world.data.qvel[va:va + 6] = 0.0
            self.world._stabilize_chassis(r, hard=True)
        self.world.data.xfrc_applied[:] = 0.0

    def _control(self, dt: float) -> None:
        if self.finished:
            return
        if self.clock.phase == "TRANSITION":
            # 换场 8 s（手册 §10）：机器人必须静止
            self._freeze_robots()
            return
        self._policy_accum += dt
        # 仅 TELEOP 允许手动；AUTO 交回 AI（清 human_locked，避免勾了人机就整场站桩）
        human_active = (self.manual is not None
                        and self.clock.phase == "TELEOP")
        human_keys = set(self.manual.keys) if human_active else set()
        if not human_active:
            for ex in self.executors.values():
                if ex.human_locked:
                    ex.human_locked = False
                    ex.manual_intake = None
        if self._policy_accum >= POLICY_DT - 1e-9:
            self._policy_accum -= POLICY_DT
            obs = self.observe()
            self.obs = obs
            for alliance in ("red", "blue"):
                policy = self.policies.get(alliance)
                if policy is None:
                    continue
                for key, action in policy.act(obs).items():
                    if key in human_keys:
                        continue          # 玩家车留给 manual
                    if key in self.executors:
                        self.executors[key].set_action(action)
            self._check_fouls()
        # 手动开车按物理步刷新，不等 5 Hz 策略节拍
        if human_active:
            obs = self.obs
            if obs is None:
                obs = self.observe()
                self.obs = obs
            for key, action in self.manual.act(obs).items():
                if key in self.executors:
                    self.executors[key].set_action(action)
        for ex in self.executors.values():
            ex.update(dt)

    # -----------------------------------------------------------------
    def step(self, dt: float) -> None:
        if self.finished:
            return
        phase_before = self.clock.phase
        self.world.step(dt)
        # 换场：步进后可能因接触残留速度，再硬刹一次
        if self.clock.phase == "TRANSITION":
            self._freeze_robots()
        self.clock.update(dt)
        if self.clock.phase == "TRANSITION":
            self._freeze_robots()
        self._check_tips(phase_before)
        if not self._auto_scored and self.clock.t >= self.clock.auto_s:
            self._score_auto()
            if self.auto_only and not self.finished:
                self._finish_auto()
                return
        if self.clock.finished and not self.finished:
            self._finish()

    def advance(self, wall_dt: float) -> None:
        """按墙钟时间推进（GUI 用，沿用累计余数避免 12.5% 慢速 bug）。"""
        ts = float(self.world.model.opt.timestep)
        self._accum += float(wall_dt)
        n = int(self._accum / ts)
        if n <= 0:
            return
        if n > MAX_SUBSTEPS:
            n = MAX_SUBSTEPS
            self._accum = 0.0
        else:
            self._accum -= n * ts
        for _ in range(n):
            if self.finished:
                break
            self.step(ts)

    def run(self, seconds: Optional[float] = None) -> dict:
        ts = float(self.world.model.opt.timestep)
        while not self.finished:
            if seconds is not None and self.world.time >= seconds:
                break
            self.step(ts)
        return self.result()

    def _check_fouls(self) -> None:
        """G410：NECTAR 在最后 60 s 之前进入 FLOWER → MAJOR FOUL（+20 给对手）。"""
        if self.clock.remaining <= rules.NECTAR_UNLOCK_REMAINING_S:
            return
        w = self.world
        for bid, rec in w.elements.items():
            if not rec["kind"].startswith("NECTAR_"):
                continue
            if rec["carried"] or rec["disabled"]:
                continue
            p = w.data.xpos[bid]
            if any(rules.ball_in_flower_volume(float(p[0]), float(p[1]),
                                               float(p[2]), fi)
                   for fi in range(len(rules.FLOWER_BASES))):
                if bid in self._g410_seen:
                    continue
                self._g410_seen.add(bid)
                offender = rec["kind"].split("_")[1]
                victim = "blue" if offender == "red" else "red"
                self.score.add_foul(victim, float(w.time), self.clock.phase,
                                    True, "G410 NECTAR in FLOWER before T-60")

    # -----------------------------------------------------------------
    def _check_tips(self, phase: Optional[str] = None) -> None:
        # 边界步/换场中落定的球仍按 AUTO / TELEOP 记账，避免落入 TRANSITION/FINISHED 被丢分
        ph = phase or self.clock.phase
        if ph == "TRANSITION":
            ph = "AUTO"
        elif ph == "FINISHED":
            ph = "TELEOP"
        for alliance in ("red", "blue"):
            now = int(self.world._tips[alliance])
            if now > self._prev_tips[alliance]:
                for _ in range(now - self._prev_tips[alliance]):
                    self.score.add_tip(alliance, self.world.time, ph)
                self._prev_tips[alliance] = now

    def _score_auto(self) -> None:
        """AUTO 结束：LEAVE 与 AUTO PARK（10.5 评估时机 F）。"""
        self._auto_scored = True
        w = self.world
        for key, rob in w.robots.items():
            p = w.data.xpos[rob.body]
            xy = (float(p[0]), float(p[1]))
            if not rules.robot_touching_wall(xy):
                self.score.add_leave(rob.alliance, self.clock.t)
            if rules.robot_park(xy, rob.alliance):
                self.score.add_park(rob.alliance, self.clock.t, "AUTO")

    def _finish_auto(self) -> None:
        """AUTO-only 模式：30 s 结算完就停，不跑换场 / TELEOP。"""
        self.finished = True
        self.world.controller = None
        self.world.data.xfrc_applied[:] = 0.0
        self.final = self.result()

    def _finish(self) -> None:
        self.finished = True
        w = self.world
        t = float(w.time)
        # CELL 残留（10.5.1）
        for alliance in ("red", "blue"):
            up = w.up_cell_index(alliance)
            n = sum(1 for bid, rec in w.elements.items()
                    if not rec["carried"] and not rec["disabled"]
                    and w._inside_cell(alliance, bid, up))
            if n:
                self.score.add_remnant(alliance, n, t, "TELEOP")
        # FLOWER（10.5.2）：ownership / bottom nectar
        balls = [{"kind": rec["kind"],
                  "pos": (float(w.data.xpos[bid][0]), float(w.data.xpos[bid][1]),
                          float(w.data.xpos[bid][2]))}
                 for bid, rec in w.elements.items()
                 if not rec["carried"] and not rec["disabled"]]
        for idx in range(len(rules.FLOWER_BASES)):
            tally = rules.tally_flower(idx, balls)
            if tally.owner is not None:
                self.score.add_flower(tally, t)
        # GARDEN（10.5.3）：球只要部分在区域内
        for alliance in ("red", "blue"):
            n = rules.tally_garden(alliance, balls)
            if n:
                self.score.add_garden(alliance, n, t)
        # TELEOP PARK（10.5.4）
        for key, rob in w.robots.items():
            p = w.data.xpos[rob.body]
            xy = (float(p[0]), float(p[1]))
            if rules.robot_park(xy, rob.alliance):
                self.score.add_park(rob.alliance, t, "TELEOP")
        # 停手，让 GUI 里车慢慢停下
        self.world.controller = None
        self.world.data.xfrc_applied[:] = 0.0
        self.final = self.result()

    # -----------------------------------------------------------------
    def observe(self) -> Observation:
        w = self.world
        robots: Dict[str, RobotObs] = {}
        for key, r in w.robots.items():
            p = w.data.xpos[r.body]
            robots[key] = RobotObs(
                key=key, alliance=r.alliance, x=float(p[0]), y=float(p[1]),
                yaw=float(w.robot_yaw(key)), carried=len(r.carried),
                carrying=tuple(w.elements[b]["kind"] for b in r.carried),
                cooldown=float(r.cooldown),
            )
        hives: Dict[str, HiveObs] = {}
        for alliance in ("red", "blue"):
            up = w.up_cell_index(alliance)
            cell = w._cell_world_centers(alliance)[up]
            load = 0.0
            for bid, rec in w.elements.items():
                if rec["carried"] or rec["disabled"]:
                    continue
                if w._inside_cell(alliance, bid, up, strict=True):
                    load += float(rec["mass"])
            mouth = w.mouth_world_point(alliance, up)
            s0 = w._pick_stance(alliance, cell, prefer_dx=-0.32)
            s1 = w._pick_stance(alliance, cell, prefer_dx=+0.32)
            if alliance == "blue":
                # 180° 对称修正（2026-12-02）：prefer_dx=−0.32 的站位旋转后
                # 对应蓝方的 prefer_dx=+0.32。蓝方车序 C/D 与红方 A/B 镜像，
                # 所以蓝方必须交换两个站位，C 才拿到「外侧」那条干净路径；
                # 否则蓝队第一台车要穿蜂箱绕行，红队第一台车却一路畅通，
                # AUTO 阶段红队每场早翻 ~2 s。
                s0, s1 = s1, s0
            if math.hypot(s0[0] - s1[0], s0[1] - s1[1]) < 0.25:
                shift = 0.5 if alliance == "red" else -0.5
                cand = (max(-1.42, min(1.42, s0[0] + shift)), s0[1])
                nf = w.occ.nearest_free(cand[0], cand[1], max_r=1.0)
                s1 = (float(nf[0]), float(nf[1])) if nf is not None else cand
            hives[alliance] = HiveObs(
                alliance=alliance, up_cell=up,
                load_g=load * 1000.0,
                tipping=w.tipping[alliance]["state"] == "tipping",
                tips=int(w._tips[alliance]),
                mouth_xy=(float(mouth[0]), float(mouth[1])),
                stances=(tuple(s0), tuple(s1)),
            )
        balls = []
        for bid, rec in w.elements.items():
            if rec["carried"] or rec["disabled"]:
                continue
            p = w.data.xpos[bid]
            # 机器人到不了的球不进观测：在 CELL 里的（花蜜开局/翻完没倒出的）、
            # 以及远离任何空闲格的（花筒内部）。
            # 2026-12-03 修：这里原来用 occ.free（格子必须本身空闲），
            # 把贴着 HIVE 倒下、或落在花园边上的球整批过滤掉 ——
            # 实测开局 40 个自由球只有 2 个可见，25–35 个长期不可见，
            # 球经济因此崩塌（策略 78% 的时间看不到任何可捡球）。
            # 正确判据是「吸球半径内有没有空闲格」。
            if not w.occ.reach(float(p[0]), float(p[1]), 0.38):
                continue
            if any(w._inside_cell(a, bid, idx)
                   for a in ("red", "blue") for idx in (0, 1)):
                continue
            # 花里的球不能从顶部捡（9.7 只允许从底部取 POLLEN）
            if any(rules.ball_in_flower_volume(float(p[0]), float(p[1]),
                                               float(p[2]), fi)
                   for fi in range(len(rules.FLOWER_BASES))):
                continue
            balls.append(BallObs(bid, rec["kind"], float(p[0]), float(p[1])))
        balls = tuple(balls)
        all_balls = [{"kind": rec["kind"],
                      "pos": (float(w.data.xpos[bid][0]), float(w.data.xpos[bid][1]),
                              float(w.data.xpos[bid][2]))}
                     for bid, rec in w.elements.items()
                     if not rec["carried"] and not rec["disabled"]]
        flowers = []
        for idx, (ox, oy) in enumerate(rules.FLOWER_OPENINGS):
            tally = rules.tally_flower(idx, all_balls)
            flowers.append(FlowerObs(idx, float(ox), float(oy),
                                     tally.count, tally.owner or ""))
        return Observation(
            time=float(self.world.time), phase=self.clock.phase,
            remaining=self.clock.remaining, robots=robots, hives=hives,
            balls=balls, flowers=tuple(flowers),
            scores={a: self.score.total(a) for a in ("red", "blue")},
        )

    # -----------------------------------------------------------------
    # -----------------------------------------------------------------
    def auto_result(self) -> dict:
        """AUTO 阶段报告：只统计 AUTO 阶段能得分的项（LEAVE / PARK / TIP）。

        FLOWER / GARDEN / CELL 残留是 TELEOP 或赛末结算，AUTO 模式下不计。
        """
        alliance = (self.auto_alliance
                    or getattr(self.auto_policy, "alliance", None) or "red")
        auto_events = [e.as_dict() for e in self.score.events if e.phase == "AUTO"]
        mine = [e for e in auto_events if e["alliance"] == alliance]
        leave = sum(1 for e in mine if e["kind"] == "leave")
        park = sum(1 for e in mine if e["kind"] == "park")
        tips = sum(1 for e in mine if e["kind"] == "tip")
        tip_points = sum(e["points"] for e in mine if e["kind"] == "tip")
        leave_points = sum(e["points"] for e in mine if e["kind"] == "leave")
        park_points = sum(e["points"] for e in mine if e["kind"] == "park")

        errors: list = []
        snapshot = None
        if self.auto_policy is not None and hasattr(self.auto_policy, "snapshot"):
            snapshot = self.auto_policy.snapshot()
            for key, info in snapshot.get("robots", {}).items():
                if info.get("error"):
                    errors.append({"robot": key, "message": info["error"]})

        return {
            "ok": not errors,
            "file": getattr(getattr(self.auto_policy, "program", None),
                            "source", ""),
            "program": getattr(getattr(self.auto_policy, "program", None),
                               "name", ""),
            "fingerprint": (snapshot or {}).get("fingerprint", ""),
            "seed": self.seed,
            "alliance": alliance,
            "mode": "auto_only" if self.auto_only else "full",
            "auto_time_s": round(float(self.clock.t), 2),
            "auto_points": leave_points + park_points + tip_points,
            "breakdown": {
                "leave": leave,
                "leave_points": leave_points,
                "park": park,
                "park_points": park_points,
                "tips": tips,
                "tip_points": tip_points,
            },
            "events": auto_events,
            "errors": errors,
            "steps": (snapshot or {}).get("robots", {}),
            "program_events": (snapshot or {}).get("events", []),
        }

    def result(self) -> dict:
        s = self.score.summary()
        red, blue = s["red"], s["blue"]
        if red["score"] > blue["score"]:
            winner = "red"
        elif blue["score"] > red["score"]:
            winner = "blue"
        else:
            winner = "tie"
        red["rp"] = rules.ranking_points(red["leave_park"], red["tips"],
                                         winner == "red", winner == "tie")
        blue["rp"] = rules.ranking_points(blue["leave_park"], blue["tips"],
                                          winner == "blue", winner == "tie")
        return {
            "seed": self.seed,
            "mode": self.mode,
            "phase": self.clock.phase,
            "time": round(float(self.world.time), 3),
            "red": red,
            "blue": blue,
            "winner": winner,
            "events": self.score.as_list(),
            "robots": {
                key: {"carried": len(r.carried),
                      "pos": [round(float(v), 3) for v in self.world.data.xpos[r.body]]}
                for key, r in self.world.robots.items()
            },
        }

    def close(self) -> None:
        self.world.close()
