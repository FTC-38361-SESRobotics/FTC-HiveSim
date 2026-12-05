"""把策略动作变成 MuJoCo 控制量：A* 路径跟踪、吸球、解析弹道投篮。

设计取舍（与方案一致）：
  · 移动是真实物理（体坐标速度环力控 + 纯跟踪）。
  · 吸球是"运动学吸附"：球进入 0.38 m 且车位未满 4 个就贴到车上并关闭碰撞，
    与真机 intake 的抽象一致，也避免球在车体内产生人造互穿。
  · 投篮是解析弹道（和沙盒 `drop()` 同一套解算），不是飞轮物理；
    参数集中在文件顶部，Phase 4 可整体替换为真飞轮。
"""
from __future__ import annotations

import math
from typing import Dict, Optional, Tuple

import numpy as np

from biobuzz_sim.physics.nav import pure_pursuit

from . import rules
from .actions import Action

PICKUP_R = 0.38            # m，吸球半径
STANCE_TOL = 0.30          # m，允许开火的站位误差
AIM_TOL_DEG = 9.0          # 朝向误差
FIRE_INTERVAL = 0.62       # s，同联盟两车共用的出手间隔（防止格口抢球）
SHOT_PITCH_DEG = 70.0
SHOT_SPEED_MIN, SHOT_SPEED_MAX = 2.0, 9.0
AIM_SIGMA_DEG = 0.8        # 出手方向散布（标定值，可按队伍命中率改）


class RobotExecutor:
    def __init__(self, world, key: str, rng: np.random.Generator,
                 shot_gate: Dict[str, float]):
        self.world = world
        self.key = key
        self.robot = world.robots[key]
        self.alliance = self.robot.alliance
        self.rng = rng
        self.shot_gate = shot_gate
        self.action: Action = Action()
        self.path: list = []
        self.goal: Optional[Tuple[float, float]] = None
        self.replan_t = 0.0
        self.stuck_t = 0.0
        self.recover_t = 0.0
        self.prog_t = 0.0
        self.prog_pos: Optional[Tuple[float, float]] = None
        self.slot = 0
        self.shots = 0
        self.pickup_accum = 0.0
        self.speed = 0.0
        self.next_place = 0.0

    # ------------------------------------------------ 接口
    def set_action(self, action: Action) -> None:
        if action.kind != self.action.kind or action.target != self.action.target \
                or action.ball != self.action.ball:
            self.path = []
            self.goal = None
        self.action = action

    def update(self, dt: float) -> None:
        w, r, a = self.world, self.robot, self.action
        pos = w.data.xpos[r.body]
        p2 = (float(pos[0]), float(pos[1]))
        # 吸球 10 Hz 足够（240 Hz × 56 球 × 4 车会白烧 1 ms/步）
        self.pickup_accum += dt
        if self.pickup_accum >= 0.10:
            self.pickup_accum = 0.0
            self._try_pickup()

        # 投篮：到站位 + 对准才出手；没到就先开过去
        if a.kind == "shoot":
            stance = a.target
            if stance is not None:
                dist = math.hypot(p2[0] - stance[0], p2[1] - stance[1])
                err = self._aim_error()
                if dist < STANCE_TOL:
                    if abs(err) < math.radians(AIM_TOL_DEG):
                        self._stop()
                        self._maybe_fire()
                    else:
                        self._stop(turn=err)
                    return

        if a.kind == "flower" and a.target is not None:
            dist = math.hypot(p2[0] - a.target[0], p2[1] - a.target[1])
            if dist > 0.62:
                self._drive_to(a.target, dt)
            else:
                self._stop(turn=self._ang_to(a.target))
                self._maybe_place_flower(a.target)
            return

        if a.kind == "garden" and a.target is not None:
            dist = math.hypot(p2[0] - a.target[0], p2[1] - a.target[1])
            if dist > 0.18:
                self._drive_to(a.target, dt)
            else:
                self._stop()
                self._maybe_place_garden(a.target)
            return

        if a.kind == "park" and a.target is not None:
            dist = math.hypot(p2[0] - a.target[0], p2[1] - a.target[1])
            if dist > 0.12:
                self._drive_to(a.target, dt)
            else:
                self._stop()
            return

        if a.kind == "hold" and a.target is not None:
            dist = math.hypot(p2[0] - a.target[0], p2[1] - a.target[1])
            if dist < STANCE_TOL:
                self._stop(turn=self._aim_error())
                return

        target = self._target_xy()
        if target is None:
            self._stop()
            return
        dist = math.hypot(p2[0] - target[0], p2[1] - target[1])
        if a.kind == "collect" and a.ball is not None:
            if self._ball_pos(a.ball) is None:
                self._stop()
                return
            if dist < 0.30:
                self._stop()
                return
        elif dist < 0.22:
            self._stop()
            return
        self._drive_to(target, dt)

    # ------------------------------------------------ 吸球 / 投篮
    def _try_pickup(self) -> None:
        w, r = self.world, self.robot
        limit = int(r.cfg.control_limit)
        if len(r.carried) >= limit:
            return
        p = w.data.xpos[r.body]
        best, bd = None, PICKUP_R ** 2
        for bid, rec in w.elements.items():
            if rec["carried"] or rec["disabled"]:
                continue
            # G408：不得 CONTROL 对手的 NECTAR
            if rec["kind"].startswith("NECTAR_") and rec["kind"] != f"NECTAR_{self.alliance}":
                continue
            # 最后 60 s 前不捡 NECTAR：留给花（G410 前放花只值 2 分/个，还要吃犯规）
            if (rec["kind"].startswith("NECTAR_")
                    and w.time < rules.TOTAL_S - rules.NECTAR_UNLOCK_REMAINING_S):
                continue
            if rec.get("no_pick_until", 0.0) > w.time:
                continue
            bp = w.data.xpos[bid]
            if any(rules.ball_in_flower_volume(float(bp[0]), float(bp[1]),
                                               float(bp[2]), fi)
                   for fi in range(len(rules.FLOWER_BASES))):
                continue
            d2 = (bp[0] - p[0]) ** 2 + (bp[1] - p[1]) ** 2
            if d2 < bd and bp[2] < p[2] + 0.6:
                best, bd = bid, d2
        if best is None:
            return
        rec = w.elements[best]
        rec["carried"] = True
        rec["initial"] = False
        r.carried.append(best)
        w.set_ball_active(best, False)
        w.set_ball_visible(best, False)

    def _maybe_fire(self) -> bool:
        w, r = self.world, self.robot
        if not r.carried:
            return False
        if w.time < self.shot_gate[self.alliance]:
            return False
        if not self._fire_one():
            return False
        self.shot_gate[self.alliance] = w.time + FIRE_INTERVAL
        return True

    def _fire_one(self) -> bool:
        w, r = self.world, self.robot
        bid = r.carried.pop(0)
        rec = w.elements[bid]
        pos = w.data.xpos[r.body]
        aim_point = self._aim_point()
        horiz = aim_point[:2] - pos[:2]
        dh = float(np.linalg.norm(horiz))
        if dh < 1e-3:
            r.carried.insert(0, bid)
            return False
        dirn = horiz / dh
        start = np.array([pos[0] + 0.30 * dirn[0],
                          pos[1] + 0.30 * dirn[1],
                          0.46 + 0.03 * (self.slot % 2)])
        h = float(aim_point[2] - start[2])
        pitch = math.radians(SHOT_PITCH_DEG)
        denom = dh * math.tan(pitch) - h
        if denom <= 0.02:
            pitch = math.radians(55.0)
            denom = dh * math.tan(pitch) - h
        tflight = math.sqrt(max(0.02, 2.0 * denom / 9.81))
        speed = dh / (tflight * math.cos(pitch))
        speed = min(max(speed, SHOT_SPEED_MIN), SHOT_SPEED_MAX)
        ang = math.atan2(dirn[1], dirn[0]) + math.radians(
            float(self.rng.normal(0.0, AIM_SIGMA_DEG)))
        vel = np.array([math.cos(pitch) * speed * math.cos(ang),
                        math.cos(pitch) * speed * math.sin(ang),
                        math.sin(pitch) * speed])

        qa = w._qpos_adr(bid)
        va = w._qvel_adr(bid)
        w.data.qpos[qa:qa + 3] = start
        w.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        w.data.qvel[va:va + 6] = [float(vel[0]), float(vel[1]), float(vel[2]),
                                 0.0, 0.0, 0.0]
        rec["carried"] = False
        rec["disabled"] = False
        rec["initial"] = False
        rec["no_pick_until"] = w.time + 1.4
        w.set_ball_active(bid, True)
        w.set_ball_visible(bid, True)
        self.slot = (self.slot + 1) % 4
        self.shots += 1
        return True

    # ------------------------------------------------ 几何
    def _mouth_world(self) -> np.ndarray:
        w = self.world
        up = w.up_cell_index(self.alliance)
        return w.mouth_world_point(self.alliance, up)

    def _aim_point(self) -> np.ndarray:
        """格口中心往里 5 cm、压低 4 cm —— 球以向下姿态落进格子。"""
        w = self.world
        up = w.up_cell_index(self.alliance)
        axis = w.mouth_dir_world(self.alliance, up)
        return self._mouth_world() - axis * 0.05

    def _aim_error(self) -> float:
        pos = self.world.data.xpos[self.robot.body]
        mouth = self._mouth_world()
        ang = math.atan2(mouth[1] - pos[1], mouth[0] - pos[0])
        err = (ang - self.world.robot_yaw(self.key) + math.pi) % (2 * math.pi) - math.pi
        return float(err)

    def _ball_pos(self, bid: int) -> Optional[np.ndarray]:
        rec = self.world.elements.get(bid)
        if rec is None or rec["carried"] or rec["disabled"]:
            return None
        return self.world.data.xpos[bid].copy()

    def _target_xy(self) -> Optional[Tuple[float, float]]:
        a = self.action
        if a.kind in ("shoot", "hold", "goto"):
            return a.target
        if a.kind == "collect" and a.ball is not None:
            p = self._ball_pos(a.ball)
            if p is not None:
                return (float(p[0]), float(p[1]))
        return None

    # ------------------------------------------------ 运动
    def _other_robot_cells(self):
        """其它机器人的占位栅格（A* 避开它们）。

        2026-12-02 修的坑：A* 只看静态占用图，不知道队友/对手在哪。
        两台车同去发射区时，后面的车会直直开进前车的车身 → 被挡板顶住 →
        触发 0.7 s 倒车恢复 → 反复重规划，十秒都到不了站位。
        之前是靠「站位每 tick 抖动 ±1 cm」让路径碰巧每次不同才混过去的，
        站位修稳定之后这个缺陷就暴露了。现在把其它车体半径内的格子
        临时标成障碍，A* 会自己绕开。
        """
        w = self.world
        cells = set()
        r_clear = 0.28        # 挡板外沿 0.2286 m + 余量
        for key, other in w.robots.items():
            if key == self.key:
                continue
            p = w.data.xpos[other.body]
            i0, j0 = w.occ.to_cell(p[0] - r_clear, p[1] - r_clear)
            i1, j1 = w.occ.to_cell(p[0] + r_clear, p[1] + r_clear)
            n = w.occ.n
            for i in range(max(0, i0), min(n, i1 + 1)):
                for j in range(max(0, j0), min(n, j1 + 1)):
                    cells.add((i, j))
        return cells

    def _clamp_goal(self, target: Tuple[float, float]) -> Tuple[float, float]:
        """把目标收进场地内并落到空闲栅格，避免直冲墙角。"""
        from . import rules
        lim = rules.FIELD_HALF_M - rules.ROBOT_HALF_M - 0.12
        x = float(np.clip(target[0], -lim, lim))
        y = float(np.clip(target[1], -lim, lim))
        nf = self.world.occ.nearest_free(x, y, max_r=1.2)
        return (float(nf[0]), float(nf[1])) if nf is not None else (x, y)

    def _drive_to(self, target: Tuple[float, float], dt: float) -> None:
        w, r = self.world, self.robot
        pos = w.data.xpos[r.body]
        p2 = (float(pos[0]), float(pos[1]))
        yaw = w.robot_yaw(self.key)
        goal = self._clamp_goal(target)

        # 卡住恢复：贴墙时朝场心开，否则倒车；再重新规划
        if self.recover_t > 0.0:
            self.recover_t -= dt
            outward = math.hypot(p2[0], p2[1])
            if outward > 1.15:
                inward = math.atan2(-p2[1], -p2[0])
                err = (inward - yaw + math.pi) % (2 * math.pi) - math.pi
                if abs(err) > 0.55:
                    w._apply_mecanum(r, 0.0, 0.0, 3.5 if err > 0 else -3.5)
                else:
                    w._apply_mecanum(r, 0.75, 0.0,
                                     float(np.clip(3.0 * err, -2.0, 2.0)))
            else:
                w._apply_mecanum(r, -0.75, 0.0, 0.0)
            return

        self.replan_t -= dt
        changed = (self.goal is None
                   or math.hypot(goal[0] - self.goal[0],
                                 goal[1] - self.goal[1]) > 0.25)
        if changed or self.replan_t <= 0 or not self.path:
            path = w.occ.astar(p2, goal, extra_blocked=self._other_robot_cells())
            # 不做平滑：平滑会切角穿过 HIVE 框架/花。
            # A* 失败时落到最近空闲格，绝不用原始墙角坐标硬开。
            if path:
                self.path = list(path)
            else:
                fb = w.occ.nearest_free(goal[0], goal[1], max_r=1.5) or goal
                self.path = [fb]
            self.goal = goal
            self.replan_t = 1.2
        want = pure_pursuit(self.path, p2, lookahead=0.30)
        if want is None:
            self._stop()
            return
        wanted = np.array([want[0] - p2[0], want[1] - p2[1]])
        dist = float(np.linalg.norm(wanted))
        if dist < 1e-3:
            self._stop()
            return
        speed = min(r.cfg.max_speed_m_s, 1.15)
        v = wanted / dist * speed
        # 车辆互斥（物理上车-车不互撞，靠软件保持距离）
        for other in w.robots.values():
            if other.key == self.key:
                continue
            q = w.data.xpos[other.body]
            away = np.array([p2[0] - q[0], p2[1] - q[1]])
            dd = float(np.linalg.norm(away))
            if 1e-3 < dd < 0.75:
                v = v + away / dd * (0.75 - dd) * 2.0
        sp = float(np.linalg.norm(v))
        if sp > 1.35:
            v = v / sp * 1.35

        # 球轮不能横移：大偏角先转；中等偏角边爬边转，避免原地空转
        heading = math.atan2(v[1], v[0])
        err = (heading - yaw + math.pi) % (2 * math.pi) - math.pi
        goal_dist = math.hypot(goal[0] - p2[0], goal[1] - p2[1])
        if abs(err) > 0.85:
            crawl = 0.12 if goal_dist > 0.45 else 0.0
            w._apply_mecanum(r, crawl, 0.0, 4.0 if err > 0 else -4.0)
        else:
            scale = max(0.0, math.cos(err))
            if abs(err) > 0.45:
                scale *= 0.45          # 中等偏角慢爬，减少打转
            target_vx = float(np.linalg.norm(v)) * scale
            if target_vx >= self.speed:
                self.speed = min(target_vx, self.speed + 2.5 * dt)
            else:
                self.speed = max(target_vx, self.speed - 4.0 * dt)
            w._apply_mecanum(r, self.speed, 0.0,
                             float(np.clip(5.0 * err, -3.5, 3.5)))

        adr = w._qvel_adr(r.body)
        spd = float(np.linalg.norm(w.data.qvel[adr:adr + 2]))
        if spd < 0.05:
            self.stuck_t += dt
        else:
            self.stuck_t = 0.0
        # 速度可能被轮子空转骗过，再按"1 s 内实际位移"判一次
        self.prog_t += dt
        if self.prog_pos is None:
            self.prog_pos = p2
        elif self.prog_t >= 1.0:
            moved = math.hypot(p2[0] - self.prog_pos[0], p2[1] - self.prog_pos[1])
            if moved < 0.10:
                self.stuck_t = max(self.stuck_t, 1.0)
            self.prog_pos = p2
            self.prog_t = 0.0
        if self.stuck_t > 0.8:
            self.recover_t = 0.85
            self.path = []
            self.goal = None
            self.replan_t = 0.0
            self.stuck_t = 0.0
            self.prog_pos = None
            self.prog_t = 0.0


    # ------------------------------------------------ 放花 / 停车
    def _ang_to(self, point) -> float:
        pos = self.world.data.xpos[self.robot.body]
        ang = math.atan2(point[1] - pos[1], point[0] - pos[0])
        err = (ang - self.world.robot_yaw(self.key) + math.pi) % (2 * math.pi) - math.pi
        return float(err)

    def _maybe_place_flower(self, opening) -> bool:
        """把球从花口上方放下（运动学放置，和吸球同一层抽象）。"""
        w, r = self.world, self.robot
        if not r.carried or w.time < self.next_place:
            return False
        # 优先放 NECTAR（T-60 后才有意义；pollen 放进去只占位）
        pick = next((i for i, b in enumerate(r.carried)
                     if "NECTAR" in str(w.elements[b]["kind"])), 0)
        bid = r.carried.pop(pick)
        qa, va = w._qpos_adr(bid), w._qvel_adr(bid)
        # 放到花筒里现有球的顶上（零速），而不是从 0.72 m 掉下来把球堆砸乱
        zs = []
        for ob, orec in w.elements.items():
            if ob == bid or orec["carried"] or orec["disabled"]:
                continue
            p = w.data.xpos[ob]
            if ((p[0] - opening[0]) ** 2 + (p[1] - opening[1]) ** 2) < 0.07 ** 2 \
                    and 0.0 < p[2] < 0.70:
                zs.append(float(p[2]))
        z = min(0.60, (max(zs) + 0.073) if zs else 0.33)
        w.data.qpos[qa:qa + 3] = [opening[0], opening[1], z]
        w.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        w.data.qvel[va:va + 6] = 0.0
        rec = w.elements[bid]
        rec["carried"] = False
        rec["disabled"] = False
        rec["initial"] = False
        rec["no_pick_until"] = w.time + 2.0
        w.set_ball_active(bid, True)
        w.set_ball_visible(bid, True)
        self.next_place = w.time + 0.55
        return True


    def _maybe_place_garden(self, target) -> bool:
        """把 POLLEN 放进本联盟 GARDEN（运动学放置，1 分/个）。"""
        w, r = self.world, self.robot
        if w.time < self.next_place:
            return False
        pick = next((i for i, b in enumerate(r.carried)
                     if w.elements[b]["kind"] == "POLLEN"), None)
        if pick is None:
            return False
        bid = r.carried.pop(pick)
        qa, va = w._qpos_adr(bid), w._qvel_adr(bid)
        # 在花园长度方向错开摆，避免叠在同一个点
        slot = (len([b for b in w.elements if not w.elements[b]["carried"]
                     and not w.elements[b]["disabled"]]) % 3) - 1
        w.data.qpos[qa:qa + 3] = [target[0] + 0.12 * slot, target[1], 0.18]
        w.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        w.data.qvel[va:va + 6] = 0.0
        rec = w.elements[bid]
        rec["carried"] = False
        rec["disabled"] = False
        rec["initial"] = False
        rec["no_pick_until"] = w.time + 2.0
        w.set_ball_active(bid, True)
        w.set_ball_visible(bid, True)
        self.next_place = w.time + 0.5
        return True

    def _stop(self, turn: float = 0.0) -> None:
        self.speed = 0.0
        # 死区 + 降低增益，避免对准时左右打摆
        if abs(turn) < math.radians(2.5):
            turn = 0.0
        wz = float(np.clip(4.5 * turn, -3.2, 3.2))
        self.world._apply_mecanum(self.robot, 0.0, 0.0, wz)
