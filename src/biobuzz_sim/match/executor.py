"""把策略动作变成 MuJoCo 控制量：A* 路径跟踪、吸球、解析弹道投篮。

设计取舍（与方案一致）：
  · 移动是真实物理（体坐标速度环力控 + 纯跟踪）。
  · 吸球是"运动学吸附"：仅车头 intake 口矩形内、且车位未满 4 个才贴到车上并关碰撞，
    侧碰/尾碰不吸；避免球在车体内人造互穿。
  · 投篮：解析弹道求 (pitch, speed)，出球速度受飞轮实际转速限制
    （ω→v 查表 + 一阶爬升在 MjMatch._update_flywheels）。
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

import numpy as np

from biobuzz_sim.physics.nav import pure_pursuit
from biobuzz_sim.physics.robot_model import FLYWHEEL_R

from . import rules
from .actions import Action

# 仅车头 intake 口可吸：机体系 +x 前向矩形（不是全向碰到就吸）
INTAKE_X0 = 0.12           # m，口后方（太近算车身侧面）
INTAKE_X1 = 0.38           # m，口前方
INTAKE_HALF_Y = 0.14       # m，口半宽
INTAKE_Z_MAX = 0.28        # m，相对车体高度上限
STANCE_TOL = 0.30          # m，允许开火的站位误差
AIM_TOL_DEG = 9.0          # 朝向误差
FIRE_INTERVAL = 0.62       # s，同联盟两车共用的出手间隔（防止格口抢球）
SHOT_PITCH_DEG = 66.0      # 默认仰角；58° 会砸在格口地板外沿，65°+ 才进格
SHOT_SPEED_MIN, SHOT_SPEED_MAX = 3.2, 11.0
AIM_SIGMA_DEG = 0.12       # 仅 AI 轻微散布；人手炮台为 0
PICKUP_R = 0.5 * (INTAKE_X0 + INTAKE_X1)
FLY_RPM_K, FLY_RPM_B = 32.0, 48.0
LAUNCH_Z_BODY = 0.172
LAUNCH_FORWARD = 0.06
FLY_ETA = 0.62
# 出手几何门控：太近/侧向/弧线打不进格口 → 拒投
SHOT_DH_MIN = 0.80         # 发射点到格口水平距下限
SHOT_DH_MAX = 2.60
SHOT_APPROACH_DOT = 0.55   # 朝向与格口外法向夹角 cos
SHOT_ARC_TOL = 0.16        # 弧线最近点到瞄准点容差 (m)
# AI：必须靠近站位才出手（禁止半场乱投）
AI_FIRE_AIM_DEG = 10.0


def _clamp(v: float, lo: float, hi: float) -> float:
    v = float(v)
    return lo if v < lo else (hi if v > hi else v)


def solve_shot(dh: float, h: float,
               g: float = 9.81) -> Optional[Tuple[float, float]]:
    """水平距 dh、升高 h → (pitch_rad, speed)；无可行解则 None。

    只用真实 dh（不做虚拟加距）。优先 64–68°：更低仰角会撞格口地板外沿。
    """
    dh = float(dh)
    h = float(h)
    if dh < SHOT_DH_MIN - 1e-6 or dh > SHOT_DH_MAX + 1e-6:
        return None
    best = None
    for deg in range(54, 72):
        th = math.radians(float(deg))
        denom = dh * math.tan(th) - h
        if denom < 0.10:
            continue
        cos2 = math.cos(th) ** 2
        if cos2 < 1e-6:
            continue
        v2 = (g * dh * dh) / (2.0 * denom * cos2)
        if v2 <= 0.0:
            continue
        v = math.sqrt(v2)
        if v < SHOT_SPEED_MIN or v > SHOT_SPEED_MAX:
            continue
        z_apex = (v * math.sin(th)) ** 2 / (2.0 * g)
        # 偏好 66° 附近；惩罚过低仰角（撞唇）与过高（浪费）
        score = (abs(deg - 66.0) * 0.08 + abs(v - 5.6) * 0.05
                 + max(0.0, z_apex - h - 0.70) * 0.18
                 + max(0.0, 64.0 - deg) * 0.55)
        if best is None or score < best[0]:
            best = (score, th, v)
    if best is None:
        return None
    return best[1], best[2]


def simulate_arc(start: np.ndarray, pitch: float, speed: float,
                 dirn_xy: np.ndarray, dt: float = 0.02,
                 steps: int = 80
                 ) -> List[Tuple[float, float, float]]:
    cth, sth = math.cos(pitch), math.sin(pitch)
    vx = cth * speed * float(dirn_xy[0])
    vy = cth * speed * float(dirn_xy[1])
    vz = sth * speed
    x, y, z = float(start[0]), float(start[1]), float(start[2])
    pts: List[Tuple[float, float, float]] = []
    for _ in range(steps):
        pts.append((x, y, z))
        if z < 0.02 and vz < 0:
            break
        x += vx * dt
        y += vy * dt
        z += (vz - 0.5 * 9.81 * dt) * dt
        vz -= 9.81 * dt
    return pts


def arc_miss_to_aim(pts: List[Tuple[float, float, float]],
                    aim: np.ndarray) -> float:
    """弧线到瞄准点的最小距离（水平权重大于高度）。"""
    if not pts:
        return 1e9
    best = 1e9
    ax, ay, az = float(aim[0]), float(aim[1]), float(aim[2])
    for x, y, z in pts:
        d = math.hypot(x - ax, y - ay) + 0.45 * abs(z - az)
        if d < best:
            best = d
    return float(best)


def speed_to_fly_rpm(speed: float) -> float:
    """HUD / 估计用显示转速（非电机铭牌 RPM）。"""
    return float(FLY_RPM_K * float(speed) + FLY_RPM_B)


def fly_rpm_to_speed(rpm: float) -> float:
    return float(max(0.0, (float(rpm) - FLY_RPM_B) / FLY_RPM_K))


def flywheel_exit_speed(omega_rad_s: float,
                        wheel_r: float = FLYWHEEL_R,
                        eta: float = FLY_ETA) -> float:
    """飞轮角速度 → 出球速度上限（轮缘线速度 × 效率）。"""
    v = abs(float(omega_rad_s)) * float(wheel_r) * float(eta)
    return float(min(v, SHOT_SPEED_MAX))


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
        # 人手模式：None=AI 常吸；True/False=仅按住进球键才吸
        self.manual_intake: Optional[bool] = None
        self.human_locked: bool = False   # True 时忽略非 drive 动作
        self.turret: Dict[str, float] = {}
        self.turret_arc: List[Tuple[float, float, float]] = []

    # ------------------------------------------------ 接口
    def set_action(self, action: Action) -> None:
        if self.human_locked and action.kind != "drive":
            # 100% 人手：拒绝 collect/shoot/flower 自动驾驶
            action = Action("drive", vx=float(getattr(self.action, "vx", 0.0)),
                            vy=float(getattr(self.action, "vy", 0.0)),
                            wz=float(getattr(self.action, "wz", 0.0)))
        if action.kind != self.action.kind or action.target != self.action.target \
                or action.ball != self.action.ball \
                or action.direct != self.action.direct:
            self.path = []
            self.goal = None
            self.recover_t = 0.0
        self.action = action

    def update(self, dt: float) -> None:
        if getattr(self, "external_drive", False):
            if self.manual_intake is None or self.manual_intake:
                self._try_pickup()
            return
        w, r, a = self.world, self.robot, self.action
        pos = w.data.xpos[r.body]
        p2 = (float(pos[0]), float(pos[1]))
        # AI 常吸；人手仅按住 J/SHIFT 时在车头口吸
        if self.manual_intake is None or self.manual_intake:
            self._try_pickup()

        # 玩家速度指令：直接机体系驱动，不做 A*
        if a.kind == "drive" or self.human_locked:
            self.path = []
            self.goal = None
            if a.kind != "drive":
                a = Action("drive", vx=0.0, vy=0.0, wz=0.0)
                self.action = a
            w._apply_mecanum(r, float(a.vx), float(a.vy), float(a.wz), dt=dt)
            return

        # AUTO 直线：只许原地转向，对准后只许前进，禁止侧移/倒车/A*
        if a.direct and a.kind == "goto" and a.target is not None:
            self._drive_direct(a.target, dt)
            return
        if a.direct and a.kind == "shoot":
            err = self._aim_error()
            sol = self.compute_turret()
            # 这个位置已经能进格：只转向、发射，不要再往站位上挤
            if float(sol.get("ok", 0.0)) > 0.5:
                self._stop(turn=err, dt=dt)
                if abs(err) < math.radians(AI_FIRE_AIM_DEG):
                    self._maybe_fire()
                return
            if a.target is not None:
                pos = self.world.data.xpos[self.robot.body]
                if math.hypot(float(pos[0]) - a.target[0],
                              float(pos[1]) - a.target[1]) > 0.28:
                    self._drive_direct(a.target, dt)
                    return
            self._stop(turn=err, dt=dt)
            return
        if a.kind == "idle" or (a.direct and a.kind not in ("goto", "shoot")):
            self.path = []
            self.goal = None
            self._stop()
            return

        # 投篮：能进格且大致对准就出手；否则一直开到站位，不在半路停住空转
        if a.kind == "shoot":
            stance = a.target
            dist = (math.hypot(p2[0] - stance[0], p2[1] - stance[1])
                    if stance is not None else 99.0)
            if dist < 0.75:
                err = self._aim_error()
                if abs(err) < math.radians(AI_FIRE_AIM_DEG):
                    sol = self.compute_turret()
                    if float(sol.get("ok", 0.0)) > 0.5:
                        self._stop(turn=err, dt=dt)
                        self._maybe_fire()
                        return
                if stance is not None and dist <= 0.22:
                    self._stop(turn=err, dt=dt)
                    return
            if stance is not None and dist > 0.22:
                self._drive_to(stance, dt)
                return
            if stance is not None:
                self._stop(turn=self._aim_error(), dt=dt)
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
            # GARDEN 贴墙角：_clamp_goal 后最近点约 0.31 m，0.18 永远不可达
            dist = math.hypot(p2[0] - a.target[0], p2[1] - a.target[1])
            if dist > 0.45:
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
    def _intake_body_xy(self, ball_xy) -> Tuple[float, float]:
        """球相对车体的 (前向 x, 左向 y)。"""
        w, r = self.world, self.robot
        p = w.data.xpos[r.body]
        yaw = (r.plane_yaw if r.plane_yaw_init else w.robot_yaw(self.key))
        dx = float(ball_xy[0]) - float(p[0])
        dy = float(ball_xy[1]) - float(p[1])
        c, s = math.cos(yaw), math.sin(yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def _in_front_intake(self, bp) -> bool:
        """只许车头 intake 口吸球：侧碰/尾碰不吸。"""
        bx, by = self._intake_body_xy(bp[:2])
        if bx < INTAKE_X0 or bx > INTAKE_X1:
            return False
        if abs(by) > INTAKE_HALF_Y:
            return False
        p = self.world.data.xpos[self.robot.body]
        return float(bp[2]) < float(p[2]) + INTAKE_Z_MAX

    def _try_pickup(self) -> None:
        w, r = self.world, self.robot
        limit = int(r.cfg.control_limit)
        if len(r.carried) >= limit:
            return
        best, bd = None, 1e9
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
            if any(rules.ball_in_flower_well(float(bp[0]), float(bp[1]),
                                             float(bp[2]), fi,
                                             radius=rules.POLLEN_R)
                   for fi in range(len(rules.FLOWER_BASES))):
                continue
            bx, by = self._intake_body_xy(bp[:2])
            if bx < INTAKE_X0 or bx > INTAKE_X1 or abs(by) > INTAKE_HALF_Y:
                continue
            if float(bp[2]) >= float(w.data.xpos[r.body][2]) + INTAKE_Z_MAX:
                continue
            # 口内优先吸更靠前的球
            score = -bx
            if score < bd:
                best, bd = bid, score
        if best is None:
            return
        rec = w.elements[best]
        rec["carried"] = True
        rec["initial"] = False
        r.carried.append(best)
        # 关碰撞防顶车；保持可见，贴在车顶料仓里
        w.set_ball_active(best, False)
        w.set_ball_visible(best, True)
        w._pin_carried_ball(r, best, len(r.carried) - 1)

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

    def force_fire(self, loose_deg: float = 25.0) -> bool:
        """FORCE FIRE：放宽对准门限直接出手（人机对战 X 键）。"""
        if not self.robot.carried:
            return False
        if self.world.time < self.shot_gate[self.alliance]:
            return False
        if abs(self._aim_error()) > math.radians(loose_deg):
            return False
        if not self._fire_one():
            return False
        self.shot_gate[self.alliance] = self.world.time + FIRE_INTERVAL
        return True

    def outtake_one(self) -> bool:
        """OUTTAKE：在车尾扔下一颗携带球。"""
        w, r = self.world, self.robot
        if not r.carried:
            return False
        bid = r.carried.pop()
        rec = w.elements[bid]
        pos = w.data.xpos[r.body]
        yaw = w._yaw_from_qpos(r)
        # 车后方 0.35 m 落地（夹在场地内，防止贴墙吐球出界）
        lim = rules.FIELD_HALF_M - 0.06
        drop = np.array([_clamp(float(pos[0]) - 0.35 * math.cos(yaw), -lim, lim),
                         _clamp(float(pos[1]) - 0.35 * math.sin(yaw), -lim, lim),
                         0.08])
        qa = w._qpos_adr(bid)
        va = w._qvel_adr(bid)
        w.data.qpos[qa:qa + 3] = drop
        w.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        w.data.qvel[va:va + 6] = 0.0
        rec["carried"] = False
        rec["disabled"] = False
        rec["initial"] = False
        rec["no_pick_until"] = w.time + 0.8
        w.set_ball_active(bid, True)
        w.set_ball_visible(bid, True)
        return True

    def _shot_start(self, dirn_xy: np.ndarray) -> np.ndarray:
        pos = self.world.data.xpos[self.robot.body]
        # 发射点高度固定：slot 微抖会改 dh/h → 每次解出不同速度，看起来像随机
        return np.array([pos[0] + LAUNCH_FORWARD * dirn_xy[0],
                         pos[1] + LAUNCH_FORWARD * dirn_xy[1],
                         float(pos[2]) + LAUNCH_Z_BODY])

    def _mouth_outward_xy(self) -> np.ndarray:
        w = self.world
        up = w.up_cell_index(self.alliance)
        axis = w.mouth_dir_world(self.alliance, up)
        v = np.array([float(axis[0]), float(axis[1])], dtype=float)
        n = float(np.linalg.norm(v))
        if n < 1e-6:
            return np.array([0.0, 1.0])
        return v / n

    def compute_turret(self) -> Dict[str, float]:
        """自动炮台：真实弹道 + 进格校验；打不进则 ok=0（不虚报）。"""
        w, r = self.world, self.robot
        empty = {"pitch": math.radians(SHOT_PITCH_DEG), "speed": 7.0,
                 "rpm": speed_to_fly_rpm(7.0), "dh": 0.0, "err_deg": 0.0,
                 "miss": 99.0, "ok": 0.0, "dir_x": 1.0, "dir_y": 0.0}
        if not r.carried:
            self.turret = empty
            self.turret_arc = []
            return self.turret
        aim = self._aim_point()
        pos = w.data.xpos[r.body]
        horiz = aim[:2] - pos[:2]
        dh_body = float(np.linalg.norm(horiz))
        if dh_body < 1e-3:
            self.turret = empty
            self.turret_arc = []
            return self.turret
        dirn = horiz / dh_body
        start = self._shot_start(dirn)
        dh = float(np.linalg.norm(aim[:2] - start[:2]))
        h = float(aim[2] - start[2])
        err = math.degrees(self._aim_error())
        # 必须在格口正前方扇区（从外往里投）
        outward = self._mouth_outward_xy()
        # 车在格口外侧：从车指向格口应与外法向相反
        approach = float(np.dot(-dirn, outward))
        solved = solve_shot(dh, h)
        if solved is None or approach < SHOT_APPROACH_DOT:
            self.turret = {**empty, "dh": float(dh), "err_deg": float(err),
                           "ok": 0.0, "dir_x": float(dirn[0]),
                           "dir_y": float(dirn[1])}
            self.turret_arc = []
            return self.turret
        pitch, speed = solved
        v_fly = flywheel_exit_speed(float(getattr(r, "fly_omega", 0.0)))
        pts = simulate_arc(start, pitch, speed, dirn)
        miss = arc_miss_to_aim(pts, aim)
        ok = 1.0 if miss <= SHOT_ARC_TOL else 0.0
        self.turret = {"pitch": float(pitch), "speed": float(speed),
                       "rpm": float(speed_to_fly_rpm(speed)),
                       "fly_omega": float(getattr(r, "fly_omega", 0.0)),
                       "v_fly": float(v_fly),
                       "dh": float(dh), "err_deg": float(err),
                       "miss": float(miss), "ok": float(ok),
                       "dir_x": float(dirn[0]), "dir_y": float(dirn[1])}
        self.turret_arc = pts if ok > 0.5 else []
        return self.turret

    def predict_shot_arc(self, n: int = 28, dt: float = 0.04,
                         yaw: Optional[float] = None
                         ) -> List[Tuple[float, float, float]]:
        """HUD 预瞄：与真实出手同一套解。"""
        self.compute_turret()
        return list(getattr(self, "turret_arc", []) or [])

    def _fire_one(self) -> bool:
        w, r = self.world, self.robot
        if not r.carried:
            return False
        # 先解弹道再出仓：避免 pop 后 carried 为空导致 ok=0
        sol = self.compute_turret()
        if float(sol.get("ok", 0.0)) < 0.5:
            return False
        dirn = np.array([sol["dir_x"], sol["dir_y"]], dtype=float)
        dn = float(np.linalg.norm(dirn))
        if dn < 1e-6:
            return False
        dirn = dirn / dn
        start = self._shot_start(dirn)
        pitch = float(sol["pitch"])
        speed = float(sol["speed"])
        v_cap = flywheel_exit_speed(float(getattr(r, "fly_omega", 0.0)))
        if v_cap < SHOT_SPEED_MIN * 0.55:
            return False
        speed = min(speed, max(v_cap, SHOT_SPEED_MIN * 0.55))
        # 人手：零散布；AI：极小散布（不再像随机）
        sig = 0.0 if self.human_locked else AIM_SIGMA_DEG
        ang = math.atan2(dirn[1], dirn[0])
        if sig > 1e-6:
            ang += math.radians(float(self.rng.normal(0.0, sig)))
        vel = np.array([math.cos(pitch) * speed * math.cos(ang),
                        math.cos(pitch) * speed * math.sin(ang),
                        math.sin(pitch) * speed])

        bid = r.carried.pop(0)
        rec = w.elements[bid]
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
        """格口内侧一点（沿开口法向深入），作为弹道落点。"""
        w = self.world
        up = w.up_cell_index(self.alliance)
        axis = w.mouth_dir_world(self.alliance, up)
        # 沿开口法向往里 8 cm；不再额外乱压 z（否则站位够不着）
        p = np.asarray(self._mouth_world(), dtype=float) - np.asarray(axis) * 0.08
        return p

    def _aim_error(self) -> float:
        """偏航误差：直接读 freejoint qpos 四元数（与 _stabilize_chassis 一致，
        且在外部直接写 qpos 瞬移朝向时也不会滞后）。"""
        w, r = self.world, self.robot
        pos = w.data.xpos[r.body]
        aim = self._aim_point()
        ang = math.atan2(aim[1] - pos[1], aim[0] - pos[0])
        yaw = w._yaw_from_qpos(r)
        err = (ang - yaw + math.pi) % (2 * math.pi) - math.pi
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

        把其它车体 + 前方预测占位标成障碍；目标侧再按车号偏航道，
        避免四车叠同一条线互撞。
        """
        w = self.world
        cells = set()
        r_clear = 0.38
        for key, other in w.robots.items():
            if key == self.key:
                continue
            p = w.data.xpos[other.body]
            self._stamp_disk(cells, float(p[0]), float(p[1]), r_clear)
            va = w._qvel_adr(other.body)
            vx = float(w.data.qvel[va])
            vy = float(w.data.qvel[va + 1])
            sp = math.hypot(vx, vy)
            if sp > 0.15:
                ux, uy = vx / sp, vy / sp
                for s in (0.25, 0.50, 0.75):
                    self._stamp_disk(cells, float(p[0]) + ux * s,
                                     float(p[1]) + uy * s, r_clear * 0.85)
        return cells

    def _stamp_disk(self, cells: set, x: float, y: float, r: float) -> None:
        w = self.world
        i0, j0 = w.occ.to_cell(x - r, y - r)
        i1, j1 = w.occ.to_cell(x + r, y + r)
        n = w.occ.n
        r2 = r * r
        for i in range(max(0, i0), min(n, i1 + 1)):
            for j in range(max(0, j0), min(n, j1 + 1)):
                cx, cy = w.occ.to_world(i, j)
                if (cx - x) ** 2 + (cy - y) ** 2 <= r2:
                    cells.add((i, j))

    def _lane_bias(self, target: Tuple[float, float]) -> Tuple[float, float]:
        """按车号给目标加侧向偏置，拆开重合线路（红蓝 180° 旋转对称）。"""
        sign = 1.0 if self.key in ("A", "D") else -1.0
        ax = -1.0 if self.alliance == "red" else 1.0
        return (target[0] + ax * 0.08, target[1] + sign * 0.22)

    def _clamp_goal(self, target: Tuple[float, float]) -> Tuple[float, float]:
        """把目标收进场地内并落到空闲栅格，避免直冲墙角。"""
        lim = rules.FIELD_HALF_M - rules.ROBOT_HALF_M - 0.12
        x = _clamp(target[0], -lim, lim)
        y = _clamp(target[1], -lim, lim)
        nf = self.world.occ.nearest_free(x, y, max_r=1.2)
        return (float(nf[0]), float(nf[1])) if nf is not None else (x, y)

    def _drive_direct(self, target: Tuple[float, float], dt: float) -> None:
        """先把车头转到目标方向，再只沿车头前进。

        命名麦轮的侧移几乎不往北走（实测 vy=+1 只产生 -y），
        边转边给前进量会把车沿 +x 送进西北立柱。所以误差大于约 20° 时不平移。
        """
        w, r = self.world, self.robot
        self.path = []
        self.goal = None
        self.recover_t = 0.0
        self.stuck_t = 0.0
        pos = w.data.xpos[r.body]
        yaw = w._yaw_from_qpos(r)
        dx = float(target[0]) - float(pos[0])
        dy = float(target[1]) - float(pos[1])
        if self.alliance == "red" and float(pos[0]) > -0.08 and dx > 0.0:
            dx = 0.0
        elif self.alliance == "blue" and float(pos[0]) < 0.08 and dx < 0.0:
            dx = 0.0
        dist = math.hypot(dx, dy)
        if dist <= 0.16:
            self._stop()
            return
        heading = math.atan2(dy, dx)
        err = (heading - yaw + math.pi) % (2 * math.pi) - math.pi
        if abs(err) > 0.35:
            w._apply_mecanum(r, 0.0, 0.0, _clamp(1.4 * err, -1.2, 1.2), dt=dt)
            return
        w._apply_mecanum(r, 1.15, 0.0, _clamp(1.2 * err, -0.45, 0.45), dt=dt)

    def _drive_to(self, target: Tuple[float, float], dt: float) -> None:
        w, r = self.world, self.robot
        pos = w.data.xpos[r.body]
        p2 = (float(pos[0]), float(pos[1]))
        yaw = w._yaw_from_qpos(r)
        # 远距离才用航道偏置；到点附近收敛到真目标
        dist_goal = math.hypot(target[0] - p2[0], target[1] - p2[1])
        biased = self._lane_bias(target) if dist_goal > 0.55 else target
        goal = self._clamp_goal(biased)

        # 卡住恢复：贴墙时朝场心开，否则倒车；再重新规划
        if self.recover_t > 0.0:
            self.recover_t -= dt
            outward = math.hypot(p2[0], p2[1])
            if outward > 1.15:
                inward = math.atan2(-p2[1], -p2[0])
                err = (inward - yaw + math.pi) % (2 * math.pi) - math.pi
                if abs(err) > 0.55:
                    w._apply_mecanum(r, 0.0, 0.0, 3.5 if err > 0 else -3.5,
                                     dt=dt)
                else:
                    w._apply_mecanum(r, 0.75, 0.0,
                                     _clamp(3.0 * err, -2.0, 2.0),
                                     dt=dt)
            else:
                w._apply_mecanum(r, -0.75, 0.0, 0.0, dt=dt)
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
        cruise = min(float(r.cfg.max_speed_m_s), 1.70)
        v = wanted / dist * cruise
        # 车辆互斥：贴得太近才推开，避免互相「挤停」像懒惰
        for other in w.robots.values():
            if other.key == self.key:
                continue
            q = w.data.xpos[other.body]
            away = np.array([p2[0] - q[0], p2[1] - q[1]])
            dd = float(np.linalg.norm(away))
            if 1e-3 < dd < 0.72:
                side = 1.0 if self.key in ("A", "C") else -1.0
                perp = np.array([-away[1], away[0]]) / dd * side
                push = (0.72 - dd) * (2.2 if dd < 0.48 else 1.1)
                v = v + away / dd * push + perp * push * 0.45
        sp = float(np.linalg.norm(v))
        if sp > cruise:
            v = v / sp * cruise

        # 麦轮全向：世界速度 → 机体系，边走边轻微对准路径方向
        heading = math.atan2(v[1], v[0])
        err = (heading - yaw + math.pi) % (2 * math.pi) - math.pi
        c_, s_ = math.cos(-yaw), math.sin(-yaw)
        v_body = (c_ * float(v[0]) - s_ * float(v[1]),
                  s_ * float(v[0]) + c_ * float(v[1]))
        target_sp = float(np.linalg.norm(v_body))
        # 加速跟手动麦轮同一量级（真实电机够用，轮胎抓地限制）
        if target_sp >= self.speed:
            self.speed = min(target_sp, self.speed + 3.8 * dt)
        else:
            self.speed = max(target_sp, self.speed - 5.5 * dt)
        if target_sp > 1e-3:
            scale = self.speed / target_sp
            bx, by = v_body[0] * scale, v_body[1] * scale
        else:
            bx = by = 0.0
        w._apply_mecanum(r, bx, by, _clamp(2.4 * err, -2.4, 2.4),
                         dt=dt)

        adr = w._qvel_adr(r.body)
        spd = math.hypot(float(w.data.qvel[adr]), float(w.data.qvel[adr + 1]))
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
        err = (ang - self.world._yaw_from_qpos(self.robot) + math.pi) % (2 * math.pi) - math.pi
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
        """把 POLLEN 放进本联盟 GARDEN（运动学放置，1 分/个）。

        ``target`` 是车的可达逼近点；球仍落到规则 GARDEN 矩形内。
        """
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
        gx0, gx1, gy0, gy1 = rules.GARDEN[self.alliance]
        gx = 0.5 * (gx0 + gx1) + 0.12 * slot
        gy = 0.5 * (gy0 + gy1)
        w.data.qpos[qa:qa + 3] = [gx, gy, 0.18]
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

    def _stop(self, turn: float = 0.0, dt: Optional[float] = None) -> None:
        self.speed = 0.0
        # 死区 + 降低增益，避免对准时左右打摆
        if abs(turn) < math.radians(2.5):
            turn = 0.0
        wz = _clamp(4.5 * turn, -3.2, 3.2)
        if dt is None:
            dt = float(self.world.model.opt.timestep)
        self.world._apply_mecanum(self.robot, 0.0, 0.0, wz, dt=dt)
