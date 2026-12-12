"""对手 AI（也是我方 AI）：脚本策略 + 玩家操控预留接口。

策略只看 `Observation`，不碰 MuJoCo。v1 用"脚本 + 效用"：
  · 两台车都装满 4 个元素 → 一起去同一边 HIVE，各自占一个站位；
  · 8 个花粉刚好 199.2 g = 翻转阈值，所以**必须双车协同**；
  · 10 s 内没有出手机会 / 终场前 20 s → 有球就投，避免饿死。
"""
from __future__ import annotations

import math
from typing import TYPE_CHECKING, Dict, Optional, Protocol

from . import rules
from .actions import Action
from .observation import BallObs, Observation, RobotObs
from .params import PolicyParams

if TYPE_CHECKING:
    from .behavior import BehaviorParams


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
        # AUTO 脚本：每台车一个下标。只在阶段内使用，不带进 TELEOP。
        self._auto_plan = None
        self._auto_i: Dict[str, int] = {}
        self._auto_elapsed: Dict[str, float] = {}

    # ------------------------------------------------ 主决策
    def act(self, obs: Observation) -> Dict[str, Action]:
        # 限制单步 dt 上限，防止换场 8 s 后首个 TELEOP tick 一次性把 8 s 灌进 farm_t
        dt = min(1.0, max(0.0, obs.time - self.last_t))
        self.last_t = obs.time
        if obs.phase == "AUTO":
            return self._auto_script(obs, dt)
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

        # 模式迟滞：任一台装满就进攻（别等双车齐装满才动）；都空 → 回农场
        if self.mode == "farm" and any(c >= limit for c in carried.values()):
            self.mode = "attack"
        elif self.mode == "attack" and total == 0:
            self.mode = "farm"
        # 有球就别磨蹭：8 s 农场超时或末段 → 进攻
        if total > 0 and (obs.remaining < params.force_attack_remaining_s
                          or self.farm_t > min(8.0, params.farm_timeout_s)):
            self.mode = "attack"
        # 单车有球且另一台空闲：有球那台直接去投，别 hold 干等
        if self.mode == "farm" and any(c > 0 for c in carried.values()):
            if self.farm_t > 3.0:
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

    def _auto_script(self, obs: Observation, dt: float) -> Dict[str, Action]:
        """AUTO：预装射出 → 去花/花园再取一轮 → 再射 → 结束前回到装卸区。

        10.5.4：结束时不贴墙记 LEAVE，车身进 LOADING ZONE 记 PARK。
        两台车分东西两条路，避免贴在一起。
        """
        if self._auto_plan is None and self.alliance in obs.hives:
            self._auto_plan = self._build_auto_plan(obs)
        plan = self._auto_plan
        hive = obs.hives.get(self.alliance)
        stance = (tuple(hive.stances[0]) if hive is not None and hive.stances
                  else (plan["stance"] if plan else (0.0, 0.0)))
        acts: Dict[str, Action] = {}
        for i, key in enumerate(self.my_keys):
            robot = obs.robots.get(key)
            if robot is None:
                continue
            steps = (plan["primary"] if i == 0 else plan["mate"]) if plan else (
                ("act", "idle", 1e9),)
            # 结束前约 8 s 强制开回装卸区，否则来不及 PARK
            if i == 0 and plan is not None and obs.time >= 27.5:
                park_i = plan["park_i"][i]
                if self._auto_i.get(key, 0) < park_i:
                    self._auto_i[key] = park_i
                    self._auto_elapsed[key] = 0.0
            idx = min(self._auto_i.get(key, 0), len(steps) - 1)
            kind, payload, dur = steps[idx]
            shot_at = (0.0, 0.0)
            for j, (sk, sp, _sd) in enumerate(steps):
                if sk == "drive" and j <= idx:
                    shot_at = sp
            done = False
            if kind == "drive":
                tx, ty = payload
                later = any(steps[j][0] == "drive" for j in range(idx + 1, len(steps)))
                tol = 0.20 if later else 0.18
                if math.hypot(robot.x - tx, robot.y - ty) <= tol:
                    done = True
                acts[key] = Action("goto", target=(float(tx), float(ty)),
                                   direct=True)
            else:
                elapsed = self._auto_elapsed.get(key, 0.0) + dt
                hive_now = obs.hives.get(self.alliance)
                second = payload == "shoot2"
                ready = (not second) or (
                    hive_now is not None and int(hive_now.tips) >= 1
                    and not hive_now.tipping)
                if second and not ready:
                    acts[key] = Action("goto", target=shot_at, direct=True)
                else:
                    if payload in ("shoot", "shoot2") and robot.carried <= 0 and elapsed > 0.4:
                        done = True
                    elif payload == "fill" and robot.carried >= 4:
                        done = True
                    elif elapsed >= dur and payload != "shoot2":
                        done = True
                    elif second and ready and elapsed >= dur:
                        done = True
                    if not done and not (second and not ready):
                        self._auto_elapsed[key] = elapsed
                    if payload in ("shoot", "shoot2") and (not second or ready):
                        acts[key] = Action("shoot", target=shot_at,
                                           hive=self.alliance, direct=True)
                    elif payload == "fill":
                        acts[key] = Action("collect", direct=True)
                    elif key not in acts:
                        acts[key] = Action("idle", direct=True)
            if done and idx < len(steps) - 1:
                self._auto_i[key] = idx + 1
                self._auto_elapsed[key] = 0.0
        return acts

    def _build_auto_plan(self, obs: Observation) -> dict:
        """当前启用 v2。v1 留在 `_auto_plan_v1`。"""
        return self._auto_plan_v2(obs)

    def _auto_plan_v1(self, obs: Observation) -> dict:
        """v1：A/C 沿出生点正北打进 4 颗并回装卸区；B/D 只去停车。

        已在 visuals=True 整场核对：不过中线、不碰立柱、双方各 TIP 1、四车 PARK+LEAVE。
        """
        def mir(xy):
            x, y = float(xy[0]), float(xy[1])
            return (x, y) if self.alliance == "red" else (-x, -y)

        def own(red_xy):
            x, y = mir(red_xy)
            if self.alliance == "red":
                x = min(float(x), -0.15)
            else:
                x = max(float(x), 0.15)
            return (float(x), float(y))

        shot = own((-1.40, 1.35))
        park_a = own((-1.48, -0.58))
        park_b = own((-1.42, -1.28))
        primary = (
            ("drive", shot, 0.0),
            ("act", "shoot", 6.0),
            ("drive", park_a, 0.0),
            ("act", "idle", 1e9),
        )
        mate = (
            ("drive", own((-0.55, -1.25)), 0.0),
            ("drive", park_b, 0.0),
            ("act", "idle", 1e9),
        )
        return {"stance": shot, "primary": primary, "mate": mate, "park_i": (2, 1)}

    def _auto_plan_v2(self, obs: Observation) -> dict:
        """v2：A 打北侧触发第一次翻转；B 停在南侧射点接应，翻转后把预装打进新的上格。

        A 再去花园收 4 颗，回到南侧补射。两边合计 8 颗花粉，争取第二次翻转。
        南侧射点在翻转前 ok=0，不会提前把球打进旧的上格。
        """
        def mir(xy):
            x, y = float(xy[0]), float(xy[1])
            return (x, y) if self.alliance == "red" else (-x, -y)

        def own(red_xy):
            x, y = mir(red_xy)
            if self.alliance == "red":
                x = min(float(x), -0.15)
            else:
                x = max(float(x), 0.15)
            return (float(x), float(y))

        shot_n = own((-1.40, 1.35))
        # 先把车头对准花粉列的 x，再正北开进花园，进料口才能罩住 4 颗。
        garden_x = own((-1.57, 1.10))
        garden = own((-1.57, 1.66))
        clear = own((-1.42, 1.15))
        shot_s_a = own((-1.50, -1.30))
        shot_s_b = own((-0.80, -1.30))
        park_a = own((-1.48, -0.58))
        park_b = own((-1.42, -1.28))
        primary = (
            ("drive", shot_n, 0.0),
            ("act", "shoot", 6.0),
            ("drive", garden_x, 0.0),
            ("drive", garden, 0.0),
            ("act", "fill", 2.2),
            ("drive", clear, 0.0),
            ("drive", shot_s_a, 0.0),
            ("act", "shoot2", 6.0),
            ("drive", park_a, 0.0),
            ("act", "idle", 1e9),
        )
        # B 在南侧把预装打进翻转后的上格，原地等到 A 补射离开，再进装卸区。
        mate = (
            ("drive", shot_s_b, 0.0),
            ("act", "shoot2", 7.0),
            ("act", "idle", 8.5),
            ("drive", park_b, 0.0),
            ("act", "idle", 1e9),
        )
        return {
            "stance": shot_n,
            "primary": primary,
            "mate": mate,
            "park_i": (8, 3),
        }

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
            # 180° 旋转对称航道偏好：红 A/蓝 D 偏爱 +y，红 B/蓝 C 偏爱 −y
            lane = 1.0 if robot.key in ("A", "D") else -1.0
            lane_pen = max(0.0, -lane * b.y) * 0.55
            if pick == "enemy_first":
                de = min((math.hypot(b.x - ex, b.y - ey) for ex, ey in enemy_xy),
                         default=9.9)
                key = de + 0.25 * math.sqrt(d) + lane_pen
            elif pick == "hive_side":
                dh = math.hypot(b.x - hive_xy[0], b.y - hive_xy[1])
                key = math.sqrt(d) * 0.5 + dh + lane_pen
            else:
                key = math.sqrt(d) + lane_pen
            if key < best_key:
                best, best_key = b, key
        if best is not None:
            self.claims[best.id] = robot.key
        return best


    def _loading_center(self):
        x0, x1, y0, y1 = rules.LOADING_ZONE[self.alliance]
        return (0.5 * (x0 + x1), 0.5 * (y0 + y1))

    def _garden_center(self):
        """靠近 GARDEN 的可达站位（条带贴墙，中心点车开不到）。"""
        x0, x1, y0, y1 = rules.GARDEN[self.alliance]
        cx = 0.5 * (x0 + x1)
        lim = rules.FIELD_HALF_M - rules.ROBOT_HALF_M - 0.12
        if self.alliance == "red":
            return (cx, lim)          # 西北条带南侧
        return (cx, -lim)             # 东南条带北侧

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
    """玩家接管的车（单车或红 A+B）；未列入的队友仍由联盟 AI 驱动。"""

    # 典型 FTC 麦轮负载顶速约 1.5–2.0 m/s；手动给满行程
    MAX_VX = 1.65
    MAX_VY = 1.45
    MAX_WZ = 2.0

    def __init__(self, keys, drive_key: Optional[str] = None):
        # keys 仅含玩家车；不要把 AI 队友塞进来（否则会 idle 掉）
        self.keys = tuple(keys)
        self.drive_key = drive_key or (self.keys[0] if self.keys else "A")
        if self.drive_key not in self.keys:
            self.keys = tuple(dict.fromkeys((self.drive_key,) + self.keys))
        self.intents: Dict[str, Action] = {k: Action() for k in self.keys}
        self._axes: Dict[str, tuple[float, float, float]] = {
            k: (0.0, 0.0, 0.0) for k in self.keys
        }
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

    def set(self, key: str, action: Action) -> None:
        if key in self.intents:
            self.intents[key] = action

    def set_axes(self, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0,
                 key: Optional[str] = None) -> None:
        """机体系摇杆：vx 前进、vy 左移、wz 逆时针。"""
        k = key or self.drive_key
        cx = float(max(-self.MAX_VX, min(self.MAX_VX, vx)))
        cy = float(max(-self.MAX_VY, min(self.MAX_VY, vy)))
        cw = float(max(-self.MAX_WZ, min(self.MAX_WZ, wz)))
        if k == self.drive_key:
            self.vx, self.vy, self.wz = cx, cy, cw
        if k in self._axes:
            self._axes[k] = (cx, cy, cw)
            self.intents[k] = Action("drive", vx=cx, vy=cy, wz=cw)

    def act(self, obs: Observation) -> Dict[str, Action]:
        # 100% 人手：永远输出 drive，不保留 collect/shoot 自动驾驶意图
        out: Dict[str, Action] = {}
        for k in self.keys:
            if k == self.drive_key:
                ax = (self.vx, self.vy, self.wz)
                out[k] = Action("drive", vx=ax[0], vy=ax[1], wz=ax[2])
                self.intents[k] = out[k]
            else:
                ax = self._axes.get(k, (0.0, 0.0, 0.0))
                if abs(ax[0]) + abs(ax[1]) + abs(ax[2]) > 1e-6:
                    out[k] = Action("drive", vx=ax[0], vy=ax[1], wz=ax[2])
                    self.intents[k] = out[k]
                else:
                    out[k] = self.intents.get(k) or Action()
        return out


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
