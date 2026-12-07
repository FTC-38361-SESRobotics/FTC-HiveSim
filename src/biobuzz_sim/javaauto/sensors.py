"""把 MuJoCo 的状态换算成传感器读数。

目前实现三类，都是「用真实几何计算」而不是读假值：

| 传感器 | 算法 |
|---|---|
| `distance` | 从车头沿朝向做 raycast，打到墙体/障碍/球即返回距离（米） |
| `color` | 看车头前方最近的球或地面，返回 (r, g, b) 归一化 |
| `touch` | 车头前方 0.05 m 内是否压到东西 |
| `pinpoint` | goBILDA Pinpoint 里程计：输出 (x 米, y 米, yaw 弧度) 世界系 3 值 |

其余类型（`imu`）直接由车身四元数给出 yaw/pitch/roll。
"""
from __future__ import annotations

import math
from typing import Dict, List, Tuple

import numpy as np


def yaw_of(qpos, idx: int) -> float:
    """从 free joint 的四元数取 yaw（绕 z）。"""
    w, x, y, z = (float(qpos[idx]), float(qpos[idx + 1]),
                  float(qpos[idx + 2]), float(qpos[idx + 3]))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def imu_rpy(qpos, idx: int) -> Tuple[float, float, float]:
    """四元数 → (roll, pitch, yaw)，单位弧度。"""
    w, x, y, z = (float(qpos[idx]), float(qpos[idx + 1]),
                  float(qpos[idx + 2]), float(qpos[idx + 3]))
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


class SensorReader:
    """按端口名读传感器。真实几何计算，不造假值。"""

    MAX_RANGE = 2.0            # 超过这个就当「没东西」（FTC 常见 2 m 级）

    def __init__(self, world, alliance: str, sim_to_kind: Dict[str, str]):
        self.w = world
        self.alliance = alliance
        self.sim_to_kind = sim_to_kind

    # ------------------------------------------------------------ 几何辅助
    def _robot(self, preferred: str | None = None):
        if preferred and preferred in self.w.robots:
            rob = self.w.robots[preferred]
            if rob.alliance == self.alliance:
                return preferred, rob
        for key, rob in self.w.robots.items():
            if rob.alliance == self.alliance:
                return key, rob
        return None, None

    def _car_from_sim(self, sim: str) -> str | None:
        from biobuzz_sim.javaauto.runner import car_key_from_sim
        return car_key_from_sim(sim)

    def _pose(self, rob) -> Tuple[np.ndarray, float]:
        p = self.w.data.xpos[rob.body]
        qa = self.w._qpos_adr(rob.body)
        yaw = yaw_of(self.w.data.qpos, qa + 3)
        return np.array([float(p[0]), float(p[1])]), yaw

    BUMPER_HALF = 0.2286       # 18 in 挡板半宽

    def _cast(self, origin: np.ndarray, direction: np.ndarray,
              bodyexclude: int = -1, offset: float = 0.0) -> float:
        """沿 direction 做 raycast 到最近的碰撞体，返回米。

        从车身中心发射并排除自身 body，再减去挡板偏移，避免贴墙时起点
        穿出墙外导致射线打空返回 MAX_RANGE。
        """
        import mujoco
        pnt = np.array([origin[0], origin[1], 0.10], dtype=float)
        vec = np.array([direction[0], direction[1], 0.0], dtype=float)
        geomid = np.zeros(1, dtype=np.int32)
        dist = mujoco.mj_ray(self.w.model, self.w.data, pnt, vec,
                             None, 1, int(bodyexclude), geomid)
        if dist < 0:
            return float(self.MAX_RANGE)
        return float(max(0.0, min(dist - offset, self.MAX_RANGE)))

    # ------------------------------------------------------------ 主入口
    def read(self, sim_names: List[str]) -> List[float]:
        out: List[float] = []
        for sim in sim_names:
            kind = self.sim_to_kind.get(sim, "")
            car = self._car_from_sim(sim)
            _key, rob = self._robot(car)
            if rob is None:
                if kind in ("imu", "pinpoint"):
                    out.extend([0.0, 0.0, 0.0])
                else:
                    out.append(0.0)
                continue
            pos, yaw = self._pose(rob)
            fwd = np.array([math.cos(yaw), math.sin(yaw)])
            if kind == "distance":
                out.append(self._cast(pos, fwd, bodyexclude=rob.body,
                                      offset=self.BUMPER_HALF))
            elif kind == "touch":
                d = self._cast(pos, fwd, bodyexclude=rob.body,
                               offset=self.BUMPER_HALF)
                out.append(1.0 if d < 0.06 else 0.0)
            elif kind == "color":
                out.append(self._color_near(pos, fwd))
            elif kind == "imu":
                qa = self.w._qpos_adr(rob.body)
                roll, pitch, yw = imu_rpy(self.w.data.qpos, qa + 3)
                out.extend([yw, pitch, roll])
            elif kind == "pinpoint":
                # 里程计：世界系 (x, y, yaw)。模拟里没有轮滑/漂移，
                # 直接给真值 —— Java 侧 GoBildaPinpointDriver 按 3 槽读。
                out.extend([float(pos[0]), float(pos[1]), float(yaw)])
            else:
                out.append(0.0)
        return out

    def _color_near(self, pos: np.ndarray, fwd: np.ndarray) -> float:
        """车头前方最近的球决定颜色：花粉黄 / 花蜜红蓝 / 地面灰。"""
        probe = pos + 0.30 * fwd
        best, bd = None, 0.35
        for bid, rec in self.w.elements.items():
            if rec.get("carried") or rec.get("disabled"):
                continue
            p = self.w.data.xpos[bid]
            # 只看地面/低位球，忽略 HIVE 上方（z > 0.35 m）的球
            if float(p[2]) > 0.35:
                continue
            d = math.hypot(float(p[0]) - probe[0], float(p[1]) - probe[1])
            if d < bd:
                best, bd = rec["kind"], d
        if best is None:
            return 0.5                       # 地面灰
        if best == "POLLEN":
            return 1.0                       # 黄
        return 0.0 if best.endswith("red") else 0.3
