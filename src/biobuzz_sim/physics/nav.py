"""
导航层：占用栅格地图 + A* 规划 + 纯跟踪控制 + 任务状态机

真实 FTC 队伍的自主导航正是这么做的：
1. **已知地图**：场地是固定的，从 CAD（`assets/field/collision_parts.json`）离线生成
   占用栅格，按机器人半径膨胀 —— 不需要 SLAM。
2. **规划**：栅格上跑 A*（8 邻接），得到一条折线路径。
3. **跟踪**：纯跟踪（pure pursuit）取前视点，输出机体系速度
   （mecanum 是**全向**的，可以一边保持朝向一边横移，不需要先转向）。
4. **状态机**：COLLECT（找最近自由球）→ TRAVEL（去发射位）→ AIM（转向格口）
   → LAUNCH（飞轮投篮）→ 循环；卡住则重新规划。

与"写死三段折线"的区别：路径由地图与当前位置动态求解，障碍物变化（比如
新增的花/框架）只需重建地图，策略本身不用改。
"""
from __future__ import annotations

import heapq
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Set, Tuple

import numpy as np

CELL = 0.05                      # 栅格分辨率 (m)
ROBOT_R = 0.24                   # 机器人碰撞半径（膨胀用；半宽 0.203）
FIELD_HALF = 1.79
GRID = int(2 * FIELD_HALF / CELL) + 1


class OccupancyMap:
    """静态占用栅格：场地零件 + HIVE 立柱，按机器人半径膨胀。"""

    def __init__(self, half: float = FIELD_HALF, cell: float = CELL,
                 robot_r: float = ROBOT_R, parts_path: Optional[Path] = None):
        self.half = half
        self.cell = cell
        self.robot_r = robot_r
        self.n = int(2 * half / cell) + 1
        self.blocked = np.zeros((self.n, self.n), dtype=bool)
        self._build(parts_path)

    # ---------------- 栅格 ↔ 世界
    def to_cell(self, x: float, y: float) -> Tuple[int, int]:
        return (int(round((x + self.half) / self.cell)),
                int(round((y + self.half) / self.cell)))

    def to_world(self, ix: int, iy: int) -> Tuple[float, float]:
        return (ix * self.cell - self.half, iy * self.cell - self.half)

    # ---------------- 建图
    def _mark_box(self, cx, cy, hx, hy, yaw=0.0):
        c, s = math.cos(yaw), math.sin(yaw)
        rad = math.hypot(hx, hy)
        i0, j0 = self.to_cell(cx - rad, cy - rad)
        i1, j1 = self.to_cell(cx + rad, cy + rad)
        for i in range(max(0, i0), min(self.n, i1 + 1)):
            for j in range(max(0, j0), min(self.n, j1 + 1)):
                x, y = self.to_world(i, j)
                dx, dy = x - cx, y - cy
                lx = c * dx + s * dy
                ly = -s * dx + c * dy
                if abs(lx) <= hx and abs(ly) <= hy:
                    self.blocked[i, j] = True

    def _mark_disc(self, cx, cy, r):
        i0, j0 = self.to_cell(cx - r, cy - r)
        i1, j1 = self.to_cell(cx + r, cy + r)
        for i in range(max(0, i0), min(self.n, i1 + 1)):
            for j in range(max(0, j0), min(self.n, j1 + 1)):
                x, y = self.to_world(i, j)
                if (x - cx) ** 2 + (y - cy) ** 2 <= r * r:
                    self.blocked[i, j] = True

    def _build(self, parts_path: Optional[Path]):
        root = Path(__file__).resolve().parent.parent
        p = parts_path or root / "assets" / "field" / "collision_parts.json"
        vp = root / "assets" / "field" / "collision_voxel.json"
        # 优先用体素碰撞（460 个盒子，含 A 型框架腿）；旧的 collision_parts.json
        # 会漏掉稀疏的框架腿，导致 A* 把路线规划到腿上、机器人顶住后反复倒车。
        from biobuzz_sim.physics.field_collision import (
            aframe_leg_boxes, voxel_blocks_robot,
        )

        used_voxel = False
        if parts_path is None and vp.is_file():
            for e in json.loads(vp.read_text(encoding="utf-8")):
                # 与物理碰撞同一套过滤：幽灵墙 + HIVE 下长条矮盒
                if not voxel_blocks_robot(e):
                    continue
                self._mark_box(e["pos"][0], e["pos"][1], e["half"][0], e["half"][1])
            used_voxel = True
        if not used_voxel and p.is_file():
            for e in json.loads(p.read_text(encoding="utf-8")):
                if e["cat"] == "tiles":
                    continue
                qx, qy, qz, qw = e["quat"]
                yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                self._mark_box(e["pos"][0], e["pos"][1], e["half"][0], e["half"][1], yaw)
        # 导航：四角腿 + 斜腿中低段（z≤0.55），不标高空横杆
        from biobuzz_sim.physics.field_collision import (
            AFRAME_FEET, AFRAME_LEG_HALF, aframe_leg_boxes,
        )
        lh, lw = AFRAME_LEG_HALF[0], AFRAME_LEG_HALF[1]
        for fx, fy in AFRAME_FEET:
            self._mark_box(fx, fy, lh + 0.02, lw + 0.02)
        for (px, py, pz), (hx, hy, _hz) in aframe_leg_boxes():
            if float(pz) > 0.55:
                continue
            if abs(px) < 0.22 and abs(py) < 0.18:
                continue
            self._mark_box(px, py, min(hx, 0.06), min(hy, 0.06))
        from biobuzz_sim.match.rules import FLOWER_BASES
        for fx, fy in FLOWER_BASES:
            self._mark_disc(float(fx), float(fy), 0.18)
        # 只标最外一圈墙；膨胀一次就留出车半径。
        # 先标一整圈 robot_r 再膨胀会变成两倍内缩，投球位被挤到墙根。
        self.blocked[0, :] = True
        self.blocked[-1, :] = True
        self.blocked[:, 0] = True
        self.blocked[:, -1] = True
        # 膨胀：机器人半径
        self._inflate()
        # 硬开 A 架正下方地板通道
        self._clear_under_hive_lane()

    def _clear_under_hive_lane(self) -> None:
        """场心地板可穿行：清 |x|<0.36、|y|<0.24，保留贴脚格。"""
        from biobuzz_sim.physics.field_collision import AFRAME_FEET
        for i in range(self.n):
            for j in range(self.n):
                x, y = self.to_world(i, j)
                if abs(x) > 0.36 or abs(y) > 0.24:
                    continue
                near_foot = any(
                    (x - fx) ** 2 + (y - fy) ** 2 < 0.12 ** 2
                    for fx, fy in AFRAME_FEET)
                if not near_foot:
                    self.blocked[i, j] = False

    def _inflate(self):
        r = int(math.ceil(self.robot_r / self.cell))
        b = self.blocked.copy()
        n = self.n
        for i in range(n):
            js = np.nonzero(b[i])[0]
            for j in js:
                i0, i1 = max(0, i - r), min(n, i + r + 1)
                j0, j1 = max(0, j - r), min(n, j + r + 1)
                self.blocked[i0:i1, j0:j1] = True

    # ---------------- 查询
    def free(self, x: float, y: float) -> bool:
        i, j = self.to_cell(x, y)
        if not (0 <= i < self.n and 0 <= j < self.n):
            return False
        return not self.blocked[i, j]

    def reach(self, x: float, y: float, r: float) -> bool:
        """(x,y) 是否在某个空闲格的半径 r 内 —— 即「车能开过去够到」。

        2026-12-03 修：球只要**落在空闲格上**才算可见，导致贴着 HIVE 倒下、
        或者落在花园边上的球被整批过滤掉。实测开局 40 个自由球里只有 2 个
        可见、25–35 个长期卡在「障碍栅格」里谁都看不见，球经济因此崩塌。

        正确判据是「够不够得到」而不是「格子空不空闲」：车停在相邻空闲格、
        伸到半径 r 内就能吸到。花筒里的球仍然会被排除，因为花基周围
        一整片都是障碍，最近的空闲格远在半径之外。
        """
        mask = self._reach_mask(r)
        i, j = self.to_cell(x, y)
        if not (0 <= i < self.n and 0 <= j < self.n):
            return False
        return bool(mask[i, j])

    def _reach_mask(self, r: float):
        """把空闲格按半径 r 膨胀；按 r 缓存，避免每帧重算。"""
        cache = getattr(self, "_reach_cache", None)
        if cache is not None and cache[0] == r:
            return cache[1]
        k = int(math.ceil(r / self.cell))
        free = ~self.blocked
        mask = np.array(free, dtype=bool)
        # 平方距离窗口，避免开方
        lim = (k * self.cell) ** 2
        for di in range(-k, k + 1):
            for dj in range(-k, k + 1):
                if di * di + dj * dj > (k * k):
                    continue
                if (di * self.cell) ** 2 + (dj * self.cell) ** 2 > lim:
                    continue
                if di == 0 and dj == 0:
                    continue
                # 平移 free 后按位或
                si0, si1 = max(0, di), self.n + min(0, di)
                sj0, sj1 = max(0, dj), self.n + min(0, dj)
                if si0 >= si1 or sj0 >= sj1:
                    continue
                mask[si0:si1, sj0:sj1] |= free[si0 - di:si1 - di,
                                               sj0 - dj:sj1 - dj]
        self._reach_cache = (r, mask)
        return mask

    def nearest_free(self, x: float, y: float, max_r: float = 1.0) -> Optional[Tuple[float, float]]:
        if self.free(x, y):
            return (x, y)
        best, bd = None, 1e9
        i0, j0 = self.to_cell(x - max_r, y - max_r)
        i1, j1 = self.to_cell(x + max_r, y + max_r)
        for i in range(max(0, i0), min(self.n, i1 + 1)):
            for j in range(max(0, j0), min(self.n, j1 + 1)):
                if not self.blocked[i, j]:
                    wx, wy = self.to_world(i, j)
                    d = (wx - x) ** 2 + (wy - y) ** 2
                    if d < bd:
                        best, bd = (wx, wy), d
        return best

    # ---------------- A*
    def astar(self, start: Tuple[float, float], goal: Tuple[float, float],
              max_expand: int = 200000,
              extra_blocked: Optional[Set[Tuple[int, int]]] = None
              ) -> Optional[List[Tuple[float, float]]]:
        s = self.nearest_free(*start)
        g = self.nearest_free(*goal)
        if s is None or g is None:
            return None
        blocked_extra = extra_blocked or set()
        si, sj = self.to_cell(*s)
        gi, gj = self.to_cell(*g)
        n = self.n
        # 目标格恰好在临时障碍里（比如两台车抢同一朵花）：就近挪一格，
        # 否则 A* 永远到不了终点，调用方会退回直线硬开。
        if (gi, gj) in blocked_extra:
            best, bd = None, 1e9
            for di in range(-4, 5):
                for dj in range(-4, 5):
                    ni, nj = gi + di, gj + dj
                    if (0 <= ni < n and 0 <= nj < n
                            and not self.blocked[ni, nj]
                            and (ni, nj) not in blocked_extra):
                        d = di * di + dj * dj
                        if d < bd:
                            bd, best = d, (ni, nj)
            if best is not None:
                gi, gj = best
        openq = [(0.0, si, sj)]
        came = {}
        cost = {(si, sj): 0.0}
        dirs = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414))
        expanded = 0
        while openq and expanded < max_expand:
            f, i, j = heapq.heappop(openq)
            if (i, j) == (gi, gj):
                path = [(i, j)]
                while (i, j) in came:
                    i, j = came[(i, j)]
                    path.append((i, j))
                path.reverse()
                return [self.to_world(a, b) for a, b in path]
            expanded += 1
            for di, dj, w in dirs:
                ni, nj = i + di, j + dj
                if not (0 <= ni < n and 0 <= nj < n) or self.blocked[ni, nj] \
                        or (ni, nj) in blocked_extra:
                    continue
                nc = cost[(i, j)] + w
                if nc < cost.get((ni, nj), 1e18):
                    cost[(ni, nj)] = nc
                    came[(ni, nj)] = (i, j)
                    h = math.hypot(ni - gi, nj - gj)
                    heapq.heappush(openq, (nc + h, ni, nj))
        return None


def smooth_path(path: Sequence[Tuple[float, float]], iters: int = 40) -> List[Tuple[float, float]]:
    """简单拉直：对折线做几轮加权平滑（保持端点）。"""
    pts = [np.array(p, dtype=float) for p in path]
    for _ in range(iters):
        for k in range(1, len(pts) - 1):
            pts[k] = pts[k] * 0.6 + (pts[k - 1] + pts[k + 1]) * 0.2
    return [(float(p[0]), float(p[1])) for p in pts]


def pure_pursuit(path: Sequence[Tuple[float, float]], pos: Tuple[float, float],
                 lookahead: float = 0.45) -> Optional[Tuple[float, float]]:
    """返回前视点（世界坐标）。向量化实现：每帧 4 台车都会调用，纯 Python 循环太贵。"""
    if not path:
        return None
    pts = np.asarray(path, dtype=float)
    p = np.asarray(pos, dtype=float)
    k = int(np.argmin(np.linalg.norm(pts - p, axis=1)))
    if k >= len(pts) - 1:
        return (float(pts[-1][0]), float(pts[-1][1]))
    seg = np.linalg.norm(np.diff(pts[k:], axis=0), axis=1)
    acc = np.cumsum(seg)
    j = int(np.searchsorted(acc, lookahead))
    j = min(j, len(acc) - 1)
    q = pts[k + 1 + j]
    return (float(q[0]), float(q[1]))


@dataclass
class NavState:
    """每台机器人的导航状态。"""
    path: List[Tuple[float, float]] = field(default_factory=list)
    goal: Optional[Tuple[float, float]] = None
    mode: str = "COLLECT"           # COLLECT / TRAVEL / AIM / LAUNCH
    stuck_t: float = 0.0
    replan_t: float = 0.0
    launch_target: Optional[Tuple[float, float, float]] = None
