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
from typing import List, Optional, Sequence, Tuple

import numpy as np

CELL = 0.05                      # 栅格分辨率 (m)
ROBOT_R = 0.20                   # 机器人碰撞半径（膨胀用；半宽 0.203）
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
        if p.is_file():
            for e in json.loads(p.read_text(encoding="utf-8")):
                if e["cat"] == "tiles":
                    continue
                qx, qy, qz, qw = e["quat"]
                yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                self._mark_box(e["pos"][0], e["pos"][1], e["half"][0], e["half"][1], yaw)
        # HIVE 中央立柱（两根）
        for sx in (-1, 1):
            self._mark_disc(sx * 0.32385, 0.0, 0.10)
        # 场边（墙内表面）
        m = int(math.ceil(self.robot_r / self.cell))
        self.blocked[:m, :] = True
        self.blocked[-m:, :] = True
        self.blocked[:, :m] = True
        self.blocked[:, -m:] = True
        # 膨胀：机器人半径
        self._inflate()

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
              max_expand: int = 200000) -> Optional[List[Tuple[float, float]]]:
        s = self.nearest_free(*start)
        g = self.nearest_free(*goal)
        if s is None or g is None:
            return None
        si, sj = self.to_cell(*s)
        gi, gj = self.to_cell(*g)
        n = self.n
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
                if not (0 <= ni < n and 0 <= nj < n) or self.blocked[ni, nj]:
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
    """返回前视点（世界坐标）。"""
    if not path:
        return None
    p = np.array(pos, dtype=float)
    pts = [np.array(q, dtype=float) for q in path]
    # 最近点索引
    d = [float(np.linalg.norm(q - p)) for q in pts]
    k = int(np.argmin(d))
    # 从前视距离处取点
    acc = 0.0
    for m in range(k, len(pts) - 1):
        acc += float(np.linalg.norm(pts[m + 1] - pts[m]))
        if acc >= lookahead:
            return tuple(pts[m + 1])
    return tuple(pts[-1])


@dataclass
class NavState:
    """每台机器人的导航状态。"""
    path: List[Tuple[float, float]] = field(default_factory=list)
    goal: Optional[Tuple[float, float]] = None
    mode: str = "COLLECT"           # COLLECT / TRAVEL / AIM / LAUNCH
    stuck_t: float = 0.0
    replan_t: float = 0.0
    launch_target: Optional[Tuple[float, float, float]] = None
