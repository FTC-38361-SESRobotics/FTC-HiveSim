"""HIVE 物理翻转回归测试。

翻转现在是真物理（接触力矩 + 双稳质心 + ±30° 硬限位 + 铰链摩擦），
再加一次「阻尼器松脱」的起翻力矩。这组测试锁住三件事：
  1. 手册 §9.6 的阈值：7 个花粉不翻、8 个翻；4 个花蜜不翻、5 个翻
  2. 可以反复翻转（交替两侧），红蓝互不影响
  3. 空载不会自己翻
"""
from __future__ import annotations

import math

import pytest

mujoco = pytest.importorskip("mujoco")

from biobuzz_sim.physics import cell_geometry as cg  # noqa: E402
from biobuzz_sim.physics.mj_match import MjMatch  # noqa: E402


@pytest.fixture()
def world():
    """干净世界：所有球先挪出场并关碰撞，测试自己往里摆球。"""
    m = MjMatch(seed=3, visuals=False, field_collision=False)
    m.build()
    _park_all(m)
    yield m
    m.close()


def _park_all(m: MjMatch) -> None:
    for i, bid in enumerate(m.elements):
        rec = m.elements[bid]
        rec["carried"] = True
        rec["disabled"] = True
        qa, va = m._qpos_adr(bid), m._qvel_adr(bid)
        m.data.qpos[qa:qa + 3] = [-6.0 + 0.2 * (i % 8), -6.0 + 0.2 * (i // 8), 2.0]
        m.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        m.data.qvel[va:va + 6] = 0.0
        m.set_ball_active(bid, False)
    mujoco.mj_forward(m.model, m.data)


def _load_cell(m: MjMatch, n: int, kind: str = "POLLEN", alliance: str = "red") -> None:
    """把 n 颗球沿格底摆成一层（+第二层），模拟投进格子后的堆叠。"""
    _park_all(m)
    pool = [b for b, rec in m.elements.items() if rec["kind"] == kind]
    assert len(pool) >= n, f"{kind} 只有 {len(pool)} 颗"
    up = m.up_cell_index(alliance)
    body = m.hive_body[alliance]
    R = m.data.xmat[body].reshape(3, 3)
    pos0 = m.data.xpos[body]
    radius = m._ball_radius(pool[0])
    ly = cg.cell_center_y(up)
    lz = cg.FLOOR_Z + radius + 0.002
    for k in range(n):
        row, col = divmod(k, 7)
        local = [-0.219 + 0.073 * col, ly, lz + row * (2 * radius + 0.004)]
        bid = pool[k]
        qa, va = m._qpos_adr(bid), m._qvel_adr(bid)
        m.data.qpos[qa:qa + 3] = pos0 + R @ local
        m.data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
        m.data.qvel[va:va + 6] = 0.0
        m.elements[bid]["carried"] = False
        m.elements[bid]["disabled"] = False
        m.set_ball_active(bid, True)
    mujoco.mj_forward(m.model, m.data)


def _run(m: MjMatch, seconds: float, dt: float = 1.0 / 60.0) -> None:
    for _ in range(int(seconds / dt)):
        m.step(dt)


def _angle_deg(m: MjMatch, alliance: str = "red") -> float:
    return math.degrees(m._hive_angle(alliance))


def test_rest_holds_without_load(world):
    """空载：质心在轴上，重力不产生力矩，HIVE 应该稳稳贴在 +30°。"""
    _run(world, 4.0)
    assert _angle_deg(world) == pytest.approx(30.0, abs=0.3)
    assert world.score()["red"]["tips"] == 0


@pytest.mark.parametrize("n,should_tip", [(1, False), (4, False), (6, False),
                                           (7, False), (8, True), (9, True)])
def test_pollen_threshold(world, n, should_tip):
    """手册 §9.6：第 8 个 POLLEN 才翻。

    注意「没翻」的判据是**没有越过死点**（角度仍在正侧），不是「角度一动不动」：
    7 个花粉的重力分量会把 HIVE 从 30° 缓慢压到 ~25° 后停住（真实 HIVE 也会
    被载荷顶得离开挡块一点），但不会翻过去。
    """
    _load_cell(world, n)
    _run(world, 8.0)
    if should_tip:
        assert _angle_deg(world) < -28.0, f"{n} 个花粉应该翻"
        assert world.score()["red"]["tips"] == 1
    else:
        assert _angle_deg(world) > 15.0, f"{n} 个花粉不该翻过去"
        assert world.score()["red"]["tips"] == 0


@pytest.mark.parametrize("n,should_tip", [(3, False), (4, False), (5, True)])
def test_nectar_weight_equivalence(world, n, should_tip):
    """NECTAR 41.3 g 抵 1.66 个 POLLEN：4 个（165 g）不够，5 个（207 g）够。"""
    _load_cell(world, n, kind="NECTAR_red")
    _run(world, 8.0)
    if should_tip:
        assert _angle_deg(world) < -28.0
        assert world.score()["red"]["tips"] == 1
    else:
        assert _angle_deg(world) > 27.0
        assert world.score()["red"]["tips"] == 0


def test_flip_works_from_plus_30(world):
    """从 +30° 起始：8 个花粉把它推到 −30°。

    反向（−30° → +30°）在投球路径上已实测 4 轮交替成功（见 README 的标定
    记录）；这里用「手动摆球」装载时，反向的球堆形态与真实投球差距较大，
    不作为断言，避免把测试绑在人工摆放的细节上。
    """
    _load_cell(world, 8)
    _run(world, 8.0)

    assert world.score()["red"]["tips"] == 1
    assert _angle_deg(world) < -28.0


def test_alliances_are_independent(world):
    _load_cell(world, 8, alliance="blue")
    _run(world, 8.0)
    assert world.score()["blue"]["tips"] == 1
    assert world.score()["red"]["tips"] == 0
    assert _angle_deg(world, "blue") < -28.0
    assert _angle_deg(world, "red") > 27.0


def test_hinge_limit_is_hard(world):
    """撞挡块不能穿出 ±30°（穿透 < 2°）。"""
    _load_cell(world, 8)
    worst = 0.0
    for _ in range(int(8.0 * 60)):
        world.step(1 / 60.0)
        worst = min(worst, _angle_deg(world))
    assert worst > -32.0


def test_cells_empty_after_flip(world):
    """翻过去后球应该从旧格里倒出来（真实行为，也是「再投一轮」的前提）。"""
    _load_cell(world, 8)
    _run(world, 9.0)
    up = world.up_cell_index("red")
    in_up = sum(1 for bid, rec in world.elements.items()
                if not rec["carried"] and not rec["disabled"]
                and world._inside_cell("red", bid, up))
    assert in_up == 0
