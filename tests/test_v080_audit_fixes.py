"""v0.8.0 审计修复的回归测试（全部 headless，不依赖 OpenGL）。"""
from __future__ import annotations

import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import biobuzz_sim
from biobuzz_sim.auto.interpreter import AutoInterpreter
from biobuzz_sim.auto.schema import build, validate
from biobuzz_sim.javaauto.bus import SharedBus
from biobuzz_sim.javaauto.runner import JavaMatch
from biobuzz_sim.javaauto.sensors import SensorReader
from biobuzz_sim.match import eval as eval_mod
from biobuzz_sim.match import rules
from biobuzz_sim.match.actions import Action
from biobuzz_sim.match.executor import arc_miss_to_aim, simulate_arc, solve_shot
from biobuzz_sim.match.observation import BallObs, HiveObs, Observation, RobotObs
from biobuzz_sim.match.opponent import poach_ball
from biobuzz_sim.match.params import PolicyParams
from biobuzz_sim.match.policies import ManualPolicy, ScriptedPolicy
from biobuzz_sim.match.runner import MatchRunner
from biobuzz_sim.match.search import SEARCH_SPACE, _quantise, neighbours
from biobuzz_sim.match.utility import candidates, choose_actions, score_action
from biobuzz_sim.physics.mj_match import MjMatch


# ---------------------------------------------------------------- 物理与执行器
def test_version_matches_pyproject():
    # 自一致：__version__ 必须等于 pyproject.toml 里的 version，
    # 不再硬编码字面量（此前硬编码 0.8.0，版本一升就误报）。
    import re
    from pathlib import Path
    text = (Path(__file__).resolve().parents[1]
            / "pyproject.toml").read_text(encoding="utf-8")
    want = re.search(r'^version\s*=\s*"([^"]+)"', text, re.M).group(1)
    assert biobuzz_sim.__version__ == want


def test_wheel_contacts_detects_simple_robot_wheels():
    w = MjMatch(seed=0, visuals=False, field_collision=True, with_robots=True)
    w.build()
    try:
        for _ in range(10):
            w.step(float(w.model.opt.timestep))
        assert w.wheel_contacts("A") > 0
    finally:
        w.close()


def test_simulate_arc_matches_exact_parabola():
    dh, h = 1.35, 0.90
    pitch, speed = solve_shot(dh, h)
    start = np.array([0.0, 0.0, 0.58])
    aim = np.array([dh, 0.0, 0.58 + h])
    pts = simulate_arc(start, pitch, speed, np.array([1.0, 0.0]), dt=0.02, steps=80)
    # 精确恒重力积分：落点误差应远小于旧前向欧拉的 ~9.5 cm
    assert arc_miss_to_aim(pts, aim) < 0.04


def test_outtake_one_clamps_inside_field():
    import mujoco
    r = MatchRunner(seed=1, visuals=False, field_collision=False)
    try:
        w = r.world
        rob = w.robots["A"]
        ex = r.executors["A"]
        qa = w._qpos_adr(rob.body)
        w.data.qpos[qa:qa + 7] = [-1.58, 0.0, 0.16, 1.0, 0.0, 0.0, 0.0]
        rob.plane_yaw = 0.0
        rob.plane_yaw_init = True
        mujoco.mj_forward(w.model, w.data)
        dropped_bid = rob.carried[-1]
        assert ex.outtake_one() is True
        # 放出的球不得越出场地围墙
        bqa = w._qpos_adr(dropped_bid)
        assert abs(float(w.data.qpos[bqa])) < rules.FIELD_HALF_M
        assert abs(float(w.data.qpos[bqa + 1])) < rules.FIELD_HALF_M
    finally:
        r.close()


def test_lane_bias_and_policy_are_180_symmetric():
    r = MatchRunner(seed=2, visuals=False, field_collision=False)
    try:
        ex_a, ex_c = r.executors["A"], r.executors["C"]
        ba = ex_a._lane_bias((0.3, -0.4))
        bc = ex_c._lane_bias((-0.3, 0.4))
        assert bc[0] == pytest.approx(-ba[0])
        assert bc[1] == pytest.approx(-ba[1])
    finally:
        r.close()

    # 策略选球 180° 对称：A 偏 +y，其 180° 镜像 C 应偏 -y
    obs_red = Observation(
        time=5.0, phase="TELEOP", remaining=100.0,
        robots={
            "A": RobotObs("A", "red", 0.0, 0.0, 0.0, 0, ()),
            "B": RobotObs("B", "red", -1.0, -1.0, 0.0, 0, ()),
        },
        hives={"red": HiveObs("red", 1, 0.0, False, 0, (-0.32, 0.5),
                              ((-0.6, 1.3), (0.0, 1.3)))},
        balls=(BallObs(1, "POLLEN", 0.0, 0.5), BallObs(2, "POLLEN", 0.0, -0.5)),
    )
    obs_blue = Observation(
        time=5.0, phase="TELEOP", remaining=100.0,
        robots={
            "C": RobotObs("C", "blue", 0.0, 0.0, math.pi, 0, ()),
            "D": RobotObs("D", "blue", 1.0, 1.0, math.pi, 0, ()),
        },
        hives={"blue": HiveObs("blue", 1, 0.0, False, 0, (0.32, -0.5),
                               ((0.6, -1.3), (0.0, -1.3)))},
        balls=(BallObs(1, "POLLEN", 0.0, -0.5), BallObs(2, "POLLEN", 0.0, 0.5)),
    )
    a_act = ScriptedPolicy("red", None).act(obs_red)["A"]
    c_act = ScriptedPolicy("blue", None).act(obs_blue)["C"]
    assert a_act.ball == 1
    assert c_act.ball == 1


# ---------------------------------------------------------------- 比赛 / 计分 / 搜索 / 评估
def test_human_alliance_works_with_custom_policies():
    pols = {
        "red": ScriptedPolicy("red", None),
        "blue": ScriptedPolicy("blue", None),
    }
    r = MatchRunner(seed=0, visuals=False, field_collision=False,
                    policies=pols, human_alliance="red")
    try:
        assert r.manual is not None
        assert r.manual.keys == ("A",)
    finally:
        r.close()


def test_boundary_tips_and_post_finish_guard():
    r = MatchRunner(seed=0, visuals=False, field_collision=False)
    try:
        ts = float(r.world.model.opt.timestep)
        # 刚好跨过 AUTO→TRANSITION 边界的翻转应计入 AUTO 而非 TRANSITION
        r.clock.t = r.clock.auto_s - ts * 0.5
        r.world._tips["red"] = 1
        r.step(ts)
        assert r.score.events[-1].phase == "AUTO"
        s = r.score.summary()["red"]
        assert s["auto_tips"] == 1
        assert s["auto_points"] + s["teleop_points"] == s["score"]

        # 刚好跨过 TELEOP→FINISHED 边界的翻转应计入 TELEOP
        r.clock.t = r.clock.total_s - ts * 0.5
        r.world._tips["blue"] = 1
        r.step(ts)
        assert r.finished is True
        blue_tips = [e for e in r.score.events
                     if e.alliance == "blue" and e.kind == "tip"]
        assert blue_tips[-1].phase == "TELEOP"

        # 终场后再调用 step() 不得改分
        before = r.score.summary()["blue"]["score"]
        r.world._tips["blue"] = 2
        r.step(ts)
        assert r.score.summary()["blue"]["score"] == before
    finally:
        r.close()


def test_freeze_robots_clears_executor_recovery_state():
    r = MatchRunner(seed=0, visuals=False, field_collision=False)
    try:
        ex = r.executors["A"]
        ex.recover_t = 0.8
        ex.stuck_t = 0.9
        ex.prog_t = 0.95
        ex.prog_pos = (0.1, 0.2)
        ex.replan_t = 0.5
        r._freeze_robots()
        assert ex.recover_t == 0.0
        assert ex.stuck_t == 0.0
        assert ex.prog_t == 0.0
        assert ex.prog_pos is None
        assert ex.replan_t == 0.0
    finally:
        r.close()


def test_search_quantise_supports_flower_reach_m_and_custom_space():
    base = {k: _quantise(k, (lo + hi) / 2.0)
            for k, (lo, hi, _, _) in SEARCH_SPACE.items()}
    nb = neighbours(base, only=["flower_reach_m"])
    assert len(nb) >= 1
    assert all(cand["flower_reach_m"] != base["flower_reach_m"] for cand in nb)

    custom = {"x": (0.0, 1.0, 0.25, False)}
    assert _quantise("x", 0.26, custom) == pytest.approx(0.25)
    assert len(neighbours({"x": 0.5}, space=custom)) == 2


def test_eval_cli_no_crash_on_zero_matches_or_disjoint_compare(tmp_path):
    assert eval_mod.main(["--n", "0", "--candidate-side", "red"]) == 0

    base = {
        "matches": [
            {"seed": 0, "winner": "red", "rp_total": 3, "tips": 4, "stuck": 0,
             "fouls": 0, "wall_s": 1.0,
             "red": {"score": 120, "rp": 3, "auto_points": 20,
                     "flower_points": 0, "garden_points": 0},
             "blue": {"score": 80, "rp": 0, "auto_points": 10,
                      "flower_points": 0, "garden_points": 0}},
        ]
    }
    p = tmp_path / "base.json"
    p.write_text(json.dumps(base), encoding="utf-8")
    # 无共同 seed：应返回 2 而不是 KeyError
    rc = eval_mod.main(["--n", "0", "--compare", str(p)])
    assert rc == 2

    # compare 对齐蓝方候选到 base 的蓝方分数（100 - 80 = +20，而非 100 - 120 = -20）
    cand_rows = [{
        **base["matches"][0],
        "candidate_side": "blue",
        "winner": "tie",
        "red": {**base["matches"][0]["red"], "score": 100},
        "blue": {**base["matches"][0]["blue"], "score": 100},
    }]
    cmp = eval_mod.compare(base["matches"], cand_rows)
    assert cmp["metrics"]["cand_score"]["mean"] == pytest.approx(20.0)


def test_policy_params_rejects_nan():
    with pytest.raises(ValueError):
        PolicyParams.from_dict({"roam_red": [float("nan"), 0.0]})


def test_utility_and_poach_filter_illegal_nectar_and_full_hopper():
    obs = Observation(
        time=10.0, phase="TELEOP", remaining=100.0,
        robots={
            "A": RobotObs("A", "red", 0.5, 0.0, 0.0, 4, ("POLLEN",) * 4),
            "C": RobotObs("C", "blue", 0.0, 0.0, 0.0, 4, ("POLLEN",) * 4),
            "D": RobotObs("D", "blue", 0.1, 0.0, 0.0, 0, ()),
        },
        hives={
            "red": HiveObs("red", 1, 180.0, False, 0, (-0.32, 0.5),
                           ((-0.6, 1.3), (0.0, 1.3))),
            "blue": HiveObs("blue", 1, 0.0, False, 0, (0.32, -0.5),
                            ((0.6, -1.3), (0.0, -1.3))),
        },
        balls=(BallObs(1, "NECTAR_red", 0.2, 0.0),),
    )
    # threat>=3 + goto(target=None) 不崩溃
    opt = score_action(obs, obs.robots["D"], Action("goto", target=None))
    assert math.isfinite(opt.utility)
    # 敌方 NECTAR 不得被 poach 或加入 collect 候选
    assert poach_ball(obs, "red", [obs.robots["D"]]) is None
    assert all(a.kind != "collect" for a in candidates(obs, obs.robots["D"]))
    # 满仓车不生成 collect 候选
    obs_pollen = Observation(
        time=10.0, phase="TELEOP", remaining=100.0,
        robots=obs.robots, hives=obs.hives,
        balls=(BallObs(2, "POLLEN", 0.2, 0.0),),
    )
    assert all(a.kind != "collect" for a in candidates(obs_pollen, obs_pollen.robots["C"]))
    chosen, opts = choose_actions(obs_pollen, ("C", "D"),
                                  {"C": Action("hold"), "D": Action()})
    assert opts["C"].action == chosen["C"]
    assert opts["D"].action == chosen["D"]


def test_manual_policy_set_axes_respects_key():
    m = ManualPolicy(("A", "B"))
    m.set_axes(vx=1.0, key="B")
    acts = m.act(None)  # type: ignore[arg-type]
    assert acts["A"].vx == pytest.approx(0.0)
    assert acts["B"].kind == "drive" and acts["B"].vx == pytest.approx(1.0)


# ---------------------------------------------------------------- Java AUTO / AUTO DSL / 配置
def test_java_drive_not_crippled_by_double_mecanum(tmp_path):
    """v0.8.0 回归：inner(dt) 先 _stop() 再二次调 _apply_mecanum 会把车速压死在 0.01 m/s。"""
    cfg = {"motors": {
        "lf": {"sim": "m_A0", "kind": "drive"},
        "rf": {"sim": "m_A1", "kind": "drive"},
        "lb": {"sim": "m_A2", "kind": "drive"},
        "rb": {"sim": "m_A3", "kind": "drive"},
    }}
    r = MatchRunner(seed=0, visuals=False, field_collision=False)
    try:
        jm = JavaMatch(cfg, 0, "X", tmp_path, tmp_path)
        jm.attach(r.world, r)
        jm._apply_cmd(r.world, {"seq": 1, "motors": [0.6, 0.6, 0.6, 0.6],
                                "servos": [], "finished": False})
        jm._driving = True
        p0 = r.world.data.xpos[r.world.robots["A"].body][:2].copy()
        ts = float(r.world.model.opt.timestep)
        for _ in range(int(1.0 / ts)):
            r.step(ts)
        p1 = r.world.data.xpos[r.world.robots["A"].body][:2]
        moved = float(np.linalg.norm(p1 - p0))
        assert moved > 0.5, f"Java 车速被双次 _apply_mecanum 压死：moved={moved:.4f} m"
    finally:
        r.close()


def test_shared_bus_close_allows_rmtree(tmp_path):
    d = tmp_path / "bus"
    with SharedBus(d) as bus:
        bus.create()
        bus.write_state(tick=1, sim_time=0.004, elapsed=0.004, active=True,
                        motor_counts=[0.0], sensors=[1.5], acked_seq=0)
    # Windows 下若 mmap 未关闭，rmtree 会抛 PermissionError
    shutil.rmtree(d)
    assert not d.exists()


def test_java_sensor_stride_with_imu(tmp_path):
    cfg = {
        "motors": {"lf": {"sim": "m_A0", "kind": "drive"}},
        "sensors": {
            "imu": {"sim": "imu_A", "kind": "imu"},
            "front": {"sim": "sensor_A_front", "kind": "distance"},
        },
    }
    jm = JavaMatch(cfg, 0, "X", tmp_path, tmp_path)
    kinds = jm._sensor_kind_map()
    assert kinds["imu_A"] == "imu"
    assert kinds["sensor_A_front"] == "distance"
    # imu 占 3 槽 (0,1,2)，所以 sensor_A_front 必须在索引 3
    off = 0
    sidx = {}
    for sim in jm.sensor_sim:
        sidx[sim] = off
        off += 3 if kinds.get(sim) == "imu" else 1
    assert sidx["imu_A"] == 0
    assert sidx["sensor_A_front"] == 3


def test_sensor_color_ignores_overhead_balls():
    w = MjMatch(seed=0, visuals=False, field_collision=False, with_robots=True)
    w.build()
    try:
        rob = w.robots["A"]
        sr = SensorReader(w, "red", {"sensor_A_color": "color"})
        # 把所有自由球抬到高空（模拟 HIVE 内球）
        for bid, rec in w.elements.items():
            if not rec["carried"] and not rec["disabled"]:
                qa = w._qpos_adr(bid)
                w.data.qpos[qa:qa + 3] = [float(w.data.xpos[rob.body][0]) + 0.3,
                                          float(w.data.xpos[rob.body][1]), 1.2]
        import mujoco
        mujoco.mj_forward(w.model, w.data)
        assert sr.read(["sensor_A_color"]) == [0.5]  # 地面灰，不误检高空球
    finally:
        w.close()


def test_auto_park_completes_on_arrival():
    raw = {
        "schema": "biobuzz.auto/1", "name": "park_test", "alliance": "red",
        "on_timeout": "fail",
        "robots": {"A": {"steps": [{"do": "park"}]}},
    }
    assert validate(raw) == []
    prog = build(raw)
    interp = AutoInterpreter(prog)
    x0, x1, y0, y1 = rules.LOADING_ZONE["red"]
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    obs = Observation(
        time=1.0, phase="AUTO", remaining=29.0,
        robots={"A": RobotObs("A", "red", cx, cy, 0.0, 0, ())},
    )
    interp.act(obs)
    snap = interp.snapshot()["robots"]["A"]
    assert snap["finished"] is True
    assert snap["failed"] is False


def test_auto_schema_rejects_nan_and_autosizes_wait_timeout():
    bad = {
        "schema": "biobuzz.auto/1", "name": "nan_test", "alliance": "red",
        "robots": {"A": {"steps": [{"do": "drive_to", "x": float("nan"), "y": 0.0}]}},
    }
    assert len(validate(bad)) > 0

    raw_wait = {
        "schema": "biobuzz.auto/1", "name": "wait_test", "alliance": "red",
        "robots": {"A": {"steps": [{"do": "wait", "seconds": 10.0}]}},
    }
    assert validate(raw_wait) == []
    prog = build(raw_wait, source="path_a.json")
    prog_b = build(raw_wait, source="path_b.json")
    assert prog.robots["A"].steps[0].timeout >= 10.0
    assert prog.fingerprint == prog_b.fingerprint


def test_robot_config_rejects_dcmotor_on_servo_and_duplicate_names(tmp_path):
    import robot_config as rc

    cfg = {
        "motors": {"dup": {"sim": "m_A0", "kind": "drive"}},
        "servos": {
            "dup": {"sim": "servo_A_hood", "range_deg": [0, 180]},
            "claw": {"sim": "servo_A_claw", "range_deg": [0, 180]},
        },
    }
    assert any("重名" in s for s in rc.validate(cfg))

    java = tmp_path / "Bad.java"
    java.write_text(
        'public class Bad { void f() { hardwareMap.get(DcMotor.class, "claw"); } }',
        encoding="utf-8",
    )
    issues = rc.cross_check(cfg, java)
    assert any("claw" in s for s in issues)


def test_guess_class_ignores_comments(tmp_path):
    sys.path.insert(0, str(ROOT))
    from run_java_auto import _guess_class

    p = tmp_path / "RealAuto.java"
    p.write_text(
        "/* Example class FakeClass */\n// class AlsoFake\n"
        "public class RealAuto extends LinearOpMode {}\n",
        encoding="utf-8",
    )
    assert _guess_class(p) == "RealAuto"


def test_sandbox_step_no_drift_at_01x():
    """0.1× 慢速下 n==0 时不能白跑一个子步，否则会快 25%。"""
    from biobuzz_sim.gui.sandbox import Sandbox

    class _FakeOpt:
        timestep = 1.0 / 240.0

    class _FakeModel:
        opt = _FakeOpt()

    class _FakeData:
        time = 0.0

    class _FakeWorld:
        model = _FakeModel()
        data = _FakeData()
        elements: dict = {}

        def step(self, dt):
            self.data.time += dt

    sb = Sandbox.__new__(Sandbox)
    sb.m = _FakeWorld()
    sb._sim_accum = 0.0
    sb.parked = {}
    sb.fire_queue = []
    sb._next_fire = 0.0

    # dt=0 不得推进
    sb.step(0.0)
    assert sb.m.data.time == 0.0
    # 300 帧 × (1/30 s × 0.1) = 1.0 s 精确对齐
    for _ in range(300):
        sb.step((1.0 / 30.0) * 0.1)
    assert sb.m.data.time == pytest.approx(1.0, abs=1e-6)
