"""Java AUTO 阶段 2：传感器回读、伺服、跑满 30 s、输出格式。

覆盖验收点：
  · 传感器用真实几何算值（距离走 raycast、IMU 用四元数）
  · 伺服不影响物理（曾经把它加进动力学把整车搞坏）
  · AUTO 一定跑满 30 s
  · 输出与 `run_auto.py` 同格式
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from biobuzz_sim.javaauto.sensors import SensorReader, imu_rpy, yaw_of  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


# ---------------------------------------------------------------- 传感器
def test_imu_rpy_identity():
    q = [1.0, 0.0, 0.0, 0.0]                 # w,x,y,z
    roll, pitch, yaw = imu_rpy(q, 0)
    assert roll == pytest.approx(0.0, abs=1e-9)
    assert pitch == pytest.approx(0.0, abs=1e-9)
    assert yaw == pytest.approx(0.0, abs=1e-9)


def test_imu_yaw_90_degrees():
    import math
    half = math.pi / 4
    q = [math.cos(half), 0.0, 0.0, math.sin(half)]
    assert yaw_of(q, 0) == pytest.approx(math.pi / 2, abs=1e-6)
    _, _, yaw = imu_rpy(q, 0)
    assert yaw == pytest.approx(math.pi / 2, abs=1e-6)


def test_sensor_reader_reads_distance():
    from biobuzz_sim.physics.mj_match import MjMatch
    w = MjMatch(seed=0, visuals=False, field_collision=True, with_robots=True)
    w.build()
    try:
        r = SensorReader(w, "red", {"sensor_A_front": "distance"})
        vals = r.read(["sensor_A_front"])
        assert len(vals) == 1
        assert 0.0 <= vals[0] <= SensorReader.MAX_RANGE
    finally:
        w.close()


def test_sensor_reader_imu_triple():
    from biobuzz_sim.physics.mj_match import MjMatch
    w = MjMatch(seed=0, visuals=False, field_collision=True, with_robots=True)
    w.build()
    try:
        r = SensorReader(w, "red", {"imu_A": "imu"})
        vals = r.read(["imu_A"])
        assert len(vals) == 3          # yaw / pitch / roll
    finally:
        w.close()


def test_sensor_reader_unknown_port_is_zero():
    from biobuzz_sim.physics.mj_match import MjMatch
    w = MjMatch(seed=0, visuals=False, field_collision=True, with_robots=True)
    w.build()
    try:
        r = SensorReader(w, "red", {})
        assert r.read(["nope"]) == [0.0]
    finally:
        w.close()


# ---------------------------------------------------------------- 伺服
def test_servo_joints_are_visual_only():
    """舵机必须是固定的视觉件：有 body、无 joint、不参与物理。

    2026-12-04 实测：给舵机加可动关节会让 MuJoCo 报
    「Nan/Inf or huge value in QACC」并毁掉整车物理。
    """
    import numpy as np
    from biobuzz_sim.physics.mj_match import MjMatch

    w = MjMatch(seed=0, visuals=False, field_collision=True, with_robots=True)
    w.build()
    try:
        # 物理量必须有限（没有 NaN）
        assert np.all(np.isfinite(w.data.qpos))
        # 舵机 body 存在，但不能有独立关节
        import mujoco
        for car in ("A", "C"):
            for part in ("hood", "claw"):
                bid = mujoco.mj_name2id(w.model, mujoco.mjtObj.mjOBJ_BODY,
                                        f"servo_{car}_{part}")
                assert bid >= 0, f"缺 servo_{car}_{part}"
                assert w.model.body_jntnum[bid] == 0
    finally:
        w.close()


def test_robot_drives_after_servo_addition():
    """加完舵机后，车必须还能正常开（曾经完全不动）。"""
    import numpy as np
    from biobuzz_sim.match.actions import Action
    from biobuzz_sim.match.policies import ScriptedPolicy
    from biobuzz_sim.match.runner import MatchRunner

    class _Null:
        def act(self, obs):
            return {k: Action() for k in ("A", "B")}

    r = MatchRunner(seed=0, visuals=False,
                    policies={"red": _Null(),
                              "blue": ScriptedPolicy("blue",
                                                     np.random.default_rng(0))})
    try:
        w = r.world
        rob = w.robots["A"]
        p0 = np.array(w.data.xpos[rob.body][:2])
        w.controller = lambda dt: w._apply_mecanum(rob, 1.0, 0.0, 0.0)
        for _ in range(200):
            w.step(0.004)
        moved = float(np.linalg.norm(np.array(w.data.xpos[rob.body][:2]) - p0))
        assert moved > 0.01, f"车没动（moved={moved}）"
        assert np.all(np.isfinite(w.data.qpos))
    finally:
        r.close()


# ---------------------------------------------------------------- 端到端
@pytest.mark.skipif(
    __import__("biobuzz_sim.javaauto.env", fromlist=["find_jdk"]).find_jdk()
    is None, reason="没有 JDK")
def test_java_auto_runs_full_30s_and_matches_run_auto_format(tmp_path):
    """完整验收：跑满 30 s、有 AUTO 分、输出结构与 run_auto.py 一致。"""
    import subprocess

    out = tmp_path / "r.json"
    r = subprocess.run(
        [sys.executable, str(ROOT / "run_java_auto.py"),
         str(ROOT / "examples" / "java" / "AutoPark.java"),
         "--config", str(ROOT / "examples" / "java" / "robot_config_A.yaml"),
         "--json", str(out)],
        capture_output=True, text=True, encoding="utf-8", errors="replace",
        timeout=900)
    assert r.returncode == 0, r.stdout + r.stderr
    data = json.loads(out.read_text(encoding="utf-8"))

    # 1) 跑满 30 s
    assert data["sim_seconds"] == pytest.approx(30.0, abs=0.5)
    assert data["ticks"] > 5000

    # 2) 有 AUTO 分
    auto = data["auto"]
    assert auto["ok"] is True
    assert auto["auto_points"] > 0

    # 3) 与 run_auto.py 同格式的字段
    required = {"alliance", "auto_points", "auto_time_s", "breakdown",
                "errors", "events", "file", "fingerprint", "mode", "ok",
                "program", "program_events", "seed", "steps"}
    assert required <= set(auto)
    assert auto["mode"] == "auto_only"
    assert auto["language"] == "java"
    assert set(auto["breakdown"]) == {"leave", "leave_points", "park",
                                      "park_points", "tips", "tip_points"}


@pytest.mark.skipif(
    __import__("biobuzz_sim.javaauto.env", fromlist=["find_jdk"]).find_jdk()
    is None, reason="没有 JDK")
def test_same_program_is_deterministic(tmp_path):
    """同一个 Java 程序跑两次，结果必须一致。

    2026-12-04：可视化时发现同一程序三次跑出两种轨迹（moved 1.1678 vs 1.4591）。
    根因是 tick 握手在「Java 写指令」与「Python 推进」之间漏步。
    改成 seq 确认 + tick 双重条件后固定。
    """
    import subprocess

    outs = []
    for i in range(2):
        p = tmp_path / f"r{i}.json"
        r = subprocess.run(
            [sys.executable, str(ROOT / "run_java_auto.py"),
             str(ROOT / "examples" / "java" / "AutoShoot.java"),
             "--config",
             str(ROOT / "examples" / "java" / "robot_config_A.yaml"),
             "--json", str(p)],
            capture_output=True, text=True, encoding="utf-8",
            errors="replace", timeout=900)
        assert r.returncode == 0, r.stdout + r.stderr
        outs.append(json.loads(p.read_text(encoding="utf-8")))
    a, b = outs
    assert a["auto"]["auto_points"] == b["auto"]["auto_points"]
    assert a["auto"]["breakdown"] == b["auto"]["breakdown"]
    assert a["moved_m"] == b["moved_m"]
    # 这条程序已知能翻开一次 HIVE
    assert a["auto"]["breakdown"]["tips"] == 1
