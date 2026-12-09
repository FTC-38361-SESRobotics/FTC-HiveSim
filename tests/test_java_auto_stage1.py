"""Java AUTO 阶段 1：shim 硬件行为、共享内存、主循环。

只测「不需要跑 MuJoCo 全场比赛」的部分；端到端另有集成测试。
"""
from __future__ import annotations

import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from biobuzz_sim.javaauto.bus import (CMD_HEADER, MAGIC, STATE_HEADER,
                                      SharedBus)
from biobuzz_sim.javaauto.runner import (HALF_TRACK, MAX_WZ, WHEEL_SPEED,
                                         wheels_to_body, wheels_to_vx_wz)


# ---------------------------------------------------------------- 运动学
def test_all_forward_goes_forward():
    vx, wz = wheels_to_vx_wz([1.0, 1.0, 1.0, 1.0])
    assert vx == pytest.approx(WHEEL_SPEED, rel=1e-6)
    assert wz == pytest.approx(0.0, abs=1e-9)


def test_all_reverse():
    vx, wz = wheels_to_vx_wz([-1.0, -1.0, -1.0, -1.0])
    assert vx == pytest.approx(-WHEEL_SPEED, rel=1e-6)
    assert wz == pytest.approx(0.0, abs=1e-9)


def test_strafe_left_positive_vy():
    _, vy, _ = wheels_to_body([-1.0, 1.0, 1.0, -1.0])
    assert vy > 0.0


def test_spin_in_place_left():
    """左转必须能转 —— 曾因乘了 abs(lin) 导致原地转 wz=0。"""
    vx, wz = wheels_to_vx_wz([1.0, -1.0, 1.0, -1.0])
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert wz > 1.0


def test_spin_in_place_right():
    vx, wz = wheels_to_vx_wz([-1.0, 1.0, -1.0, 1.0])
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert wz < -1.0


def test_one_side_forward_curves():
    vx, wz = wheels_to_vx_wz([1.0, 0.0, 1.0, 0.0])   # +x 侧动
    assert vx > 0
    assert wz > 0


def test_stop_is_zero():
    assert wheels_to_vx_wz([0.0, 0.0, 0.0, 0.0]) == (0.0, 0.0)


def test_wz_is_clamped():
    _, wz = wheels_to_vx_wz([1.0, -1.0, 1.0, -1.0])
    assert abs(wz) <= MAX_WZ + 1e-9


def test_short_motor_list_is_safe():
    assert wheels_to_vx_wz([1.0, 1.0]) == (0.0, 0.0)


def test_half_track_matches_model():
    from biobuzz_sim.physics.robot_model import ROBOT_W
    assert HALF_TRACK == pytest.approx(ROBOT_W / 2 + 0.005)


# ---------------------------------------------------------------- 共享内存
def test_bus_roundtrip(tmp_path):
    bus = SharedBus(tmp_path)
    bus.create()
    bus.write_state(tick=7, sim_time=0.028, elapsed=0.028, active=True,
                    motor_counts=[1.0, 2.0], sensors=[3.0], acked_seq=5)
    # 用原始字节验证布局（Java 侧按同样的偏移读）
    raw = (tmp_path / "state.bin").read_bytes()
    magic, tick, sim_time, elapsed, active, n_motor, acked = \
        STATE_HEADER.unpack_from(raw, 0)
    assert magic == MAGIC
    assert tick == 7
    assert sim_time == pytest.approx(0.028)
    assert active == pytest.approx(1.0)
    assert n_motor == 2
    assert acked == 5           # 与写入时一致


def test_bus_write_then_read_cmd_python_side(tmp_path):
    """Python 自己写一条 cmd，再读回来 —— 验证两端布局一致。"""
    bus = SharedBus(tmp_path)
    bus.create()
    buf = bytearray(SharedBus.SIZE)
    CMD_HEADER.pack_into(buf, 0, MAGIC, 1, 4)
    off = CMD_HEADER.size
    for v in (0.5, -0.5, 1.0, -1.0):
        struct.pack_into("<d", buf, off, v)
        off += 8
    struct.pack_into("<i", buf, off, 0)      # n_servo
    off += 4
    struct.pack_into("<i", buf, off, 0)      # flags
    (tmp_path / "cmd.bin").write_bytes(bytes(buf))
    cmd = bus.read_cmd()
    assert cmd["seq"] == 1
    assert cmd["motors"] == [0.5, -0.5, 1.0, -1.0]
    assert cmd["servos"] == []
    assert cmd["finished"] is False


def test_bus_rejects_bad_magic(tmp_path):
    bus = SharedBus(tmp_path)
    bus.create()
    (tmp_path / "cmd.bin").write_bytes(b"\xff" * 64)
    with pytest.raises(ValueError):
        bus.read_cmd()


# ---------------------------------------------------------------- 编译链路
def test_full_shim_compiles():
    """shim 全部源码必须能编过（含 JavaLauncher）。"""
    from biobuzz_sim.javaauto.env import find_jdk
    import subprocess
    import tempfile

    jdk = find_jdk()
    if jdk is None:
        pytest.skip("没有 JDK")
    src = Path(__file__).resolve().parents[1] / "java_shim" / "src"
    srcs = [str(p) for p in src.rglob("*.java")]
    with tempfile.TemporaryDirectory() as tmp:
        r = subprocess.run(
            [str(jdk / "bin" / "javac.exe"), "-encoding", "UTF-8",
             "-d", tmp, *srcs],
            capture_output=True, text=True, encoding="utf-8", errors="replace")
        assert r.returncode == 0, r.stderr
        assert list(Path(tmp).rglob("JavaLauncher.class"))


def test_example_programs_compile():
    from biobuzz_sim.javaauto.env import find_jdk
    import subprocess
    import tempfile

    jdk = find_jdk()
    if jdk is None:
        pytest.skip("没有 JDK")
    root = Path(__file__).resolve().parents[1]
    srcs = [str(p) for p in (root / "java_shim" / "src").rglob("*.java")]
    with tempfile.TemporaryDirectory() as tmp:
        r = subprocess.run(
            [str(jdk / "bin" / "javac.exe"), "-encoding", "UTF-8",
             "-d", tmp, *srcs],
            capture_output=True, text=True, encoding="utf-8", errors="replace")
        assert r.returncode == 0, r.stderr
        for java in (root / "examples" / "java").glob("*.java"):
            r = subprocess.run(
                [str(jdk / "bin" / "javac.exe"), "-encoding", "UTF-8",
                 "-cp", tmp, "-d", tmp, str(java)],
                capture_output=True, text=True, encoding="utf-8",
                errors="replace")
            assert r.returncode == 0, f"{java.name}:\n{r.stderr}"


# ---------------------------------------------------------------- 端到端
@pytest.mark.slow
def test_end_to_end_robot_moves():
    """真跑一次：Java 程序让车动起来，且 sleep 绑模拟时钟。

    这条最关键 —— 它同时验证了「功率送达 MuJoCo」「controller 没被内置 AI
    覆盖」「sleep 走模拟时钟」三件事。任一坏掉都会让 moved_m 变成 0。
    """
    import json
    import subprocess

    from biobuzz_sim.javaauto.env import find_jdk

    if find_jdk() is None:
        pytest.skip("没有 JDK")
    root = Path(__file__).resolve().parents[1]
    r = subprocess.run(
        [sys.executable, str(root / "run_java_auto.py"),
         str(root / "examples" / "java" / "DriveBack.java"),
         "--config", str(root / "examples" / "java" / "robot_config_A.yaml")],
        capture_output=True, text=True, encoding="utf-8", errors="replace",
        timeout=600)
    assert r.returncode == 0, r.stdout + r.stderr
    start = r.stdout.index("{")
    data = json.loads(r.stdout[start:])
    assert data["ok"] is True
    assert data["returncode"] == 0
    # DriveBack 只跑 0.4 s → 约 100 个 4 ms 控制周期
    assert data["ticks"] > 50
    # 车必须真的动了
    assert data["moved_m"] > 0.05, f"车没动：{data}"


@pytest.mark.slow
def test_autoshoot_pinpoint_compiles_and_runs():
    """闭环 Pinpoint 例程：与 AutoShoot 一样能编过并跑完（不强制 ≥26 分）。"""
    import json
    import subprocess

    from biobuzz_sim.javaauto.env import find_jdk

    if find_jdk() is None:
        pytest.skip("没有 JDK")
    root = Path(__file__).resolve().parents[1]
    r = subprocess.run(
        [sys.executable, str(root / "run_java_auto.py"),
         str(root / "examples" / "java" / "AutoShootPinpoint.java"),
         "--config", str(root / "examples" / "java" /
                         "robot_config_A_pinpoint.yaml"),
         "--seed", "0"],
        capture_output=True, text=True, encoding="utf-8", errors="replace",
        timeout=900)
    assert r.returncode == 0, r.stdout + r.stderr
    start = r.stdout.index("{")
    data = json.loads(r.stdout[start:])
    assert data["ok"] is True
    assert data["returncode"] == 0
