"""端口映射与 Java 编译链路的测试（阶段 0）。

锁死两件事：
1. 端口映射表的校验能抓住真实用户会犯的错（重名/端口不存在/类别不符）；
2. Java 交叉检查能从 `.java` 里正确抽出 hardwareMap 使用，
   —— 这里踩过两个真 bug：正则把 `Servo.class` 拆成 `class`，
   以及「电机当舵机用」的方向判断写反。
"""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import robot_config as rc  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE_JAVA = ROOT / "examples" / "java" / "PushbotStyleAuto.java"
EXAMPLE_CFG = ROOT / "examples" / "java" / "robot_config_A.yaml"


# ---------------------------------------------------------------- 端口表
def test_port_tables_are_consistent():
    """每个电机端口的关节名必须唯一，且 kind 与环节对应。"""
    joints = [v[0] for v in rc.MOTOR_ONLY.values()]
    assert len(joints) == len(set(joints))
    for sim, (joint, kind) in rc.MOTOR_ONLY.items():
        assert kind in ("drive", "intake", "launch")
        assert joint.startswith(("wheel_", "intake_", "launch_"))
    assert all(v[1] == "servo" for v in rc.SERVO_PORTS.values())
    # 传感器名与类别
    assert rc.SENSOR_PORTS["imu_A"] == "imu"
    assert rc.SENSOR_PORTS["sensor_A_front"] == "distance"


def test_every_car_has_full_port_set():
    for car in ("A", "B", "C", "D"):
        assert f"m_{car}0" in rc.MOTOR_PORTS
        assert f"m_{car}_launch1" in rc.MOTOR_PORTS
        assert f"imu_{car}" in rc.SENSOR_PORTS


# ---------------------------------------------------------------- 配置校验
def test_example_config_valid():
    cfg = rc.load_and_check(EXAMPLE_CFG)
    assert cfg["motors"]["leftFront"]["sim"] == "m_A0"


def test_duplicate_port_rejected():
    cfg = {"motors": {"a": {"sim": "m_A0", "kind": "drive"},
                      "b": {"sim": "m_A0", "kind": "drive"}}}
    issues = rc.validate(cfg)
    assert any("占用" in i for i in issues)


def test_unknown_port_rejected():
    cfg = {"motors": {"a": {"sim": "m_Z9", "kind": "drive"}}}
    assert any("不是合法的电机端口" in i for i in rc.validate(cfg))


def test_kind_mismatch_rejected():
    """把进料电机声明成 drive —— 用户很可能这么写错。"""
    cfg = {"motors": {"a": {"sim": "m_A_intake", "kind": "drive"}}}
    issues = rc.validate(cfg)
    assert any("不符" in i for i in issues)


def test_sensor_kind_mismatch_rejected():
    cfg = {"sensors": {"x": {"sim": "imu_A", "kind": "distance"}}}
    assert any("不符" in i for i in rc.validate(cfg))


def test_servo_requires_range():
    cfg = {"servos": {"hood": {"sim": "servo_A_hood"}}}
    assert any("range_deg" in i for i in rc.validate(cfg))


def test_motor_port_in_servo_section_rejected():
    cfg = {"servos": {"x": {"sim": "m_A0", "range_deg": [0, 180]}}}
    assert any("不是合法的舵机端口" in i for i in rc.validate(cfg))


# ---------------------------------------------------------------- Java 交叉检查
def test_scan_java_extracts_device_classes():
    """必须扫出真实类名，不能是 `class`（2026-12-04 的真 bug）。"""
    found = rc.scan_java(EXAMPLE_JAVA)
    assert found["leftFront"] == ["DcMotor"]
    assert found["hood"] == ["Servo"]
    assert found["distanceFront"] == ["DistanceSensor"]
    assert "class" not in {c for v in found.values() for c in v}


def test_scan_ignores_comments():
    tmp = EXAMPLE_JAVA.parent / "_tmp_comment_test.java"
    tmp.write_text(
        "// hardwareMap.get(DcMotor.class, \"ghost\")\n"
        "/* hardwareMap.get(Servo.class, \"ghost2\") */\n"
        "class X {}\n", encoding="utf-8")
    try:
        found = rc.scan_java(tmp)
        assert found == {}
    finally:
        tmp.unlink(missing_ok=True)


def test_cross_check_ok():
    cfg = rc.load_and_check(EXAMPLE_CFG)
    assert rc.cross_check(cfg, EXAMPLE_JAVA) == []


def test_cross_check_catches_typo():
    cfg = rc.load_and_check(EXAMPLE_CFG)
    tmp = EXAMPLE_JAVA.parent / "_tmp_typo.java"
    text = EXAMPLE_JAVA.read_text(encoding="utf-8")
    text = text.replace('"shooter"', '"shooterTypo"')
    tmp.write_text(text, encoding="utf-8")
    try:
        issues = rc.cross_check(cfg, tmp)
        assert any("shooterTypo" in i for i in issues)
    finally:
        tmp.unlink(missing_ok=True)


def test_cross_check_catches_wrong_type():
    """把电机当舵机取 —— 方向判断曾写反过。"""
    cfg = rc.load_and_check(EXAMPLE_CFG)
    tmp = EXAMPLE_JAVA.parent / "_tmp_type.java"
    text = EXAMPLE_JAVA.read_text(encoding="utf-8")
    text = text.replace('hardwareMap.get(DcMotor.class, "leftFront")',
                        'hardwareMap.get(Servo.class, "leftFront")')
    tmp.write_text(text, encoding="utf-8")
    try:
        issues = rc.cross_check(cfg, tmp)
        assert any("leftFront" in i and "Servo" in i for i in issues)
    finally:
        tmp.unlink(missing_ok=True)


# ---------------------------------------------------------------- 编译链路
def test_shim_sources_exist():
    shim = ROOT / "java_shim" / "src"
    files = list(shim.rglob("*.java"))
    assert len(files) >= 7
    names = {p.name for p in files}
    assert {"LinearOpMode.java", "DcMotor.java", "Servo.java",
            "HardwareMap.java"} <= names


@pytest.mark.parametrize("flag", [True])
def test_environment_check_passes(flag):
    """真正的端到端验证：找 JDK、编 shim、编 FTC 风格示例。

    没装 JDK 的机器上跳过（不把它变成硬依赖）。
    """
    import subprocess

    jdk, _src = rc_jdk()
    if jdk is None:
        pytest.skip("本机没有 JDK，跳过编译验证")
    r = subprocess.run(
        [sys.executable, str(ROOT / "tools" / "env_check_java.py"),
         "--compile-example"],
        capture_output=True, text=True, encoding="utf-8", errors="replace")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "示例编译通过" in r.stdout


def rc_jdk():
    sys.path.insert(0, str(ROOT / "tools"))
    from env_check_java import find_jdk
    return find_jdk()
