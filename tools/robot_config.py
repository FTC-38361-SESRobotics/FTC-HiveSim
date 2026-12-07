"""机器人端口映射：把用户 Driver Station 的配置名对到模拟器端口。

设计见 `docs/JAVA_AUTO.md`。核心决定（2026-12-04，用户拍板）：
**端口用途由用户显式指定，不做自动猜测** —— 猜错不会报错，会静默地
转错轮子，很难发现；而真实机器人上端口接错本来就要重新接线。

    python tools/robot_config.py --check my_robot.yaml
    python tools/robot_config.py --check my_robot.yaml --java TeamCode/Auto.java

校验分两层：
  1. **配置自身**：名字合法、kind 与 sim 匹配、无重复占用；
  2. **与 Java 交叉**（`--java`）：程序里 hardwareMap.get(...) 用到的每个
     名字都必须在表里 —— 把「程序里写错名字」从运行时静默失败
     变成编译前的明确报错。
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# ---------------------------------------------------------------- 端口真源
# 电机：sim 名 -> (关节, 类别)
MOTOR_PORTS: Dict[str, Tuple[str, str]] = {}
for _car in ("A", "B", "C", "D"):
    for _i in range(4):
        MOTOR_PORTS[f"m_{_car}{_i}"] = (f"wheel_{_car}{_i}_j", "drive")
    MOTOR_PORTS[f"m_{_car}_intake"] = (f"intake_{_car}0", "intake")
    MOTOR_PORTS[f"m_{_car}_intake2"] = (f"intake_{_car}1", "intake")
    MOTOR_PORTS[f"m_{_car}_launch0"] = (f"launch_{_car}0", "launch")
    MOTOR_PORTS[f"m_{_car}_launch1"] = (f"launch_{_car}1", "launch")
    # 舵机：阶段 1 会在 MJCF 里加 position 执行器
    MOTOR_PORTS[f"servo_{_car}_hood"] = (f"servo_{_car}_hood_j", "servo")
    MOTOR_PORTS[f"servo_{_car}_claw"] = (f"servo_{_car}_claw_j", "servo")

SERVO_PORTS = {k: v for k, v in MOTOR_PORTS.items()
               if v[1] == "servo"}
MOTOR_ONLY = {k: v for k, v in MOTOR_PORTS.items() if v[1] != "servo"}

# 传感器：sim 名 -> kind
SENSOR_PORTS: Dict[str, str] = {}
for _car in ("A", "B", "C", "D"):
    SENSOR_PORTS[f"sensor_{_car}_front"] = "distance"
    SENSOR_PORTS[f"sensor_{_car}_color"] = "color"
    SENSOR_PORTS[f"sensor_{_car}_touch"] = "touch"
    SENSOR_PORTS[f"imu_{_car}"] = "imu"
    SENSOR_PORTS[f"sensor_{_car}_pinpoint"] = "pinpoint"

SECTIONS = ("motors", "servos", "sensors")

# Java 里 hardwareMap.get(Xxx.class, "name") 的粗扫正则。
# 2026-12-04 修：原来把 `(?:\.class)?` 放在类名捕获组**之后**，
# 结果 `Servo.class` 被拆成 cls="Servo"、`(?:\.class)?` 匹配到 ".class"，
# 但更常见的是整段被回溯成 cls="class" —— 类型检查因此全部失效。
# 正确写法：先捕类名，再可选地吃掉 `.class`。
_HM_RE = re.compile(
    r"hardwareMap\s*\.\s*get\s*\(\s*([A-Za-z_][\w.]*?)\s*\.\s*class\s*,"
    r"\s*\"([^\"]+)\"\s*\)")
# 兼容写成 hardwareMap.get(DcMotor.class, "x") 之外、
# 省略 .class 的少见写法（Kotlin 风格）
_HM_RE_ALT = re.compile(
    r"hardwareMap\s*\.\s*get\s*\(\s*([A-Za-z_][\w.]*)\s*,\s*\"([^\"]+)\"\s*\)")
# FTC 设备类 -> 配置段
_CLASS_TO_SECTION = {
    "DcMotor": "motors",
    "DcMotorEx": "motors",
    "DcMotorSimple": "motors",
    "Motor": "motors",
    "Servo": "servos",
    "ServoEx": "servos",
    "CRServo": "servos",
    "CRServoEx": "servos",
    "ServoController": "servos",
    "CRServoController": "servos",
    "DistanceSensor": "sensors",
    "ColorSensor": "sensors",
    "ColorRangeSensor": "sensors",
    "OpticalDistanceSensor": "sensors",
    "TouchSensor": "sensors",
    "DigitalChannel": "sensors",
    "AnalogInput": "sensors",
    "IMU": "sensors",
    "BNO055IMU": "sensors",
    "GoBildaPinpointDriver": "sensors",
    "Limelight3A": "sensors",
}


class ConfigError(Exception):
    def __init__(self, issues: List[str]):
        self.issues = issues
        super().__init__("；".join(issues))


def _load(path: Path):
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise ConfigError([f"无法读取 {path}: {exc}"]) from exc
    if path.suffix.lower() in (".yaml", ".yml"):
        try:
            import yaml
        except ImportError as exc:                      # pragma: no cover
            raise ConfigError(["未安装 PyYAML，请改用 .json"]) from exc
        try:
            return yaml.safe_load(text)
        except Exception as exc:                        # noqa: BLE001
            raise ConfigError([f"YAML 解析失败: {exc}"]) from exc
    try:
        return json.loads(text)
    except json.JSONDecodeError as exc:
        raise ConfigError([f"JSON 解析失败: {exc}"]) from exc


def _short_class(fqcn: str) -> str:
    return fqcn.rsplit(".", 1)[-1]


def validate(cfg) -> List[str]:
    """配置自检。返回问题列表（空 = 通过）。"""
    issues: List[str] = []
    if not isinstance(cfg, dict):
        return ["配置必须是对象"]

    used: Dict[str, str] = {}
    used_names: Dict[str, str] = {}
    for section in SECTIONS:
        items = cfg.get(section) or {}
        if not isinstance(items, dict):
            issues.append(f"{section}: 必须是 {{名字: 配置}} 形式的对象")
            continue
        for name, spec in items.items():
            where = f"{section}.{name}"
            if name in used_names:
                issues.append(f"{where}: 设备名 {name!r} 与 {used_names[name]} 重名")
            else:
                used_names[name] = where
            if not isinstance(spec, dict):
                issues.append(f"{where}: 必须是对象")
                continue
            sim = spec.get("sim")
            if not sim:
                issues.append(f"{where}: 缺少 sim（模拟器端口名）")
                continue
            if section in ("motors", "servos"):
                table = MOTOR_ONLY if section == "motors" else SERVO_PORTS
                if sim not in table:
                    issues.append(f"{where}: sim={sim!r} 不是合法的"
                                  f"{'电机' if section == 'motors' else '舵机'}端口"
                                  f"（可选 {len(table)} 个之一）")
                    continue
                expect_kind = table[sim][1]
                if section == "servos":
                    if expect_kind != "servo":
                        issues.append(f"{where}: {sim} 不是舵机端口")
                else:
                    kind = spec.get("kind", expect_kind)
                    if kind not in ("drive", "intake", "launch"):
                        issues.append(f"{where}: kind={kind!r} 不合法"
                                      "（drive/intake/launch）")
                    elif kind != expect_kind:
                        issues.append(f"{where}: kind={kind!r} 与端口 {sim} "
                                      f"的实际类别 {expect_kind!r} 不符")
                    if "inverted" in spec and not isinstance(
                            spec["inverted"], bool):
                        issues.append(f"{where}: inverted 必须是布尔值"
                                      f"（true=接线反了），当前 {spec['inverted']!r}")
            else:
                if sim not in SENSOR_PORTS:
                    issues.append(f"{where}: sim={sim!r} 不是合法的传感器端口")
                    continue
                kind = spec.get("kind")
                if kind and kind != SENSOR_PORTS[sim]:
                    issues.append(f"{where}: kind={kind!r} 与端口 {sim} "
                                  f"的类别 {SENSOR_PORTS[sim]!r} 不符")
            owner = used.get(sim)
            if owner:
                issues.append(f"{where}: 端口 {sim} 已被 {owner} 占用")
            else:
                used[sim] = where

    for section, name in (("servos", "range_deg"),):
        for n, spec in (cfg.get(section) or {}).items():
            if isinstance(spec, dict) and name not in spec:
                issues.append(f"{section}.{n}: 缺少 {name}（舵机行程）")
    return issues


def scan_java(path: Path) -> Dict[str, List[str]]:
    """粗扫 Java 源码里的 hardwareMap.get 调用。

    返回 {名字: [设备类, ...]}。不追求完美解析 —— 目标是抓住
    「程序里用到的名字」，硬编码的字符串字面量已经覆盖绝大多数写法。
    """
    text = path.read_text(encoding="utf-8", errors="replace")
    text = _strip_comments(text)
    found: Dict[str, List[str]] = {}
    for cls, name in _HM_RE.findall(text):
        found.setdefault(name, []).append(_short_class(cls))
    # 备用正则会额外匹配到 `.class` 里的 `class`，所以只在主正则什么都没
    # 扫到时才启用，避免污染类型判断。
    if not found:
        for cls, name in _HM_RE_ALT.findall(text):
            found.setdefault(name, []).append(_short_class(cls))
    return found


def _strip_comments(text: str) -> str:
    """去掉行注释和块注释，避免把注释里的示例名字当成真实使用。"""
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    return text


def cross_check(cfg, java_path: Path) -> List[str]:
    """配置 ↔ Java 交叉检查：程序用到的名字必须在表里，且类别对得上。"""
    issues: List[str] = []
    used = scan_java(java_path)
    if not used:
        return []
    declared = {}
    for section in SECTIONS:
        for name, spec in ((cfg.get(section) or {}) if isinstance(cfg, dict) else {}).items():
            if isinstance(spec, dict):
                declared[name] = section
    for name, classes in sorted(used.items()):
        if name not in declared:
            issues.append(f"Java: hardwareMap.get(...,\"{name}\") 在配置表里找不到")
            continue
        section = declared[name]
        for cls in classes:
            want = _CLASS_TO_SECTION.get(cls)
            if want is None:
                continue                     # 不认识的类不判
            if want != section:
                issues.append(f"Java: \"{name}\" 被当作 {cls} 使用，"
                              f"但配置里放在 {section} 段")
    return issues


def load_and_check(path: Path, java: Optional[Path] = None):
    cfg = _load(path)
    issues = validate(cfg)
    if java is not None and not issues:
        issues += cross_check(cfg, java)
    if issues:
        raise ConfigError(issues)
    return cfg


def summarize(cfg) -> str:
    lines = [f"配置名：{cfg.get('name', '（未命名）')}"]
    for section in SECTIONS:
        items = cfg.get(section) or {}
        lines.append(f"  {section}: {len(items)} 个")
        for name, spec in items.items():
            sim = spec.get("sim") if isinstance(spec, dict) else "?"
            kind = spec.get("kind", "") if isinstance(spec, dict) else ""
            lines.append(f"    {name:16s} → {sim:22s} {kind}")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="机器人端口映射校验")
    ap.add_argument("config", nargs="?", default=None,
                    help="robot_config.yaml / .json（--list-ports 时可省）")
    ap.add_argument("--java", default=None,
                    help="同时交叉检查这个 .java 里用到的硬件名")
    ap.add_argument("--list-ports", action="store_true",
                    help="列出所有可用的模拟器端口名")
    args = ap.parse_args(argv)

    if args.list_ports:
        print("电机端口：")
        for k, (j, kind) in sorted(MOTOR_ONLY.items()):
            print(f"  {k:22s} 关节 {j:20s} {kind}")
        print("舵机端口：")
        for k, (j, _kind) in sorted(SERVO_PORTS.items()):
            print(f"  {k:22s} 关节 {j}")
        print("传感器端口：")
        for k, kind in sorted(SENSOR_PORTS.items()):
            print(f"  {k:22s} {kind}")
        return 0

    if args.config is None:
        ap.error("需要 config 文件（或加 --list-ports 只列端口）")

    try:
        cfg = load_and_check(Path(args.config),
                             Path(args.java) if args.java else None)
    except ConfigError as exc:
        print(f"端口映射不合法（{len(exc.issues)} 处问题）：", file=sys.stderr)
        for issue in exc.issues:
            print(f"  - {issue}", file=sys.stderr)
        return 1
    print(summarize(cfg))
    print("\n✅ 校验通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
