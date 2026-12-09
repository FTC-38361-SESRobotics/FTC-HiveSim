"""验收自动化：pytest / Java AUTO / CAD / 环境探测。"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

ROOT = Path(__file__).resolve().parents[3]  # local/


def _py() -> str:
    return sys.executable


def run_cmd(args: List[str], cwd: Optional[Path] = None,
            timeout: Optional[float] = None
            ) -> Tuple[int, str, str, float]:
    t0 = time.perf_counter()
    try:
        p = subprocess.run(
            args, cwd=str(cwd or ROOT),
            capture_output=True, text=True, encoding="utf-8",
            errors="replace", timeout=timeout,
            env={**os.environ, "PYTHONPATH": str(ROOT / "src")},
        )
        return p.returncode, p.stdout or "", p.stderr or "", time.perf_counter() - t0
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or "") if isinstance(e.stdout, str) else ""
        err = (e.stderr or "") if isinstance(e.stderr, str) else "timeout"
        return 124, out, err, time.perf_counter() - t0


def probe_env() -> Tuple[bool, str]:
    lines = []
    try:
        from biobuzz_sim import __version__
        lines.append(f"biobuzz_sim = {__version__}")
    except Exception as e:  # noqa: BLE001
        return False, f"import biobuzz_sim 失败: {e}"
    try:
        from biobuzz_sim.javaauto.env import find_jdk
        jdk = find_jdk()
        lines.append(f"JDK = {jdk if jdk else '（未找到 — Java 项会跳过/失败）'}")
        ok_jdk = jdk is not None
    except Exception as e:  # noqa: BLE001
        lines.append(f"JDK 探测异常: {e}")
        ok_jdk = False
    lines.append(f"ROOT = {ROOT}")
    lines.append(f"Python = {sys.version.split()[0]}  {sys.executable}")
    # CAD flag
    man = (ROOT / "src/biobuzz_sim/assets/robots/gobilda_starterbot_mecanum"
           / "meshes/parts/manifest.json")
    if man.is_file():
        data = json.loads(man.read_text(encoding="utf-8"))
        lines.append(f"use_cad_frame = {data.get('use_cad_frame')}")
        lines.append(f"use_cad_wheels = {data.get('use_cad_wheels')}")
        lines.append(f"use_cad_intake_launcher = {data.get('use_cad_intake_launcher')}")
    else:
        lines.append("manifest.json 缺失")
    return True, "\n".join(lines) + ("" if ok_jdk else "\n[提示] 无 JDK 时 REG03–05 / C 不可自动跑")


def probe_cad_frame() -> Tuple[bool, str]:
    man = (ROOT / "src/biobuzz_sim/assets/robots/gobilda_starterbot_mecanum"
           / "meshes/parts/manifest.json")
    if not man.is_file():
        return False, "manifest.json 不存在"
    data = json.loads(man.read_text(encoding="utf-8"))
    if not data.get("use_cad_frame"):
        return False, "use_cad_frame 仍为 false"
    from biobuzz_sim.physics.robot_model import build_simple_robot
    rb = build_simple_robot("A", "robot_A", 0.0, 0.0, cad_mesh=True)
    has_frame = ("cad_frame" in rb.xml) or ("sb_frame" in rb.xml)
    has_wheel_cad = "wheel_A0_cad" in rb.xml
    has_rollers = "wheel_A0_r0_g" in rb.xml
    has_motor = "robot_A_motor0" in rb.xml
    blob = "starterbot_body" in rb.xml
    ok = (has_frame and has_wheel_cad and has_rollers and has_motor
          and not blob and bool(data.get("use_cad_wheels")))
    detail = (
        f"use_cad_frame={data.get('use_cad_frame')} "
        f"use_cad_wheels={data.get('use_cad_wheels')}\n"
        f"xml cad_frame/sb_frame={has_frame}\n"
        f"xml wheel CAD={has_wheel_cad} (期望 True)\n"
        f"xml rollers={has_rollers} motors={has_motor}\n"
        f"xml voxel blob={blob} (期望 False)"
    )
    return ok, detail


def run_pytest(paths: List[str], timeout: float = 300.0) -> Tuple[bool, str]:
    args = [_py(), "-m", "pytest", "-q", "--tb=line", *paths]
    code, out, err, dt = run_cmd(args, timeout=timeout)
    blob = (out + "\n" + err).strip()
    tail = "\n".join(blob.splitlines()[-40:])
    ok = code == 0 and "failed" not in blob.lower().split("passed")[-1] if "passed" in blob.lower() else code == 0
    # simpler: exit code
    ok = code == 0
    return ok, f"exit={code}  wall={dt:.1f}s\n{tail}"


def run_java_auto(java_rel: str, cfg_rel: str, seed: int = 0,
                  min_points: int = 26, min_tips: int = 1,
                  timeout: float = 240.0
                  ) -> Tuple[bool, str]:
    from biobuzz_sim.javaauto.env import find_jdk
    if find_jdk() is None:
        return False, "无 JDK，跳过/失败"
    out_json = ROOT / "logs" / f"_accept_{Path(java_rel).stem}_{seed}.json"
    out_json.parent.mkdir(parents=True, exist_ok=True)
    args = [
        _py(), str(ROOT / "run_java_auto.py"),
        str(ROOT / java_rel),
        "--config", str(ROOT / cfg_rel),
        "--seed", str(seed),
        "--json", str(out_json),
    ]
    code, out, err, dt = run_cmd(args, timeout=timeout)
    if code != 0 or not out_json.is_file():
        return False, f"exit={code} wall={dt:.1f}s\n{(out+err)[-2000:]}"
    data = json.loads(out_json.read_text(encoding="utf-8"))
    auto = data.get("auto") or {}
    pts = int(auto.get("auto_points") or 0)
    bd = auto.get("breakdown") or {}
    tips = int(bd.get("tips") or 0)
    moved = float(data.get("moved_m") or 0.0)
    ok = pts >= min_points and tips >= min_tips
    detail = (
        f"auto_points={pts} (需≥{min_points})  tips={tips} (需≥{min_tips})\n"
        f"breakdown={bd}\n"
        f"moved_m={moved:.3f}  wall={dt:.1f}s  json={out_json.name}"
    )
    return ok, detail


AUTO_HANDLERS: Dict[str, Callable[[], Tuple[bool, str]]] = {}


def _register() -> None:
    AUTO_HANDLERS["env"] = probe_env
    AUTO_HANDLERS["cad_frame"] = probe_cad_frame
    AUTO_HANDLERS["pytest_manual"] = lambda: run_pytest([
        "tests/test_human_seats.py",
        "tests/test_aim_map.py",
        "tests/test_manual_drive.py",
        "tests/test_manual_binds.py",
        "tests/test_robot_visual_identity.py",
    ])
    AUTO_HANDLERS["pytest_physics"] = lambda: run_pytest([
        "tests/test_mecanum_ik.py",
        "tests/test_turret_ballistics.py",
        "tests/test_java_auto_stage1.py",
        "tests/test_garden_reach.py",
    ])
    AUTO_HANDLERS["java_autoshoot"] = lambda: run_java_auto(
        "examples/java/AutoShoot.java",
        "examples/java/robot_config_A.yaml")
    AUTO_HANDLERS["java_pinpoint"] = lambda: run_java_auto(
        "examples/java/AutoShootPinpoint.java",
        "examples/java/robot_config_A_pinpoint.yaml")
    AUTO_HANDLERS["java_dual"] = lambda: run_java_auto(
        "examples/java/DualShoot.java",
        "examples/java/robot_config_AB.yaml")

    def all_auto() -> Tuple[bool, str]:
        keys = ["env", "cad_frame", "pytest_manual", "pytest_physics",
                "java_autoshoot", "java_pinpoint", "java_dual"]
        chunks = []
        all_ok = True
        for k in keys:
            ok, detail = AUTO_HANDLERS[k]()
            all_ok = all_ok and ok
            mark = "PASS" if ok else "FAIL"
            chunks.append(f"── {k} [{mark}] ──\n{detail}")
        return all_ok, "\n\n".join(chunks)

    AUTO_HANDLERS["all_auto"] = all_auto


_register()


GUI_PRESETS: Dict[str, Tuple[str, List[str]]] = {
    "match": ("AI 比赛窗（人手座位 / AIM MAP）", [
        _py(), str(ROOT / "run_match.py"),
    ]),
    "java": ("Java AUTO 观赛 · AutoShoot", [
        _py(), str(ROOT / "run_java_auto_view.py"),
        str(ROOT / "examples/java/AutoShoot.java"),
        "--config", str(ROOT / "examples/java/robot_config_A.yaml"),
        "--speed", "2",
    ]),
    "java-full": ("Java 整场 · AUTO→TELEOP 接管", [
        _py(), str(ROOT / "run_java_auto_view.py"),
        str(ROOT / "examples/java/AutoShoot.java"),
        "--config", str(ROOT / "examples/java/robot_config_A.yaml"),
        "--mode", "full", "--speed", "2",
    ]),
    "java-pinpoint": ("Java 观赛 · Pinpoint 闭环", [
        _py(), str(ROOT / "run_java_auto_view.py"),
        str(ROOT / "examples/java/AutoShootPinpoint.java"),
        "--config", str(ROOT / "examples/java/robot_config_A_pinpoint.yaml"),
        "--speed", "2",
    ]),
    "java-dual": ("Java 观赛 · DualShoot", [
        _py(), str(ROOT / "run_java_auto_view.py"),
        str(ROOT / "examples/java/DualShoot.java"),
        "--config", str(ROOT / "examples/java/robot_config_AB.yaml"),
        "--speed", "2",
    ]),
    "center": ("控制中心 GUI", [
        _py(), str(ROOT / "run_center.py"),
    ]),
    "sandbox": ("HIVE 沙盒", [
        _py(), str(ROOT / "run.py"),
    ]),
}


def launch_gui(key: str) -> Tuple[bool, str]:
    if key not in GUI_PRESETS:
        return False, f"未知 GUI 预设: {key}  可选: {', '.join(GUI_PRESETS)}"
    title, args = GUI_PRESETS[key]
    if not args:
        return False, f"{title}: 入口脚本不存在"
    # detach
    creation = 0
    if sys.platform == "win32":
        creation = subprocess.CREATE_NEW_CONSOLE  # type: ignore[attr-defined]
    subprocess.Popen(
        args, cwd=str(ROOT),
        env={**os.environ, "PYTHONPATH": str(ROOT / "src")},
        creationflags=creation,
    )
    return True, f"已拉起新控制台: {title}\n  {' '.join(args)}"
