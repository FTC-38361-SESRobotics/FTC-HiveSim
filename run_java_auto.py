"""运行用户的 FTC Java AUTO 程序，输出 AUTO 阶段结果。

    python run_java_auto.py MyAuto.java --config robot.yaml --seed 3

流程：

    javac（UTF-8，对 shim 编译）  →  启动 JAVA 子进程（共享内存握手）
        →  每步：Java 写功率 → Python 步进 MuJoCo → 写回编码器/传感器
        →  30 s 后收工 → 输出 AUTO 得分 + 事件

**转向映射**（这一步最容易搞错，单独说明）：

真实 FTC 底盘是四轮差速，程序写的是「每个轮子 ±1 的功率」；
而模拟器的底盘驱动只有 **vx**（沿车身 x）和 **wz**（偏航角速度），
侧向 vy 完全不参与（球轮物理所限，见 `_apply_mecanum` 注释）。

所以这里把四个轮子的功率按标准差速运动学合成：

    left  = (左前 + 左后) / 2      right = (右前 + 右后) / 2
    vx    = (left + right) / 2
    wz    = (right - left) / (2 * 半轮距) * 线速度

轮子编号在模拟器里是 (1,1) (1,-1) (-1,1) (-1,-1)，
即 0/2 = 右前/右后（+x），1/3 = 左前/左后（-x）。
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

ROOT = Path(__file__).resolve().parent
SHIM_SRC = ROOT / "java_shim" / "src"

# 底盘几何（与 physics/robot_model.py 一致）
WHEEL_R = 0.048
DRIVE_RPM = 435.0                     # goBILDA 常用驱动电机
WHEEL_SPEED = DRIVE_RPM * 2 * 3.141592653589793 / 60.0 * WHEEL_R   # m/s
HALF_TRACK = 0.2125                   # 半轮距 ROBOT_W/2 + 0.005（StarterBot）
MAX_WZ = 2.5                          # 与 _apply_mecanum 的夹紧一致


def find_jdk() -> Optional[Path]:
    from biobuzz_sim.javaauto.env import find_jdk as _fj
    return _fj()


def compile_program(java: Path, shim_classes: Path,
                    out_dir: Path) -> Tuple[bool, str]:
    """用 shim 编译用户程序。**必须 -encoding UTF-8**（中文注释会炸）。

    2026-12-08 起加 ``-sourcepath``：主文件所在目录及其 ``<root>/org``、
    ``<root>/com`` 子目录都当作源码根，同包依赖（如 PlayCore.java、
    RobotBB.java）会被 javac 自动找到并编译 —— 适配 TeamCode 这种
    多文件工程，不用再手工把整个目录喂给 javac。
    """
    from biobuzz_sim.javaauto.env import find_jdk, javac_executable
    jdk = find_jdk()
    if jdk is None:
        return False, "找不到 JDK，请先运行 tools/env_check_java.py"
    javac = javac_executable(jdk)
    parent = java.resolve().parent
    # 源码根：文件所在目录；若在包目录树里（…/org/… 或 …/com/…），
    # 再把包树根加进 sourcepath，让跨包引用也能解析。
    srcpath = [str(parent)]
    for marker in (Path("org"), Path("com")):
        for ancestor in [parent] + list(parent.parents):
            if ancestor.name == marker.name:
                root = ancestor.parent
                if str(root) not in srcpath:
                    srcpath.append(str(root))
                break
    # 额外源码根（环境变量 FTC_EXTRA_SOURCEPATH，os.pathsep 分隔）：
    # 主文件不在包目录树里、或需要跨工程引用时由调用方追加。
    extra = os.environ.get("FTC_EXTRA_SOURCEPATH", "")
    for part in extra.split(os.pathsep):
        part = part.strip()
        if part and part not in srcpath:
            srcpath.append(part)
    r = subprocess.run(
        [str(javac), "-encoding", "UTF-8", "-cp", str(shim_classes),
         "-sourcepath", os.pathsep.join(srcpath),
         "-d", str(out_dir), str(java)],
        capture_output=True, text=True, encoding="utf-8", errors="replace")
    return r.returncode == 0, (r.stderr or r.stdout).strip()


def build_shim(out_dir: Path) -> Tuple[bool, str]:
    from biobuzz_sim.javaauto.env import find_jdk, javac_executable
    jdk = find_jdk()
    if jdk is None:
        return False, "找不到 JDK"
    javac = javac_executable(jdk)
    srcs = [str(p) for p in SHIM_SRC.rglob("*.java")]
    r = subprocess.run(
        [str(javac), "-encoding", "UTF-8", "-d", str(out_dir), *srcs],
        capture_output=True, text=True, encoding="utf-8", errors="replace")
    return r.returncode == 0, (r.stderr or r.stdout).strip()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="运行用户的 FTC Java AUTO 程序")
    ap.add_argument("java", help="用户上传的 .java 文件")
    ap.add_argument("--config", required=True, help="端口映射 yaml")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--alliance", choices=("red", "blue"), default=None,
                    help="联盟（默认按端口映射自动识别，缺省 red）")
    ap.add_argument("--json", default=None, help="结果写入这个文件")
    ap.add_argument("--keep", action="store_true", help="保留临时目录")
    ap.add_argument("--mode", choices=("auto-only", "auto_only", "full"),
                    default="auto-only",
                    help="auto-only=只跑 AUTO 30s；full=AUTO(Java)+TELEOP(AI)")
    ap.add_argument("--wall-budget", type=float, default=None,
                    help="墙钟安全阀（秒）；默认 auto-only=180，full=420")
    args = ap.parse_args(argv)

    mode = "full" if args.mode == "full" else "auto_only"
    wall = args.wall_budget
    if wall is None:
        wall = 420.0 if mode == "full" else 180.0

    from biobuzz_sim.jarobot import port_config_check

    java_path = Path(args.java)
    if not java_path.is_file():
        print(f"找不到 {java_path}", file=sys.stderr)
        return 2

    # 1) 端口配置校验（含与 Java 的交叉检查）
    try:
        cfg = port_config_check(Path(args.config), java_path)
    except Exception as exc:                      # noqa: BLE001
        print(f"端口配置不合法：{exc}", file=sys.stderr)
        return 2

    tmp = Path(tempfile.mkdtemp(prefix="ftcjava_"))
    try:
        classes = tmp / "classes"
        classes.mkdir()
        ok, msg = build_shim(classes)
        if not ok:
            print(f"shim 编译失败：\n{msg}", file=sys.stderr)
            return 3
        ok, msg = compile_program(java_path, classes, classes)
        if not ok:
            print(f"你的程序编译失败：\n{msg}", file=sys.stderr)
            return 3
        print(f"✅ 编译通过：{java_path.name}")

        main_cls = _guess_class(java_path)
        print(f"   主类：{main_cls}  mode={mode}")

        alliance = args.alliance or _detect_alliance(cfg)
        result = _run_match(cfg, args.seed, tmp, classes, main_cls,
                            java_path, wall, mode=mode, alliance=alliance)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if args.json:
            out_path = Path(args.json)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            out_path.write_text(
                json.dumps(result, ensure_ascii=False, indent=2),
                encoding="utf-8")
        return 0 if result.get("ok") else 1
    finally:
        if not args.keep:
            shutil.rmtree(tmp, ignore_errors=True)


def _detect_alliance(cfg: dict) -> str:
    """从端口映射自动识别联盟（C/D 车 → blue，否则 red）。"""
    from biobuzz_sim.javaauto.runner import car_key_from_sim
    for section in ("motors", "servos", "sensors"):
        for spec in (cfg.get(section) or {}).values():
            if not isinstance(spec, dict):
                continue
            car = car_key_from_sim(str(spec.get("sim", "")))
            if car in ("C", "D"):
                return "blue"
            if car in ("A", "B"):
                return "red"
    return "red"


def _guess_class(java: Path) -> str:
    """从源码里找 package 与 class 名（先剥注释，避免命中注释里的 class 词）。"""
    import re
    text = java.read_text(encoding="utf-8", errors="replace")
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    pkg = re.search(r"^\s*package\s+([\w.]+)\s*;", text, re.M)
    cls = re.search(r"(?:public\s+)?class\s+(\w+)", text)
    name = cls.group(1) if cls else java.stem
    return f"{pkg.group(1)}.{name}" if pkg else name


def _run_match(cfg, seed, tmp, classes, main_cls, main_java=None,
               wall_budget=180.0, mode: str = "auto_only",
               alliance: str = "red") -> dict:
    """主循环：MuJoCo 步进 ↔ Java 步进；full 模式再跑 TELEOP AI。"""
    from biobuzz_sim.javaauto.runner import JavaMatch

    match = JavaMatch(cfg, seed, main_cls, tmp / "bus", classes,
                      alliance=alliance)
    info = match.run(wall_budget=wall_budget, mode=mode)
    proc = match.proc
    out = getattr(match, "java_stdout", "") or ""
    err = getattr(match, "java_stderr", "") or ""
    # 成功：优先看程序打印的 [OK]；若 JVM 被收尾时已退出但分已算对，也算成功
    auto = info.get("auto") if isinstance(info.get("auto"), dict) else {}
    ok = ("[OK]" in (out or "") and "[ERROR]" not in (err or ""))
    if not ok and not info.get("timed_out") and auto.get("ok") and not err:
        # AUTO 分算出来且无 Java 异常输出 —— 常见于收尾竞态已修但仍兜底
        ok = True
    if info.get("timed_out"):
        ok = False
    trace = info.get("trace") or []
    # 按车分别算各自轨迹上的最大位移（双车时不能拿 B 车坐标减去 A 车起点）
    moved = 0.0
    if len(trace) >= 2:
        import math as _m
        by_key: Dict[str, List[Tuple[float, float]]] = {}
        for t in trace:
            if "x" in t and "y" in t:
                by_key.setdefault(str(t.get("key", "")), []).append((t["x"], t["y"]))
        for pts in by_key.values():
            if len(pts) >= 2:
                x0, y0 = pts[0]
                moved = max(moved, max(_m.hypot(x - x0, y - y0) for x, y in pts))
    auto = info.get("auto")
    if isinstance(auto, dict):
        auto = dict(auto)
        if main_java is not None:
            auto["file"] = str(Path(main_java).resolve())
            auto["program"] = Path(main_java).stem
        else:
            auto["file"] = ""
            auto["program"] = main_cls
        auto["mode"] = mode
        auto["language"] = "java"
        auto["source_class"] = main_cls
        auto["timed_out"] = info.get("timed_out", False)
    return {"ok": ok, "ticks": info.get("ticks", 0),
            "moved_m": round(moved, 4),
            "sim_seconds": info.get("sim_seconds", 0.0),
            "mode": mode,
            "auto": auto,
            "match": info.get("match"),
            "trace": trace[-12:],
            "returncode": None if proc is None else proc.returncode,
            "stdout": (out or "")[-2000:],
            "stderr": (err or "")[-2000:]}


if __name__ == "__main__":
    raise SystemExit(main())
