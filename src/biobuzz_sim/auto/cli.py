"""`run_auto.py` 的实现：校验 / 只跑 AUTO / AUTO + AI 整场。

    python run_auto.py my_auto.json --validate
    python run_auto.py my_auto.json --seed 7 --auto-only --json out.json
    python run_auto.py my_auto.json --seed 7 --full

契约：
  · 加载失败 → 打印 `path: message`，返回码 2，绝不启动比赛；
  · 运行成功 → 输出 AUTO 报告（auto_points / breakdown / events / errors）；
  · 上传程序只控制一个联盟，另一个联盟始终是 AI。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Optional, Tuple

import numpy as np

from .errors import AutoLoadError
from .interpreter import AutoInterpreter
from .loader import SUFFIX_FORMAT, load_auto, parse_text, validate_text
from .schema import build, validate
from .spec import AutoProgram


# ---------------------------------------------------------------- 校验
def _cmd_validate(path: Path, fmt: str) -> int:
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as e:
        print(f"{path}: 无法读取：{e}")
        return 2
    issues = validate_text(text, fmt, source=str(path))
    if issues:
        print(f"AUTO 程序不合法：{path}（{len(issues)} 处问题）")
        for issue in issues:
            print(f"  {issue}")
        return 2
    prog = load_auto(path, text=text, fmt=fmt)
    print(f"OK  {path}")
    print(f"  name       : {prog.name}")
    print(f"  alliance   : {prog.alliance}  ({', '.join(prog.robots)})")
    print(f"  steps      : {prog.total_steps()}")
    print(f"  on_timeout : {prog.on_timeout}")
    print(f"  fingerprint: {prog.fingerprint}")
    for key, robot in prog.robots.items():
        print(f"  [{key}]")
        for i, step in enumerate(robot.steps):
            print(f"    {i}: {step.describe()}")
    return 0


# ---------------------------------------------------------------- 加载 + 覆盖
def _load(path: Path, fmt: str,
          alliance_override: Optional[str] = None) -> AutoProgram:
    if not alliance_override:
        return load_auto(path, fmt=fmt)
    try:
        parsed = parse_text(path.read_text(encoding="utf-8"), fmt)
    except OSError as exc:
        from .errors import AutoIssue
        raise AutoLoadError([AutoIssue("", "io", f"无法读取：{exc}")], str(path)) from exc
    if not isinstance(parsed, dict):
        issues = validate(parsed)
        raise AutoLoadError(issues, str(path))
    raw = dict(parsed)
    raw["alliance"] = alliance_override
    target_keys = ("A", "B") if alliance_override == "red" else ("C", "D")
    robots_raw = raw.get("robots")
    if isinstance(robots_raw, dict):
        new_robots = {}
        for i, (_, value) in enumerate(sorted(robots_raw.items())[:2]):
            new_robots[target_keys[i]] = value
        raw["robots"] = new_robots
    issues = validate(raw)
    if issues:
        raise AutoLoadError(issues, str(path))
    return build(raw, source=str(path))


# ---------------------------------------------------------------- 运行
def _run(prog: AutoProgram, seed: int, mode: str) -> Tuple[dict, object]:
    from ..match.policies import PhasePolicy, ScriptedPolicy
    from ..match.runner import MatchRunner

    auto = AutoInterpreter(prog)
    rng = np.random.default_rng(int(seed))
    opponent = "blue" if prog.alliance == "red" else "red"
    policies: dict = {opponent: ScriptedPolicy(opponent, rng)}
    if mode == "full":
        # 前 30 s 用上传程序，换场 + TELEOP 交回 AI
        policies[prog.alliance] = PhasePolicy(auto, ScriptedPolicy(prog.alliance, rng))
    else:
        policies[prog.alliance] = auto

    runner = MatchRunner(seed=seed, visuals=False, policies=policies,
                         auto_only=(mode != "full"), auto_policy=auto,
                         auto_alliance=prog.alliance)
    try:
        runner.run()
        return runner.auto_result(), runner.result()
    finally:
        runner.close()


def _baseline_auto_points(seed: int, alliance: str) -> float:
    """同 seed / 同联盟下 ScriptedPolicy 的 AUTO 分（baseline_delta 用）。"""
    from ..match.runner import MatchRunner

    runner = MatchRunner(seed=seed, visuals=False, auto_only=True,
                         auto_alliance=alliance)
    try:
        runner.run()
        return float(runner.auto_result()["auto_points"])
    finally:
        runner.close()


# ---------------------------------------------------------------- 主流程
def main(argv: Optional[list] = None) -> int:
    ap = argparse.ArgumentParser(
        description="BIOBUZZ AUTO 程序：校验 / 只跑 AUTO / AUTO + AI 整场")
    ap.add_argument("file", help="AUTO 程序文件（.json / .yaml）")
    ap.add_argument("--validate", action="store_true", help="只校验，不跑")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--auto-only", action="store_true",
                      help="只跑 AUTO 30 s（默认）")
    mode.add_argument("--full", action="store_true",
                      help="跑完整场：前 30 s 用上传程序，之后 AI 接管")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--alliance", choices=["red", "blue"], default=None,
                    help="覆盖文件里的联盟（只在内存里改，不写回文件）")
    ap.add_argument("--json", dest="json_out", default=None,
                    help="把完整报告写入 JSON 文件")
    ap.add_argument("--baseline", action="store_true",
                    help="额外跑一局 ScriptedPolicy 的 AUTO，给出 baseline_delta")
    args = ap.parse_args(argv)

    path = Path(args.file)
    if not path.exists():
        print(f"{path}: 文件不存在")
        return 2
    fmt = SUFFIX_FORMAT.get(path.suffix.lower(), "json")
    if args.validate:
        return _cmd_validate(path, fmt)

    run_mode = "full" if args.full else "auto_only"
    try:
        prog = _load(path, fmt, args.alliance)
    except AutoLoadError as e:
        print(f"AUTO 程序不合法：{path}（{len(e.issues)} 处问题）")
        for issue in e.issues:
            print(f"  {issue}")
        return 2

    if args.alliance:
        print(f"提示：已在内存中将联盟覆盖为 {args.alliance}（未写回文件）")

    auto, match = _run(prog, args.seed, run_mode)

    if args.baseline:
        base = _baseline_auto_points(args.seed, auto["alliance"])
        auto["baseline_auto_points"] = base
        auto["baseline_delta"] = round(float(auto["auto_points"]) - base, 1)

    payload = {"auto": auto, "match": match}
    if args.json_out:
        out = Path(args.json_out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                       encoding="utf-8")

    b = auto["breakdown"]
    print(f"AUTO 程序：{auto['program']}")
    print(f"  联盟 {auto['alliance']} / {auto['mode']} / seed {auto['seed']}"
          f" / 时长 {auto['auto_time_s']}s / 指纹 {auto['fingerprint']}")
    print(f"  AUTO 分 {auto['auto_points']}")
    print(f"    LEAVE  {b['leave']} 次 = {b['leave_points']} 分")
    print(f"    PARK   {b['park']} 次 = {b['park_points']} 分")
    print(f"    TIP    {b['tips']} 次 = {b['tip_points']} 分")
    if "baseline_delta" in auto:
        print(f"  基线 AUTO 分 {auto['baseline_auto_points']}"
              f"  →  差值 {auto['baseline_delta']:+.1f}")
    for key, info in (auto.get("steps") or {}).items():
        state = ("完成" if info["finished"] else
                 ("失败" if info["failed"] else "进行中"))
        print(f"  [{key}] {info['step']}/{info['total_steps']} 步（{state}）")
    if auto["errors"]:
        print("  错误：")
        for err in auto["errors"]:
            print(f"    [{err['robot']}] {err['message']}")
    if run_mode == "full":
        red, blue = match["red"], match["blue"]
        print(f"  整场：红 {red['score']} : 蓝 {blue['score']}（{match['winner']}）"
              f"  RP 红 {red['rp']['rp']} / 蓝 {blue['rp']['rp']}")
        print("  注意：上传程序只负责前 30 s AUTO，之后由 AI 接管。")
    if args.json_out:
        print(f"  报告已写入 {args.json_out}")
    return 0 if auto["ok"] else 3


if __name__ == "__main__":                        # pragma: no cover
    sys.exit(main())
