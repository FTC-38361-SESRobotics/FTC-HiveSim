"""AUTO 程序校验（手写，不引入 jsonschema —— 保持依赖只有 mujoco/numpy/PyYAML/Pillow）。

校验分两层：
  1. 结构层：字段名、类型、范围 —— 本文件；
  2. 语义层：联盟与机器人键的对应、步骤可执行性 —— 也在本文件。

任何错误都带 `path`（如 `robots.A.steps[2].x`），一次性报告全部问题。
"""
from __future__ import annotations

import math
import re
from typing import Any, List, Optional

from ..match import rules
from .errors import AutoIssue
from .spec import (ACTIONS, COLLECT_KINDS, DEFAULT_TIMEOUT, DEFAULT_UNTIL,
                   MAX_STEPS, SCHEMA_ID, STEP_SECONDS_MAX, TIMEOUT_MAX,
                   TIMEOUT_MIN, AutoProgram, AutoRobot, AutoStep, Until,
                   fingerprint_of)

TOP_KEYS = ("schema", "name", "alliance", "robots", "on_timeout",
            "description")
ROBOT_KEYS = ("steps", "index")
STEP_KEYS = ("do", "x", "y", "kind", "seconds", "until", "timeout", "note")
ON_TIMEOUT_VALUES = ("next", "fail")
ALLIANCES = ("red", "blue")
ALLIANCE_ROBOTS = {"red": ("A", "B"), "blue": ("C", "D")}

_CARRIED_RE = re.compile(r"^\s*carried\s*(>=|==)\s*([0-9]+)\s*$")
_ELAPSED_RE = re.compile(r"^\s*elapsed\s*>=\s*([0-9]+(?:\.[0-9]+)?)\s*$")


# ---------------------------------------------------------------- 小工具
def _is_num(v: Any) -> bool:
    """bool 是 int 的子类，必须排除；NaN/Inf 也不合法。"""
    return (isinstance(v, (int, float)) and not isinstance(v, bool)
            and math.isfinite(float(v)))


def _is_int(v: Any) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _unknown_keys(obj: dict, allowed, path: str) -> List[AutoIssue]:
    out = []
    for key in sorted(set(obj) - set(allowed)):
        out.append(AutoIssue(f"{path}.{key}" if path else key, "unknown_field",
                             f"未知字段 {key!r}（允许：{', '.join(allowed)}）"))
    return out


def parse_until(text: str) -> Optional[Until]:
    """把 `until` 字符串解析成 Until；不合法返回 None。"""
    if not isinstance(text, str):
        return None
    t = text.strip()
    if t in ("arrived", "never"):
        return Until(t)
    m = _CARRIED_RE.match(t)
    if m:
        n = int(m.group(2))
        return Until("carried_ge" if m.group(1) == ">=" else "carried_eq", float(n))
    m = _ELAPSED_RE.match(t)
    if m:
        return Until("elapsed_ge", float(m.group(1)))
    return None


# ---------------------------------------------------------------- 逐步校验
def _check_step(step: Any, path: str) -> List[AutoIssue]:
    if not isinstance(step, dict):
        return [AutoIssue(path, "type", "步骤必须是对象（{...}）")]

    issues = _unknown_keys(step, STEP_KEYS, path)
    do = step.get("do")
    if not isinstance(do, str):
        return issues + [AutoIssue(f"{path}.do", "missing",
                                   "缺少动作 do（字符串）")]
    if do not in ACTIONS:
        return issues + [AutoIssue(f"{path}.do", "unknown_action",
                                   f"未知动作 {do!r}（允许：{', '.join(ACTIONS)}）")]

    required, optional = ACTIONS[do]
    allowed_params = set(required) | set(optional)

    # 与动作无关的参数一律报错（例如 drive_to 写 kind）
    for key in ("x", "y", "kind", "seconds"):
        if key in step and key not in allowed_params:
            issues.append(AutoIssue(f"{path}.{key}", "unknown_param",
                                    f"动作 {do} 不接受参数 {key!r}"))

    for key in required:
        if key not in step:
            issues.append(AutoIssue(f"{path}.{key}", "missing",
                                    f"动作 {do} 缺少参数 {key!r}"))

    for key in ("x", "y"):
        if key in step and key not in allowed_params:
            continue
        if key in step:
            v = step[key]
            if not _is_num(v):
                issues.append(AutoIssue(f"{path}.{key}", "type", "必须是数字（米）"))
            elif abs(float(v)) > rules.FIELD_HALF_M:
                issues.append(AutoIssue(
                    f"{path}.{key}", "out_of_range",
                    f"{float(v):g} 超出场地范围 ±{rules.FIELD_HALF_M:g} m"))

    if "seconds" in step and "seconds" in allowed_params:
        v = step["seconds"]
        if not _is_num(v):
            issues.append(AutoIssue(f"{path}.seconds", "type", "必须是数字（秒）"))
        elif not (0.0 < float(v) <= STEP_SECONDS_MAX):
            issues.append(AutoIssue(f"{path}.seconds", "out_of_range",
                                    f"必须在 (0, {STEP_SECONDS_MAX:g}] 秒内"))

    if "kind" in step and "kind" in allowed_params:
        v = step["kind"]
        if not isinstance(v, str):
            issues.append(AutoIssue(f"{path}.kind", "type", "必须是字符串"))
        elif v not in COLLECT_KINDS:
            issues.append(AutoIssue(f"{path}.kind", "unknown_kind",
                                    f"未知类型 {v!r}（允许：{', '.join(COLLECT_KINDS)}）"))

    if "until" in step:
        if parse_until(step["until"]) is None:
            issues.append(AutoIssue(
                f"{path}.until", "bad_until",
                f"无法解析 {step['until']!r}（允许：arrived / never / "
                f"carried>=N / carried==N / elapsed>=S）"))
    elif do not in DEFAULT_UNTIL:
        issues.append(AutoIssue(f"{path}.until", "missing", "缺少 until"))

    if "timeout" in step:
        v = step["timeout"]
        if not _is_num(v):
            issues.append(AutoIssue(f"{path}.timeout", "type", "必须是数字（秒）"))
        elif not (TIMEOUT_MIN <= float(v) <= TIMEOUT_MAX):
            issues.append(AutoIssue(
                f"{path}.timeout", "out_of_range",
                f"必须在 [{TIMEOUT_MIN:g}, {TIMEOUT_MAX:g}] 秒内"))
    elif do not in DEFAULT_TIMEOUT:
        issues.append(AutoIssue(f"{path}.timeout", "missing", "缺少 timeout"))

    if "note" in step and not isinstance(step["note"], str):
        issues.append(AutoIssue(f"{path}.note", "type", "必须是字符串"))

    return issues


def _check_robot(key: str, raw: Any, alliance: str, path: str) -> List[AutoIssue]:
    if not isinstance(raw, dict):
        return [AutoIssue(path, "type", "机器人配置必须是对象（{...}）")]

    issues = _unknown_keys(raw, ROBOT_KEYS, path)
    allowed_keys = ALLIANCE_ROBOTS[alliance]
    if key not in allowed_keys:
        issues.append(AutoIssue(
            path, "wrong_alliance_robot",
            f"{alliance} 联盟只能控制 {allowed_keys}，不能控制 {key!r}"))

    if "index" in raw:
        v = raw["index"]
        if not _is_int(v) or not (0 <= v <= 3):
            issues.append(AutoIssue(f"{path}.index", "out_of_range",
                                    "index 必须是 0–3 的整数"))

    steps = raw.get("steps")
    if not isinstance(steps, list):
        return issues + [AutoIssue(f"{path}.steps", "missing",
                                   "缺少 steps 列表")]
    if not steps:
        return issues + [AutoIssue(f"{path}.steps", "empty", "steps 不能为空")]
    if len(steps) > MAX_STEPS:
        issues.append(AutoIssue(f"{path}.steps", "too_many",
                                f"步数 {len(steps)} 超过上限 {MAX_STEPS}"))
    for i, step in enumerate(steps):
        issues.extend(_check_step(step, f"{path}.steps[{i}]"))
    return issues


# ---------------------------------------------------------------- 顶层
def validate(raw: Any) -> List[AutoIssue]:
    """返回全部问题；空列表代表合法。"""
    if not isinstance(raw, dict):
        return [AutoIssue("", "type", "文件顶层必须是对象（{...}）")]

    issues = _unknown_keys(raw, TOP_KEYS, "")

    schema = raw.get("schema")
    if schema != SCHEMA_ID:
        issues.append(AutoIssue(
            "schema", "bad_schema",
            f"schema 必须是 {SCHEMA_ID!r}，实际 {schema!r}"))

    name = raw.get("name")
    if not isinstance(name, str) or not name.strip():
        issues.append(AutoIssue("name", "missing", "缺少 name（非空字符串）"))

    alliance = raw.get("alliance")
    if alliance not in ALLIANCES:
        issues.append(AutoIssue("alliance", "bad_alliance",
                                f"alliance 必须是 red 或 blue，实际 {alliance!r}"))
        alliance = "red"          # 继续校验，尽量多报错

    on_timeout = raw.get("on_timeout", "next")
    if on_timeout not in ON_TIMEOUT_VALUES:
        issues.append(AutoIssue("on_timeout", "bad_value",
                                f"on_timeout 必须是 next 或 fail，实际 {on_timeout!r}"))

    if "description" in raw and not isinstance(raw["description"], str):
        issues.append(AutoIssue("description", "type", "必须是字符串"))

    robots = raw.get("robots")
    if not isinstance(robots, dict) or not robots:
        issues.append(AutoIssue("robots", "missing",
                                "缺少 robots（至少一台本联盟机器人）"))
    else:
        for key in sorted(robots):
            issues.extend(_check_robot(key, robots[key], alliance,
                                       f"robots.{key}"))

    return issues


# ---------------------------------------------------------------- 构建
def _build_step(step: dict) -> AutoStep:
    do = step["do"]
    seconds = float(step["seconds"]) if do == "wait" and "seconds" in step else 0.0
    if "until" in step:
        until = parse_until(step["until"])
    elif do == "wait":
        # wait 的默认结束条件是「等够 seconds 秒」——不能用 DEFAULT_UNTIL 的静态值，
        # 否则 elapsed>=0 恒真，wait 一步都等不到。
        until = Until("elapsed_ge", seconds)
    else:
        until = parse_until(DEFAULT_UNTIL[do])
    assert until is not None, step.get("until")   # validate() 已保证
    if "timeout" in step:
        timeout = float(step["timeout"])
    elif do == "wait":
        # 显式 wait seconds > 默认 5s 时自动拉齐 timeout，避免 wait(10) 在 5s 提前超时
        timeout = min(TIMEOUT_MAX, max(DEFAULT_TIMEOUT[do], seconds + 0.5))
    else:
        timeout = float(DEFAULT_TIMEOUT[do])
    return AutoStep(
        do=do,
        until=until,
        timeout=timeout,
        x=float(step["x"]) if "x" in step else None,
        y=float(step["y"]) if "y" in step else None,
        kind=str(step.get("kind", "any")),
        seconds=seconds,
        note=str(step.get("note", "")),
    )


def _build_robot(key: str, raw: dict) -> AutoRobot:
    return AutoRobot(key=key,
                     steps=tuple(_build_step(s) for s in raw["steps"]),
                     index=int(raw["index"]) if "index" in raw else None)


def build(raw: dict, source: str = "") -> AutoProgram:
    """在 validate() 通过之后构建不可变程序对象。"""
    robots = {k: _build_robot(k, v) for k, v in sorted(raw["robots"].items())}
    prog = AutoProgram(
        schema=SCHEMA_ID,
        name=str(raw["name"]),
        alliance=str(raw["alliance"]),
        robots=robots,
        on_timeout=str(raw.get("on_timeout", "next")),
        description=str(raw.get("description", "")),
        source=source,
    )
    fp_data = prog.as_dict()
    fp_data.pop("source", None)
    fp = fingerprint_of(fp_data)
    return AutoProgram(
        schema=prog.schema, name=prog.name, alliance=prog.alliance,
        robots=prog.robots, on_timeout=prog.on_timeout,
        description=prog.description, source=source, fingerprint=fp)
