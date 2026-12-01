"""用户可上传的 AUTO 阶段程序（JSON / YAML 例程）。

    from biobuzz_sim.auto import load_auto, AutoInterpreter
    prog = load_auto("examples/auto/red_2bot.json")
    policy = AutoInterpreter(prog)

不支持直接运行 FTC 的 Java OpMode / Blocks：本包只解释声明式的 JSON/YAML 例程。
"""
from .errors import AutoIssue, AutoLoadError, AutoRuntimeError
from .interpreter import AutoInterpreter
from .loader import (load_auto, load_auto_from_text, parse_text,
                     validate_text)
from .spec import (ACTIONS, ARRIVE_TOL_M, COLLECT_KINDS, SCHEMA_ID,
                   AutoProgram, AutoRobot, AutoStep, Until)

__all__ = [
    "ACTIONS", "ARRIVE_TOL_M", "COLLECT_KINDS", "SCHEMA_ID",
    "AutoInterpreter", "AutoIssue", "AutoLoadError", "AutoProgram",
    "AutoRobot", "AutoRuntimeError", "AutoStep", "Until",
    "load_auto", "load_auto_from_text", "parse_text", "validate_text",
]
