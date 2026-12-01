"""AUTO 程序加载：JSON / YAML → AutoProgram。

只做「读文本 → 解析 → 校验 → 构建」，不执行任何用户代码。
JSON 用 `json.loads`，YAML 用 `yaml.safe_load`，绝不用 `eval`/`exec`。
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Optional, Union

from .errors import AutoIssue, AutoLoadError
from .schema import build, validate
from .spec import AutoProgram

SUFFIX_FORMAT = {".json": "json", ".yaml": "yaml", ".yml": "yaml"}


def parse_text(text: str, fmt: str = "json") -> Any:
    """解析成原始 Python 对象；语法错误转成 AutoLoadError。"""
    if fmt == "json":
        try:
            return json.loads(text)
        except json.JSONDecodeError as e:
            raise AutoLoadError([AutoIssue(
                f"line {e.lineno} col {e.colno}", "json_syntax", e.msg)]) from e
    if fmt == "yaml":
        try:
            import yaml
        except ImportError as e:            # pragma: no cover - PyYAML 是硬依赖
            raise AutoLoadError([AutoIssue("", "yaml_missing",
                                           "未安装 PyYAML，无法读取 YAML")]) from e
        try:
            return yaml.safe_load(text)
        except yaml.YAMLError as e:
            raise AutoLoadError([AutoIssue("", "yaml_syntax", str(e))]) from e
    raise AutoLoadError([AutoIssue("", "bad_format",
                                   f"不支持的格式 {fmt!r}（json / yaml）")])


def load_auto(path: Union[str, Path], text: Optional[str] = None,
              fmt: Optional[str] = None) -> AutoProgram:
    """加载并校验一个 AUTO 程序；任何问题都抛 AutoLoadError（带全部 issue）。"""
    p = Path(path)
    if fmt is None:
        fmt = SUFFIX_FORMAT.get(p.suffix.lower(), "json")
    if text is None:
        try:
            text = p.read_text(encoding="utf-8")
        except OSError as e:
            raise AutoLoadError([AutoIssue("", "io",
                                           f"无法读取文件：{e}")], str(p)) from e
    raw = parse_text(text, fmt)
    issues = validate(raw)
    if issues:
        raise AutoLoadError(issues, str(p))
    return build(raw, source=str(p))


def load_auto_from_text(text: str, fmt: str = "json",
                        source: str = "<text>") -> AutoProgram:
    """测试/GUI 粘贴用：直接从字符串加载。"""
    raw = parse_text(text, fmt)
    issues = validate(raw)
    if issues:
        raise AutoLoadError(issues, source)
    return build(raw, source=source)


def validate_text(text: str, fmt: str = "json",
                  source: str = "<text>") -> list[AutoIssue]:
    """只校验，不构建（`--validate` 用，能同时报告全部问题）。"""
    try:
        raw = parse_text(text, fmt)
    except AutoLoadError as e:
        return e.issues
    return validate(raw)
