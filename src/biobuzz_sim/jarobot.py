"""FTC Java 程序的端口配置（薄封装，复用 tools/robot_config.py）。"""
from __future__ import annotations

import sys
from pathlib import Path

_TOOLS = Path(__file__).resolve().parents[2] / "tools"


def _import():
    if str(_TOOLS) not in sys.path:
        sys.path.insert(0, str(_TOOLS))
    import robot_config
    return robot_config


def port_config_check(config: Path, java: Path | None = None):
    """加载并校验端口配置；不合法抛 ConfigError。"""
    rc = _import()
    return rc.load_and_check(config, java)
