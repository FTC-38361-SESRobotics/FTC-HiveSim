"""BIOBUZZ HIVE 翻转仿真（非官方）。

一个基于 MuJoCo 的 FIRST Tech Challenge 2025-26 «BIOBUZZ» 场地仿真：
HIVE 投球 / 翻转沙盒 + 4 台机器人 AI 对打的完整比赛模式。
"""

__version__ = "0.8.7"

from .paths import assets_dir  # noqa: F401

__all__ = ["assets_dir", "__version__"]
