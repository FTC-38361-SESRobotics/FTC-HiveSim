"""BIOBUZZ HIVE 翻转仿真（非官方）。

一个基于 MuJoCo 的 FIRST Tech Challenge 2025-26 «BIOBUZZ» 场地仿真，
专注 HIVE 的投球 / 翻转 / 计分行为。
"""

__version__ = "0.1.2"

from .paths import assets_dir  # noqa: F401

__all__ = ["assets_dir", "__version__"]
