"""JDK 查找（Python 侧复用 tools/env_check_java.py 的同一套逻辑）。"""
from __future__ import annotations

import os
import shutil
from pathlib import Path
from typing import Optional


def _javac_in(jdk: Path) -> Optional[Path]:
    for name in ("javac.exe", "javac"):
        p = jdk / "bin" / name
        if p.is_file():
            return p
    return None


def java_executable(jdk: Path) -> Path:
    for name in ("java.exe", "java"):
        p = jdk / "bin" / name
        if p.is_file():
            return p
    return jdk / "bin" / ("java.exe" if os.name == "nt" else "java")


def javac_executable(jdk: Path) -> Path:
    found = _javac_in(jdk)
    if found is not None:
        return found
    return jdk / "bin" / ("javac.exe" if os.name == "nt" else "javac")


def find_jdk() -> Optional[Path]:
    """返回 JDK 根目录；找不到返回 None。"""
    java_home = os.environ.get("JAVA_HOME")
    if java_home and _javac_in(Path(java_home)) is not None:
        return Path(java_home)
    which = shutil.which("javac")
    if which:
        return Path(which).resolve().parent.parent
    for base in (Path("C:/Program Files/Eclipse Adoptium"),
                 Path("C:/Program Files/Java"),
                 Path("C:/Program Files/Microsoft")):
        if not base.is_dir():
            continue
        for cand in sorted(base.glob("jdk-*"), reverse=True):
            if _javac_in(cand) is not None:
                return cand
    return None
