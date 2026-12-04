"""JDK 查找（Python 侧复用 tools/env_check_java.py 的同一套逻辑）。"""
from __future__ import annotations

import os
import shutil
from pathlib import Path
from typing import Optional


def find_jdk() -> Optional[Path]:
    """返回 JDK 根目录；找不到返回 None。"""
    java_home = os.environ.get("JAVA_HOME")
    if java_home and (Path(java_home) / "bin" / "javac.exe").is_file():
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
            if (cand / "bin" / "javac.exe").is_file():
                return cand
    return None
