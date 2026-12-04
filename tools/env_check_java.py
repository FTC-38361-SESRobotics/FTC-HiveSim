"""Java AUTO 链路的环境自检。

    python tools/env_check_java.py
    python tools/env_check_java.py --compile-example    # 顺带做一次真编译

阶段 0 的验收工具：确认「用户上传 .java → 模拟器编译」这条路
在本机上真的能走通，而不是等阶段 1 才发现 JDK 没装。

检查项：
  1. 找到 JDK（PATH / Program Files / JAVA_HOME），版本 ≥ 17
  2. `javac` 能编译 `java_shim/`
  3. （可选）用 shim 编译 `examples/java/` 里的 FTC 风格示例
     —— 这一步会暴露「平台编码」这类只在真机上才有的坑。
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SHIM_SRC = ROOT / "java_shim" / "src"
EXAMPLE = ROOT / "examples" / "java" / "PushbotStyleAuto.java"

MIN_MAJOR = 17


def find_jdk() -> tuple[Path | None, str]:
    """返回 (JDK 根目录, 来源说明)。"""
    java_home = os.environ.get("JAVA_HOME")
    if java_home and (Path(java_home) / "bin" / "javac.exe").is_file():
        return Path(java_home), "JAVA_HOME"

    which = _which("javac")
    if which:
        return Path(which).resolve().parent.parent, "PATH"

    for base in (Path("C:/Program Files/Eclipse Adoptium"),
                 Path("C:/Program Files/Java"),
                 Path("C:/Program Files/Microsoft")):
        if not base.is_dir():
            continue
        for cand in sorted(base.glob("jdk-*"), reverse=True):
            if (cand / "bin" / "javac.exe").is_file():
                return cand, str(base)
    return None, "未找到"


def _which(name: str) -> str | None:
    import shutil
    return shutil.which(name)


def _run(cmd, **kw) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, capture_output=True, text=True,
                          encoding="utf-8", errors="replace", **kw)


def javac_version(javac: Path) -> tuple[int, str]:
    r = _run([str(javac), "-version"])
    out = (r.stdout + r.stderr).strip()
    major = 0
    tok = out.split()
    if len(tok) >= 2:
        try:
            major = int(tok[1].split(".")[0])
        except ValueError:
            pass
    return major, out


def compile_shim(javac: Path, out_dir: Path) -> tuple[bool, str]:
    srcs = [str(p) for p in SHIM_SRC.rglob("*.java")]
    if not srcs:
        return False, f"找不到 shim 源码：{SHIM_SRC}"
    r = _run([str(javac), "-encoding", "UTF-8", "-d", str(out_dir), *srcs])
    ok = r.returncode == 0
    return ok, (r.stderr or r.stdout).strip()


def compile_example(javac: Path, classpath: Path, out_dir: Path
                    ) -> tuple[bool, str]:
    """编译 FTC 风格示例。

    注意必须带 `-encoding UTF-8`：javac 默认按**平台编码**读源码，
    在中文 Windows 上是 GBK，源码里的中文注释会直接编译失败
    （阶段 0 实测踩过）。阶段 1 的编译管线必须强制 UTF-8。
    """
    r = _run([str(javac), "-encoding", "UTF-8", "-cp", str(classpath),
              "-d", str(out_dir), str(EXAMPLE)])
    ok = r.returncode == 0
    return ok, (r.stderr or r.stdout).strip()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Java AUTO 环境自检")
    ap.add_argument("--compile-example", action="store_true",
                    help="顺带用 shim 编译 examples/java 里的示例")
    args = ap.parse_args(argv)

    print("=" * 58)
    print("  Java AUTO 链路环境自检")
    print("=" * 58)

    jdk, source = find_jdk()
    if jdk is None:
        print("❌ 找不到 JDK。")
        print("   安装：winget install EclipseAdoptium.Temurin.17.JDK")
        return 1
    javac = jdk / "bin" / "javac.exe"
    major, ver = javac_version(javac)
    print(f"✅ JDK：{jdk}")
    print(f"   来源：{source}")
    print(f"   {ver}")
    if major < MIN_MAJOR:
        print(f"❌ 版本过低：需要 ≥ {MIN_MAJOR}，实际 {major}")
        return 1

    with tempfile.TemporaryDirectory() as tmp:
        tmpd = Path(tmp)
        print("\n[1/2] 编译 shim …")
        ok, msg = compile_shim(javac, tmpd)
        if not ok:
            print("❌ shim 编译失败：")
            print(msg[:800])
            return 1
        print(f"✅ shim 编译通过（{len(list(SHIM_SRC.rglob('*.java')))} 个文件）")

        if args.compile_example:
            print("\n[2/2] 用 shim 编译 FTC 风格示例 …")
            ok, msg = compile_example(javac, tmpd, tmpd)
            if not ok:
                print("❌ 示例编译失败：")
                print(msg[:800])
                return 1
            cls = list(tmpd.rglob("PushbotStyleAuto*.class"))
            print(f"✅ 示例编译通过（产出 {len(cls)} 个 .class）")
            print(f"   样例：{cls[0].relative_to(tmpd)}")
        else:
            print("\n[2/2] 跳过示例编译（加 --compile-example 可跑）")

    print("\n环境就绪：可以进入阶段 1（实现 shim 的硬件行为）。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
