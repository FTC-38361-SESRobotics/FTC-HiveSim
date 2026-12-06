"""BIOBUZZ 模拟器全家桶 · 统一启动器。

一个入口带齐三个模拟器：
  · HIVE 沙盒      —— MuJoCo 物理投球/翻 HIVE（biobuzz_sim.gui.sandbox）
  · AI 比赛        —— 4 车 AI 对抗、TU09 全量计分（biobuzz_sim.gui.match_view）
  · 网页开车版     —— 浏览器开车模拟器（web/simulator.html，免安装单文件）

用法：
  python packaging/launcher.py        # 开发模式（仓库根目录运行）
  BIOBUZZ-Sim.exe                     # 打包后双击（菜单模式）
  BIOBUZZ-Sim.exe sandbox|match|web   # 直接进某个模式
  BIOBUZZ-Sim.exe --smoke             # 无窗口自检（写 smoke_log.txt）

打包（仓库根目录执行，需要 pip install pyinstaller mujoco numpy pyyaml pillow）：
  python -m PyInstaller --onefile --windowed --name BIOBUZZ-Sim ^
      --paths src --collect-submodules biobuzz_sim ^
      --add-data "src/biobuzz_sim/assets;biobuzz_sim/assets" ^
      --add-data "src/biobuzz_sim/config;biobuzz_sim/config" ^
      --add-data "web/simulator.html;web" ^
      packaging/launcher.py
"""
from __future__ import annotations

import multiprocessing
import os
import shutil
import subprocess
import sys
import tempfile
import traceback
from pathlib import Path

# 开发模式：把 src/ 加进 sys.path（打包后由 PyInstaller 收集，不需要）
_REPO = Path(__file__).resolve().parents[1]
if not getattr(sys, "frozen", False):
    sys.path.insert(0, str(_REPO / "src"))


def bundle_root() -> Path:
    """打包后是 PyInstaller 解包目录，开发模式是仓库根。"""
    if getattr(sys, "frozen", False):
        return Path(sys._MEIPASS)  # type: ignore[attr-defined]
    return _REPO


def web_page() -> Path:
    """把网页版复制到用户目录（onefile 退出会清理解包目录），返回稳定路径。"""
    src = bundle_root() / "web" / "simulator.html"
    dst_dir = Path(os.environ.get("LOCALAPPDATA", tempfile.gettempdir())) / "BIOBUZZ-Sim"
    dst_dir.mkdir(parents=True, exist_ok=True)
    dst = dst_dir / "simulator.html"
    if (not dst.exists()
            or dst.stat().st_mtime < src.stat().st_mtime
            or dst.stat().st_size != src.stat().st_size):
        shutil.copy2(src, dst)
    return dst


def cmd_sandbox() -> int:
    from biobuzz_sim.gui.sandbox import run_gui
    return run_gui()


def cmd_match() -> int:
    from biobuzz_sim.gui.match_view import run_match_gui
    return run_match_gui()


def cmd_web() -> int:
    import webbrowser
    try:
        page = web_page()
        webbrowser.open(page.as_uri())
        return 0
    except Exception as exc:
        traceback.print_exc()
        try:
            import tkinter as tk
            from tkinter import messagebox
            r = tk.Tk()
            r.withdraw()
            messagebox.showerror("网页版启动失败", f"{type(exc).__name__}: {exc}")
            r.destroy()
        except Exception:
            pass
        return 1


def self_smoke() -> int:
    """无窗口自检：依赖、模块、网页资产、跑一场 12 秒迷你比赛。结果写 smoke_log.txt。"""
    out = (Path(sys.executable).parent / "smoke_log.txt"
           if getattr(sys, "frozen", False)
           else _REPO / "smoke_log.txt")
    lines: list[str] = []
    ok = True
    try:
        import mujoco, numpy, yaml, PIL  # noqa: F401
        lines.append(f"[OK] 依赖: mujoco={mujoco.__version__} numpy={numpy.__version__}")
        import biobuzz_sim.gui.sandbox, biobuzz_sim.gui.match_view  # noqa: F401
        lines.append("[OK] GUI 模块导入（未开窗口）")
        p = web_page()
        lines.append(f"[OK] 网页开车版: {p} ({p.stat().st_size} 字节)")
        from biobuzz_sim.match.batch import main as batch_main
        with tempfile.TemporaryDirectory(prefix="biobuzz_smoke_") as td:
            tmp = Path(td) / "smoke.jsonl"
            rc = batch_main(["--n", "1", "--seed", "0", "--seconds", "12", "--out", str(tmp)])
            size = tmp.stat().st_size if tmp.exists() else 0
        lines.append(f"[{'OK' if rc == 0 else 'FAIL'}] 迷你比赛 1 场 rc={rc} 输出={size} 字节")
        ok = ok and rc == 0
    except Exception:
        ok = False
        lines.append("[FAIL] 异常:\n" + traceback.format_exc())
    lines.append("=== SMOKE " + ("PASS" if ok else "FAIL") + " ===")
    text = "\n".join(lines)
    try:
        out.write_text(text, encoding="utf-8")
    except OSError:
        fallback = Path(os.environ.get("LOCALAPPDATA", tempfile.gettempdir())) / "BIOBUZZ-Sim" / "smoke_log.txt"
        fallback.parent.mkdir(parents=True, exist_ok=True)
        fallback.write_text(text, encoding="utf-8")
    return 0 if ok else 1


def menu() -> int:
    import tkinter as tk

    def launch(mode: str) -> None:
        if getattr(sys, "frozen", False):
            subprocess.Popen([sys.executable, mode])
        else:
            subprocess.Popen([sys.executable, str(Path(__file__).resolve()), mode])

    root = tk.Tk()
    root.title("BIOBUZZ 模拟器全家桶")
    root.geometry("420x330")
    root.resizable(False, False)

    tk.Label(root, text="BIOBUZZ 模拟器全家桶", font=("Microsoft YaHei", 16, "bold")).pack(pady=(18, 2))
    tk.Label(root, text="Team 38361 · 选一个模式（可反复回来切换）",
             font=("Microsoft YaHei", 9)).pack(pady=(0, 12))

    btn = {"width": 34, "height": 2, "font": ("Microsoft YaHei", 11)}
    tk.Button(root, text="🧪  HIVE 沙盒 — 投球 / 翻 HIVE", command=lambda: launch("sandbox"), **btn).pack(pady=4)
    tk.Button(root, text="⚔️   AI 比赛 — 4 车对抗 / 全量计分", command=lambda: launch("match"), **btn).pack(pady=4)
    tk.Button(root, text="🌐  网页开车版 — 浏览器里开车", command=lambda: launch("web"), **btn).pack(pady=4)

    tk.Label(root, text="批量仿真: 命令行跑 BIOBUZZ-Sim.exe 无参数外的 CLI\nJava 逻辑测试床在 BIOBUZZ-Coding 仓库 tools/模拟器/（开发者用）",
             font=("Microsoft YaHei", 8), fg="#666").pack(side="bottom", pady=10)

    root.mainloop()
    return 0


def main() -> int:
    arg = sys.argv[1] if len(sys.argv) > 1 else ""
    if arg == "sandbox":
        return cmd_sandbox()
    if arg == "match":
        return cmd_match()
    if arg == "web":
        return cmd_web()
    if arg == "--smoke":
        return self_smoke()
    return menu()


if __name__ == "__main__":
    multiprocessing.freeze_support()
    raise SystemExit(main())
