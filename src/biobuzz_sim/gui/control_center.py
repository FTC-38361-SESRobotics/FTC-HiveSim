"""BIOBUZZ 控制中心：一个窗口启动项目的全部程序，并共用一块输出终端。

    python run_center.py

左边是各个程序（沙盒 / 比赛 / 批量跑分 / AUTO JSON / Java AUTO / 测试 / 文档），
右边是统一控制台，子进程的 stdout/stderr 实时回显。
"""
from __future__ import annotations

import json
import os
import queue
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import List, Optional, Tuple

BG = "#12161b"
CARD = "#1a2028"
CARD_HI = "#232c36"
FG = "#e6edf3"
MUTED = "#8b959f"
ACCENT = "#2b9dff"
OK = "#6ee7a8"
WARN = "#ffd166"
ERR = "#ff7b72"
MONO = ("Consolas", 9)
UI = ("Microsoft YaHei UI", 10)
UI_B = ("Microsoft YaHei UI", 11, "bold")

# 与 match/opponents.py 的 OPPONENTS 保持一致。
# 这里写死是为了让控制中心在没装 mujoco 时也能启动（不能 import 那个包）。
# 2026-12-03：加上参数化预设（baseline/aggressive/feeder/greedy/searcher），
# 它们由 opponent_presets.py 用现有 BehaviorParams 定义，无新概念。
OPPONENT_NAMES = ("scripted_v020", "counter_blocker", "counter_poacher",
                  "counter_mix", "counter_utility",
                  "baseline", "aggressive", "feeder", "greedy", "searcher")


# ---------------------------------------------------------------- 路径 / 环境
def project_root() -> Path:
    """找到仓库根目录（有 run.py 和 src/biobuzz_sim 的那一层）。"""
    for base in Path(__file__).resolve().parents:
        if (base / "run.py").is_file() and (base / "src" / "biobuzz_sim").is_dir():
            return base
    for base in Path(__file__).resolve().parents:
        if (base / "run_match.py").is_file():
            return base
    return Path.cwd()


def env_report() -> list:
    """不 import mujoco，只检查能不能 import（缺依赖时控制中心仍要能开）。"""
    import importlib
    import platform

    rows = [("Python", platform.python_version(), True)]
    for mod, label in (("mujoco", "MuJoCo"), ("numpy", "NumPy"),
                       ("yaml", "PyYAML"), ("PIL", "Pillow")):
        try:
            m = importlib.import_module(mod)
            rows.append((label, str(getattr(m, "__version__", "已安装")), True))
        except BaseException:             # noqa: BLE001
            rows.append((label, "缺失", False))
    # JDK：Java AUTO 需要，缺失时卡片仍可用，但跑程序会失败并在控制台说明
    try:
        from biobuzz_sim.javaauto.env import find_jdk
        jdk = find_jdk()
        if jdk is not None:
            rows.append(("JDK", jdk.name, True))
        else:
            rows.append(("JDK", "未找到", False))
    except BaseException:                 # noqa: BLE001
        rows.append(("JDK", "未检查", False))
    return rows


def rel_or_abs(root: Path, path: str) -> Optional[str]:
    """把用户填的路径收成相对仓库根的参数（跨盘则保留绝对路径）。"""
    text = (path or "").strip()
    if not text:
        return None
    full = Path(text)
    if not full.is_absolute():
        full = root / full
    if not full.is_file():
        return None
    try:
        return str(full.relative_to(root)).replace("\\", "/")
    except ValueError:
        return str(full)


def java_example_paths(root: Path) -> Tuple[Optional[Path], Optional[Path]]:
    """默认示例：官方结构双车 DualStarterbotAuto + starterbot_AB 配置。"""
    d = root / "examples" / "java"
    java = d / "DualStarterbotAuto.java"
    cfg = d / "robot_config_starterbot_AB.yaml"
    if not java.is_file():
        java = d / "AutoShoot.java"
    if not cfg.is_file():
        cfg = d / "robot_config_A.yaml"
    if not java.is_file():
        javas = sorted(d.glob("*.java")) if d.is_dir() else []
        java = javas[0] if javas else None
    if not cfg.is_file():
        cfgs = (sorted(d.glob("*.yaml")) + sorted(d.glob("*.yml"))) if d.is_dir() else []
        cfg = cfgs[0] if cfgs else None
    return (java if java and java.is_file() else None,
            cfg if cfg and cfg.is_file() else None)


def build_java_validate_cmd(java_rel: str, config_rel: str) -> List[str]:
    return ["tools/robot_config.py", config_rel, "--java", java_rel]


def build_java_run_cmd(java_rel: str, config_rel: str, seed: int,
                       out: str, mode: str = "auto-only") -> List[str]:
    return ["run_java_auto.py", java_rel, "--config", config_rel,
            "--seed", str(seed), "--mode", mode, "--json", out]


def build_java_view_cmd(java_rel: str, config_rel: str, seed: int,
                        speed: float, hold_ticks: int = 4,
                        mode: str = "auto-only") -> List[str]:
    return ["run_java_auto_view.py", java_rel, "--config", config_rel,
            "--seed", str(seed), "--speed", str(speed),
            "--hold-ticks", str(hold_ticks), "--mode", mode]


# ---------------------------------------------------------------- 进程管理
class Launcher:
    """起子进程并把输出塞进队列，由 Tk 主线程取走。"""

    def __init__(self, root: Path):
        self.root = root
        self.queue: "queue.Queue[tuple]" = queue.Queue()
        self._jobs: dict = {}
        self._lock = threading.Lock()

    def running(self) -> int:
        with self._lock:
            return len(self._jobs)

    def run(self, title: str, args: list, gui: bool = False) -> Optional[subprocess.Popen]:
        env = dict(os.environ)
        env["PYTHONUNBUFFERED"] = "1"
        env["PYTHONIOENCODING"] = "utf-8"
        cmd = [sys.executable, *args]
        try:
            proc = subprocess.Popen(
                cmd, cwd=str(self.root), env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding="utf-8", errors="replace", bufsize=1)
        except OSError as exc:
            self.queue.put(("err", title, f"启动失败：{exc}"))
            return None
        with self._lock:
            self._jobs[proc.pid] = (title, proc)
        self.queue.put(("sys", title,
                        f"已启动（PID {proc.pid}）：{' '.join(args)}"))
        threading.Thread(target=self._pump, args=(title, proc),
                         daemon=True).start()
        return proc

    def _pump(self, title: str, proc: subprocess.Popen) -> None:
        stream = proc.stdout
        if stream is not None:
            try:
                for line in stream:
                    self.queue.put(("out", title, line.rstrip("\n")))
            except BaseException:         # noqa: BLE001
                pass
        code = proc.wait()
        with self._lock:
            self._jobs.pop(proc.pid, None)
        tag = "ok" if code == 0 else "err"
        self.queue.put((tag, title, f"进程结束，退出码 {code}"))

    def stop_all(self) -> int:
        with self._lock:
            items = list(self._jobs.values())
        for _title, proc in items:
            try:
                if sys.platform == "win32" and proc.poll() is None:
                    subprocess.run(
                        ["taskkill", "/T", "/F", "/PID", str(proc.pid)],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                        timeout=5, check=False)
                else:
                    proc.terminate()
            except BaseException:         # noqa: BLE001
                try:
                    proc.terminate()
                except BaseException:     # noqa: BLE001
                    pass
        return len(items)


# ---------------------------------------------------------------- 界面
class ControlCenter:
    def __init__(self, root):
        import tkinter as tk

        self.tk = tk
        self.root = root
        self.root_path = project_root()
        self.launcher = Launcher(self.root_path)
        self.env_rows = env_report()
        self.auto_file = tk.StringVar(value="")
        self.java_file = tk.StringVar(value="")
        self.java_config = tk.StringVar(value="")
        self.java_speed = tk.StringVar(value="1")
        self.java_view_mode = tk.StringVar(value="auto-only")
        self.match_speed = tk.StringVar(value="1")
        self.seed_var = tk.StringVar(value="7")
        self.n_var = tk.StringVar(value="8")
        self.jobs_var = tk.StringVar(value="1")
        self.eval_side = tk.StringVar(value="both")
        self.opponent_var = tk.StringVar(value=OPPONENT_NAMES[0])
        self.status_var = tk.StringVar(value="就绪")

        root.title("BIOBUZZ 控制中心 · 仿真 / 比赛 / AUTO / Java")
        root.configure(bg=BG)
        root.geometry("1180x760")
        root.minsize(900, 560)
        root.grid_rowconfigure(1, weight=1)
        root.grid_columnconfigure(0, weight=0)
        root.grid_columnconfigure(1, weight=1)

        self._build_header()
        self._build_cards()
        self._build_console()
        self._build_footer()
        self._log("sys", "环境",
                  " · ".join(f"{label} {value}" for label, value, _ok
                             in self.env_rows))
        self._log("sys", "控制中心",
                  "就绪 · 选择左边的程序启动，输出会显示在这里")
        self._pump()
        self._tick()

    # ------------------------------------------------------------ 组件
    def _mk(self, parent, text, cmd, primary=False, width=10, small=False):
        tk = self.tk
        return tk.Button(
            parent, text=text, command=cmd, width=width,
            bg=ACCENT if primary else CARD_HI, fg=FG,
            activebackground="#1f2830", activeforeground=FG,
            relief="flat", font=(UI[0], 9 if small else 10), cursor="hand2")

    def _build_header(self):
        tk = self.tk
        head = tk.Frame(self.root, bg=BG)
        head.grid(row=0, column=0, columnspan=2, sticky="ew", padx=14, pady=(12, 6))

        tk.Label(head, text="BIOBUZZ 控制中心", bg=BG, fg=FG,
                 font=("Microsoft YaHei UI", 16, "bold")).pack(side="left")
        tk.Label(head, text="  FTC 2025-26 HIVE 仿真 · 比赛 · AUTO 程序",
                 bg=BG, fg=MUTED, font=UI).pack(side="left", padx=(8, 0))

        env = tk.Frame(head, bg=BG)
        env.pack(side="right")
        missing = [label for label, _v, ok in self.env_rows if not ok]
        badge = "环境 OK" if not missing else "缺少：" + " / ".join(missing)
        dot = tk.Canvas(env, width=10, height=10, bg=BG, highlightthickness=0)
        dot.create_oval(1, 1, 9, 9, fill=OK if not missing else ERR, width=0)
        dot.pack(side="left", padx=(0, 6))
        tk.Label(env, text=badge, bg=BG, fg=OK if not missing else ERR,
                 font=UI_B).pack(side="left")

    def _card(self, parent, title, desc):
        tk = self.tk
        wrap = tk.Frame(parent, bg=CARD, highlightbackground="#2a333d",
                        highlightthickness=1)
        wrap.pack(fill="x", pady=(0, 10), padx=(0, 6))
        tk.Label(wrap, text=title, bg=CARD, fg=FG, font=UI_B,
                 anchor="w").pack(fill="x", padx=12, pady=(10, 0))
        tk.Label(wrap, text=desc, bg=CARD, fg=MUTED, font=(UI[0], 9),
                 anchor="w", justify="left", wraplength=400).pack(
                     fill="x", padx=12, pady=(2, 8))
        body = tk.Frame(wrap, bg=CARD)
        body.pack(fill="x", padx=12, pady=(0, 10))
        return body

    def _build_cards(self):
        tk = self.tk
        from tkinter import ttk

        left = tk.Frame(self.root, bg=BG, width=430)
        left.grid(row=1, column=0, sticky="nsew", padx=(14, 8), pady=(0, 8))
        left.grid_propagate(False)
        left.grid_rowconfigure(0, weight=1)
        left.grid_columnconfigure(0, weight=1)

        canvas = tk.Canvas(left, bg=BG, highlightthickness=0)
        bar = ttk.Scrollbar(left, orient="vertical", command=canvas.yview)
        inner = tk.Frame(canvas, bg=BG)
        canvas.configure(yscrollcommand=bar.set)
        canvas.grid(row=0, column=0, sticky="nsew")
        bar.grid(row=0, column=1, sticky="ns")
        win = canvas.create_window((0, 0), window=inner, anchor="nw")

        def on_conf(_=None):
            canvas.configure(scrollregion=canvas.bbox("all"))
            canvas.itemconfigure(win, width=canvas.winfo_width())

        inner.bind("<Configure>", on_conf)
        canvas.bind("<Configure>", on_conf)

        def wheel(event):
            canvas.yview_scroll(int(-event.delta / 120), "units")

        # 只在鼠标进入左侧列表时接管滚轮，免得在控制台里滚不动文本
        canvas.bind("<Enter>", lambda e: canvas.bind_all("<MouseWheel>", wheel))
        canvas.bind("<Leave>", lambda e: canvas.unbind_all("<MouseWheel>"))
        self._canvas = canvas

        self._card_sandbox(inner)
        self._card_match(inner)
        self._card_batch(inner)
        self._card_eval(inner)
        self._card_search(inner)
        self._card_auto(inner)
        self._card_java_auto(inner)
        self._card_tests(inner)
        self._card_docs(inner)

    # ---- 1. 沙盒
    def _card_sandbox(self, parent):
        body = self._card(parent, "HIVE 翻转沙盒",
                          "纯物理沙盒：投花粉/花蜜、按载荷触发翻转动画、"
                          "轨道相机、预设数量。")
        self._mk(body, "打开窗口", self.open_sandbox, primary=True,
                 width=12).pack(side="left")

    # ---- 2. 比赛
    def _card_match(self, parent):
        body = self._card(parent, "AI 比赛（AI vs AI）",
                          "4 台车打完整 158 s：AUTO 30 s → 换场 8 s → TELEOP 120 s，"
                          "带记分牌、RP 和相机。窗口内可暂停 / 调速。")
        self._mk(body, "打开窗口", self.open_match, primary=True,
                 width=12).pack(side="left")
        self.tk.Label(body, text="seed", bg=CARD, fg=MUTED,
                      font=(UI[0], 9)).pack(side="left", padx=(12, 4))
        self.tk.Entry(body, textvariable=self.seed_var, width=5, bg=CARD_HI,
                      fg=FG, insertbackground=FG, relief="flat",
                      font=MONO).pack(side="left")
        self.tk.Label(body, text="倍速", bg=CARD, fg=MUTED,
                      font=(UI[0], 9)).pack(side="left", padx=(12, 4))
        self.tk.Entry(body, textvariable=self.match_speed, width=4, bg=CARD_HI,
                      fg=FG, insertbackground=FG, relief="flat",
                      font=MONO).pack(side="left")
        for s in ("0.5", "1", "2"):
            self._mk(body, f"{s}×",
                     lambda s=s: self.match_speed.set(s),
                     width=4, small=True).pack(side="left", padx=2)

    # ---- 3. 批量跑分
    def _card_batch(self, parent):
        body = self._card(parent, "批量跑分（headless）",
                          "不开窗口跑多场，输出 JSONL 并汇总胜率 / 均分 / "
                          "TIP / RP。单进程约 28 s 一场。")
        tk = self.tk
        row = tk.Frame(body, bg=CARD)
        row.pack(fill="x")
        for label, var, width in (("场数", self.n_var, 5),
                                  ("seed", self.seed_var, 5),
                                  ("进程", self.jobs_var, 4)):
            tk.Label(row, text=label, bg=CARD, fg=MUTED,
                     font=(UI[0], 9)).pack(side="left", padx=(0, 4))
            tk.Entry(row, textvariable=var, width=width, bg=CARD_HI, fg=FG,
                     insertbackground=FG, relief="flat",
                     font=MONO).pack(side="left", padx=(0, 10))
        self._mk(row, "开始", self.run_batch, primary=True,
                 width=8).pack(side="left")

    # ---- 4. 评估器
    def _card_eval(self, parent):
        tk = self.tk
        body = self._card(parent, "评估器（固定种子）",
                          "跑 N 个固定种子，输出胜率 / 均分 / RP / TIP / 犯规 / "
                          "卡死，并带 95% 置信区间。4 进程 32 场约 10 分钟。"
                          "候选 side 选 red/blue = 单边替换（对手保持基线）。")
        row = tk.Frame(body, bg=CARD)
        row.pack(fill="x")
        self._mk(row, "8 场", lambda: self.run_eval(8), primary=True,
                 width=7).pack(side="left")
        self._mk(row, "32 场", lambda: self.run_eval(32),
                 width=7).pack(side="left", padx=6)

        row2 = tk.Frame(body, bg=CARD)
        row2.pack(fill="x", pady=(6, 0))
        tk.Label(row2, text="候选", bg=CARD, fg=MUTED,
                 font=(UI[0], 9)).pack(side="left", padx=(0, 4))
        om = tk.OptionMenu(row2, self.eval_side, "both", "red", "blue")
        om.configure(bg=CARD_HI, fg=FG, activebackground="#1f2830",
                     activeforeground=FG, relief="flat", highlightthickness=0,
                     font=(UI[0], 9), width=6)
        om["menu"].configure(bg=CARD_HI, fg=FG, font=(UI[0], 9))
        om.pack(side="left")
        self._mk(row2, "对比基线", self.compare_eval,
                 width=10).pack(side="left", padx=6)

        row3 = tk.Frame(body, bg=CARD)
        row3.pack(fill="x", pady=(6, 0))
        tk.Label(row3, text="对手", bg=CARD, fg=MUTED,
                 font=(UI[0], 9)).pack(side="left", padx=(0, 4))
        om2 = tk.OptionMenu(row3, self.opponent_var, *OPPONENT_NAMES)
        om2.configure(bg=CARD_HI, fg=FG, activebackground="#1f2830",
                      activeforeground=FG, relief="flat", highlightthickness=0,
                      font=(UI[0], 9), width=15)
        om2["menu"].configure(bg=CARD_HI, fg=FG, font=(UI[0], 9))
        om2.pack(side="left")

    # ---- 5. 参数搜索
    def _card_search(self, parent):
        tk = self.tk
        body = self._card(parent, "参数搜索（P3）",
                          "随机采样 + 局部爬山，单边替换头对头。只用训练种子调参，"
                          "留出种子验收。每次评估约 1 分钟起。")
        row = tk.Frame(body, bg=CARD)
        row.pack(fill="x")
        self._mk(row, "开始搜索", lambda: self.run_search(False), primary=True,
                 width=10).pack(side="left")
        self._mk(row, "搜索 + 留出验证", lambda: self.run_search(True),
                 width=17).pack(side="left", padx=6)

    # ---- 6. AUTO JSON
    def _card_auto(self, parent):
        body = self._card(parent, "AUTO 程序（JSON / YAML）",
                          "载入声明式例程：只跑前 30 s，或 AUTO + AI 整场。"
                          "真实 FTC Java 请用下方「Java AUTO」卡片。")
        tk = self.tk
        pick = tk.Frame(body, bg=CARD)
        pick.pack(fill="x")
        tk.Entry(pick, textvariable=self.auto_file, bg=CARD_HI, fg=FG,
                 insertbackground=FG, relief="flat",
                 font=MONO).pack(side="left", fill="x", expand=True)
        self._mk(pick, "浏览…", self.browse_auto, width=7,
                 small=True).pack(side="left", padx=(6, 0))

        act = tk.Frame(body, bg=CARD)
        act.pack(fill="x", pady=(6, 0))
        self._mk(act, "校验", self.validate_auto, width=7).pack(side="left")
        self._mk(act, "只跑 AUTO", lambda: self.run_auto(False),
                 primary=True, width=11).pack(side="left", padx=4)
        self._mk(act, "整场", lambda: self.run_auto(True),
                 width=7).pack(side="left")

        act2 = tk.Frame(body, bg=CARD)
        act2.pack(fill="x", pady=(6, 0))
        self._mk(act2, "在比赛窗口打开", self.open_auto_window,
                 width=15).pack(side="left")
        self._mk(act2, "填示例", self.pick_example,
                 width=7).pack(side="left", padx=6)

    # ---- 7. Java AUTO
    def _card_java_auto(self, parent):
        body = self._card(
            parent, "Java AUTO（FTC OpMode）",
            "上传单个 .java + 端口映射 YAML。只跑 AUTO / 整场"
            "（AUTO=Java，换场后 TELEOP=内置 AI）/ 实时观看。"
            "一份 YAML 可映射 A+B；端口用途显式指定，不自动猜。")
        tk = self.tk

        row_j = tk.Frame(body, bg=CARD)
        row_j.pack(fill="x")
        tk.Label(row_j, text=".java", bg=CARD, fg=MUTED,
                 font=(UI[0], 9), width=6, anchor="w").pack(side="left")
        tk.Entry(row_j, textvariable=self.java_file, bg=CARD_HI, fg=FG,
                 insertbackground=FG, relief="flat",
                 font=MONO).pack(side="left", fill="x", expand=True)
        self._mk(row_j, "浏览…", self.browse_java, width=7,
                 small=True).pack(side="left", padx=(6, 0))

        row_c = tk.Frame(body, bg=CARD)
        row_c.pack(fill="x", pady=(4, 0))
        tk.Label(row_c, text="YAML", bg=CARD, fg=MUTED,
                 font=(UI[0], 9), width=6, anchor="w").pack(side="left")
        tk.Entry(row_c, textvariable=self.java_config, bg=CARD_HI, fg=FG,
                 insertbackground=FG, relief="flat",
                 font=MONO).pack(side="left", fill="x", expand=True)
        self._mk(row_c, "浏览…", self.browse_java_config, width=7,
                 small=True).pack(side="left", padx=(6, 0))

        act = tk.Frame(body, bg=CARD)
        act.pack(fill="x", pady=(6, 0))
        self._mk(act, "校验", self.validate_java, width=7).pack(side="left")
        self._mk(act, "只跑 AUTO",
                 lambda: self.run_java_auto(False),
                 primary=True, width=11).pack(side="left", padx=4)
        self._mk(act, "整场",
                 lambda: self.run_java_auto(True),
                 width=7).pack(side="left")
        self._mk(act, "实时观看", self.open_java_view,
                 width=10).pack(side="left", padx=4)

        act2 = tk.Frame(body, bg=CARD)
        act2.pack(fill="x", pady=(6, 0))
        tk.Label(act2, text="倍速", bg=CARD, fg=MUTED,
                 font=(UI[0], 9)).pack(side="left", padx=(0, 4))
        tk.Entry(act2, textvariable=self.java_speed, width=4, bg=CARD_HI, fg=FG,
                 insertbackground=FG, relief="flat",
                 font=MONO).pack(side="left")
        for s in ("0.5", "1", "2"):
            self._mk(act2, f"{s}×",
                     lambda s=s: self.java_speed.set(s),
                     width=4, small=True).pack(side="left", padx=2)
        tk.Label(act2, text="观赛", bg=CARD, fg=MUTED,
                 font=(UI[0], 9)).pack(side="left", padx=(10, 4))
        for val, lab in (("auto-only", "仅AUTO"), ("full", "整场")):
            tk.Radiobutton(
                act2, text=lab, variable=self.java_view_mode, value=val,
                bg=CARD, fg=FG, selectcolor=CARD_HI, activebackground=CARD,
                activeforeground=FG, font=(UI[0], 9),
            ).pack(side="left", padx=2)
        self._mk(act2, "填示例", self.pick_java_example,
                 width=7).pack(side="left", padx=10)
        tk.Label(act2, text="窗内调速/P暂停/1-5视角", bg=CARD, fg="#5b656f",
                 font=(UI[0], 8)).pack(side="left")

    # ---- 8. 测试
    def _card_tests(self, parent):
        body = self._card(parent, "运行测试",
                          "pytest -q：全部用例（约 2 分钟，含 AUTO 格式 / 解释器 / "
                          "端到端）。只跑 AUTO 的纯逻辑用例只要 1 秒。")
        self._mk(body, "全部测试", self.run_tests, primary=True,
                 width=12).pack(side="left")
        self._mk(body, "只跑 AUTO", self.run_tests_auto,
                 width=12).pack(side="left", padx=6)

    # ---- 9. 文档 / 目录
    def _card_docs(self, parent):
        tk = self.tk
        body = self._card(parent, "文档与目录", "打开说明文档或直接跳到目录。")
        r1 = tk.Frame(body, bg=CARD)
        r1.pack(fill="x")
        self._mk(r1, "AUTO 文档", lambda: self.open_path("docs/AUTO_PROGRAMS.md"),
                 width=11).pack(side="left")
        self._mk(r1, "Java AUTO", lambda: self.open_path("docs/JAVA_AUTO.md"),
                 width=10).pack(side="left", padx=6)
        self._mk(r1, "比赛模式", lambda: self.open_path("docs/MATCH.md"),
                 width=9).pack(side="left", padx=6)
        r2 = tk.Frame(body, bg=CARD)
        r2.pack(fill="x", pady=(6, 0))
        self._mk(r2, "项目目录", lambda: self.open_path("."),
                 width=9).pack(side="left")
        self._mk(r2, "日志目录", lambda: self.open_path("logs"),
                 width=9).pack(side="left", padx=6)

    # ---- 控制台
    def _build_console(self):
        tk = self.tk
        from tkinter import ttk

        right = tk.Frame(self.root, bg=BG)
        right.grid(row=1, column=1, sticky="nsew", padx=(0, 14), pady=(0, 8))
        right.grid_rowconfigure(1, weight=1)
        right.grid_columnconfigure(0, weight=1)

        bar = tk.Frame(right, bg=BG)
        bar.grid(row=0, column=0, sticky="ew", pady=(0, 4))
        tk.Label(bar, text="控制台输出", bg=BG, fg=FG,
                 font=UI_B).pack(side="left")
        self._mk(bar, "停止全部", self.stop_all, width=9,
                 small=True).pack(side="right", padx=(6, 0))
        self._mk(bar, "清空", self.clear_console, width=6,
                 small=True).pack(side="right")

        wrap = tk.Frame(right, bg="#0d1117", highlightbackground="#2a333d",
                        highlightthickness=1)
        wrap.grid(row=1, column=0, sticky="nsew")
        wrap.grid_rowconfigure(0, weight=1)
        wrap.grid_columnconfigure(0, weight=1)

        self.text = tk.Text(wrap, bg="#0d1117", fg=FG, insertbackground=FG,
                            relief="flat", font=MONO, wrap="word",
                            state="disabled", padx=10, pady=8)
        self.text.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(wrap, orient="vertical", command=self.text.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.text.configure(yscrollcommand=sb.set)
        self.text.tag_configure("sys", foreground=ACCENT)
        self.text.tag_configure("out", foreground=FG)
        self.text.tag_configure("ok", foreground=OK)
        self.text.tag_configure("err", foreground=ERR)
        self.text.tag_configure("warn", foreground=WARN)

    def _build_footer(self):
        tk = self.tk
        foot = tk.Frame(self.root, bg=BG)
        foot.grid(row=2, column=0, columnspan=2, sticky="ew",
                  padx=14, pady=(0, 10))
        tk.Label(foot, textvariable=self.status_var, bg=BG, fg=MUTED,
                 font=MONO, anchor="w").pack(side="left")
        tk.Label(foot, text=f"根目录 {self.root_path}", bg=BG, fg="#5b656f",
                 font=MONO).pack(side="right")

    # ------------------------------------------------------------ 动作
    def _log(self, kind: str, title: str, line: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        self.text.configure(state="normal")
        self.text.insert("end", f"[{stamp}] ", "warn")
        self.text.insert("end", f"{title} │ ", "warn")
        self.text.insert("end", line + "\n", kind)
        # 限制日志总行数，避免长跑占满内存
        if int(self.text.index("end-1c").split(".")[0]) > 4000:
            self.text.delete("1.0", "1000.0")
        self.text.see("end")
        self.text.configure(state="disabled")

    def _in(self, var, default):
        try:
            return int(str(var.get()).strip() or default)
        except ValueError:
            return default

    def open_sandbox(self):
        self.launcher.run("HIVE 沙盒", ["run.py"], gui=True)

    def open_match(self):
        try:
            speed = float(str(self.match_speed.get()).strip() or "1")
        except ValueError:
            speed = 1.0
        speed = max(0.1, min(speed, 10.0))
        self.launcher.run(
            "比赛",
            ["run_match.py", "--seed", str(self._in(self.seed_var, 7)),
             "--speed", str(speed)],
            gui=True)

    def run_batch(self):
        n = max(1, self._in(self.n_var, 8))
        seed = self._in(self.seed_var, 0)
        jobs = max(1, self._in(self.jobs_var, 1))
        out = f"logs/batch_{time.strftime('%Y%m%d-%H%M%S')}.jsonl"
        self.launcher.run("批量跑分", [
            "run_batch.py", "--n", str(n), "--seed", str(seed),
            "--jobs", str(jobs), "--out", out])

    def browse_auto(self):
        from tkinter import filedialog
        path = filedialog.askopenfilename(
            title="选择 AUTO 程序", initialdir=str(self.auto_dir()),
            filetypes=[("AUTO 程序", "*.json *.yaml *.yml"), ("所有文件", "*.*")])
        if path:
            self.auto_file.set(path)

    def auto_dir(self) -> Path:
        cand = self.root_path / "examples" / "auto"
        return cand if cand.is_dir() else self.root_path

    def pick_example(self):
        files = sorted(self.auto_dir().glob("*.json")) + \
            sorted(self.auto_dir().glob("*.yaml"))
        if not files:
            self._log("warn", "AUTO", "没有找到示例文件（examples/auto/*.json）")
            return
        preferred = [f for f in files if f.name.startswith("red_")]
        self.auto_file.set(str((preferred or files)[0]))
        self._log("sys", "AUTO", f"已填入示例：{(preferred or files)[0].name}")

    def _auto_args(self) -> Optional[list]:
        path = self.auto_file.get().strip()
        if not path:
            self._log("warn", "AUTO", "先选一个 JSON / YAML 文件（或点「浏览…」）")
            return None
        full = Path(path)
        if not full.is_absolute():
            full = self.root_path / full
        if not full.is_file():
            self._log("err", "AUTO", f"文件不存在：{full}")
            return None
        try:
            rel = full.relative_to(self.root_path)
            return [str(rel).replace("\\", "/")]
        except ValueError:
            return [str(full)]

    def validate_auto(self):
        args = self._auto_args()
        if args is None:
            return
        self.launcher.run("AUTO 校验", ["run_auto.py", *args, "--validate"])

    def run_auto(self, full: bool):
        args = self._auto_args()
        if args is None:
            return
        seed = str(self._in(self.seed_var, 7))
        stamp = time.strftime("%Y%m%d-%H%M%S")
        out = f"logs/auto_{stamp}.json"
        cmd = ["run_auto.py", *args, "--seed", seed, "--json", out]
        if full:
            cmd.append("--full")
        else:
            cmd.append("--auto-only")
        self.launcher.run("AUTO", cmd)

    def open_auto_window(self):
        args = self._auto_args()
        if args is None:
            return
        mode = "full"
        self.launcher.run("AUTO 窗口", [
            "run_match.py", "--auto", *args, "--mode", mode,
            "--seed", str(self._in(self.seed_var, 7))], gui=True)

    def java_dir(self) -> Path:
        cand = self.root_path / "examples" / "java"
        return cand if cand.is_dir() else self.root_path

    def browse_java(self):
        from tkinter import filedialog
        path = filedialog.askopenfilename(
            title="选择 FTC Java AUTO 程序",
            initialdir=str(self.java_dir()),
            filetypes=[("Java 源文件", "*.java"), ("所有文件", "*.*")])
        if path:
            self.java_file.set(path)

    def browse_java_config(self):
        from tkinter import filedialog
        path = filedialog.askopenfilename(
            title="选择端口映射 YAML",
            initialdir=str(self.java_dir()),
            filetypes=[("端口配置", "*.yaml *.yml"), ("所有文件", "*.*")])
        if path:
            self.java_config.set(path)

    def pick_java_example(self):
        java, cfg = java_example_paths(self.root_path)
        if java is None or cfg is None:
            self._log("warn", "Java AUTO",
                      "找不到示例（examples/java/AutoShoot.java + "
                      "robot_config_A.yaml）")
            return
        self.java_file.set(str(java))
        self.java_config.set(str(cfg))
        self._log("sys", "Java AUTO",
                  f"已填入示例：{java.name} + {cfg.name}")

    def _java_paths(self) -> Optional[Tuple[str, str]]:
        java_rel = rel_or_abs(self.root_path, self.java_file.get())
        cfg_rel = rel_or_abs(self.root_path, self.java_config.get())
        if java_rel is None:
            self._log("warn", "Java AUTO",
                      "先选 .java（或点「填示例」）")
            return None
        if cfg_rel is None:
            self._log("warn", "Java AUTO",
                      "先选端口映射 YAML（或点「填示例」）")
            return None
        return java_rel, cfg_rel

    def validate_java(self):
        paths = self._java_paths()
        if paths is None:
            return
        java_rel, cfg_rel = paths
        self.launcher.run(
            "Java 校验", build_java_validate_cmd(java_rel, cfg_rel))

    def run_java_auto(self, full: bool = False):
        paths = self._java_paths()
        if paths is None:
            return
        java_rel, cfg_rel = paths
        seed = self._in(self.seed_var, 7)
        mode = "full" if full else "auto-only"
        stamp = time.strftime("%Y%m%d-%H%M%S")
        out = f"logs/java_{'full' if full else 'auto'}_{stamp}.json"
        title = "Java 整场" if full else "Java AUTO"
        self.launcher.run(
            title,
            build_java_run_cmd(java_rel, cfg_rel, seed, out, mode=mode))

    def open_java_view(self):
        paths = self._java_paths()
        if paths is None:
            return
        java_rel, cfg_rel = paths
        seed = self._in(self.seed_var, 7)
        try:
            speed = float(str(self.java_speed.get()).strip() or "1")
        except ValueError:
            speed = 1.0
        speed = max(0.1, min(speed, 10.0))
        mode = str(self.java_view_mode.get() or "auto-only")
        if mode not in ("auto-only", "full"):
            mode = "auto-only"
        self.launcher.run(
            "Java 实时",
            build_java_view_cmd(java_rel, cfg_rel, seed, speed,
                                hold_ticks=4, mode=mode),
            gui=True)

    def run_eval(self, n: int):
        jobs = max(1, self._in(self.jobs_var, 4))
        seed = self._in(self.seed_var, 0)
        out = f"logs/eval_{n}_{time.strftime('%Y%m%d-%H%M%S')}.json"
        self.launcher.run("评估", [
            "run_eval.py", "--n", str(n), "--seed", str(seed),
            "--jobs", str(jobs), "--out", out,
            "--candidate-side", self.eval_side.get(),
            "--opponent", self.opponent_var.get()])

    def compare_eval(self):
        from tkinter import filedialog
        path = filedialog.askopenfilename(
            title="选择 candidate 的 PolicyParams（JSON / YAML）",
            initialdir=str(self.root_path),
            filetypes=[("参数文件", "*.json *.yaml *.yml"), ("所有文件", "*.*")])
        if not path:
            return
        full = Path(path)
        try:
            rel = str(full.relative_to(self.root_path)).replace("\\", "/")
        except ValueError:
            rel = str(full)
        base = "docs/baselines/baseline_v020.json"
        base_path = self.root_path / base
        if not base_path.is_file():
            self._log("err", "评估", f"找不到基线 {base}，先跑一次「32 场」")
            return
        # 默认对齐基线的 seed0（通常为 0），避免与默认 seed_var=7 错位白跑
        base_seed = 0
        try:
            base_data = json.loads(base_path.read_text(encoding="utf-8"))
            base_seed = int(base_data.get("seed0", 0))
        except Exception:
            base_seed = 0
        out = f"logs/compare_{time.strftime('%Y%m%d-%H%M%S')}.json"
        self.launcher.run("评估对比", [
            "run_eval.py", "--n", "32", "--seed", str(base_seed),
            "--jobs", str(max(1, self._in(self.jobs_var, 4))),
            "--params", rel, "--candidate-side", self.eval_side.get(),
            "--opponent", self.opponent_var.get(),
            "--compare", base, "--out", out])

    def run_tests(self):
        self.launcher.run("pytest", ["-m", "pytest", "-q"])

    def run_tests_auto(self):
        self.launcher.run("pytest", [
            "-m", "pytest", "-q", "tests/test_auto_schema.py",
            "tests/test_auto_interpreter.py"])

    def run_search(self, holdout: bool):
        side = self.eval_side.get()
        if side not in ("red", "blue"):
            side = "red"          # 搜索必须选一边做单边替换
        stamp = time.strftime("%Y%m%d-%H%M%S")
        cmd = ["run_search.py", "--candidates", "6", "--seeds", "6",
               "--jobs", str(max(1, self._in(self.jobs_var, 4))),
               "--seed", str(self._in(self.seed_var, 0)),
               "--max-evals", "8", "--side", side,
               "--out", f"logs/search_{stamp}.json"]
        if holdout:
            cmd += ["--holdout-seeds", "16", "--holdout-start", "32"]
        self.launcher.run("参数搜索", cmd)

    def open_path(self, rel: str):
        target = self.root_path / rel
        if rel == "logs" and not target.exists():
            target.mkdir(parents=True, exist_ok=True)
        if not target.exists():
            self._log("err", "打开", f"不存在：{target}")
            return
        try:
            if sys.platform.startswith("win"):
                os.startfile(str(target))          # noqa: S606
            elif sys.platform == "darwin":
                subprocess.Popen(["open", str(target)])
            else:
                subprocess.Popen(["xdg-open", str(target)])
            self._log("sys", "打开", str(target))
        except BaseException as exc:               # noqa: BLE001
            self._log("err", "打开", f"{type(exc).__name__}: {exc}")

    def clear_console(self):
        self.text.configure(state="normal")
        self.text.delete("1.0", "end")
        self.text.configure(state="disabled")

    def stop_all(self):
        n = self.launcher.stop_all()
        self._log("warn", "控制", f"已请求停止 {n} 个进程")

    # ------------------------------------------------------------ 循环
    def _pump(self):
        try:
            while True:
                kind, title, line = self.launcher.queue.get_nowait()
                if kind == "exit":
                    self._log("ok" if "退出码 0" in line else "err", title, line)
                else:
                    self._log(kind, title, line)
        except queue.Empty:
            pass
        self.root.after(80, self._pump)

    def _tick(self):
        n = self.launcher.running()
        self.status_var.set(
            f"运行中 {n} 个进程" if n else "就绪 · 选择左边的程序启动")
        self.root.after(500, self._tick)


def run_center_gui() -> int:
    import tkinter as tk

    root = tk.Tk()
    try:
        cc = ControlCenter(root)
    except BaseException as exc:          # noqa: BLE001
        import traceback
        from tkinter import messagebox
        traceback.print_exc()
        try:
            messagebox.showerror("控制中心启动失败",
                                 f"{type(exc).__name__}: {exc}")
        except BaseException:             # noqa: BLE001
            print(exc)
        try:
            root.destroy()
        except BaseException:             # noqa: BLE001
            pass
        return 1

    def _on_close():
        cc.launcher.stop_all()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", _on_close)
    try:
        root.mainloop()
    finally:
        cc.launcher.stop_all()
    return 0


if __name__ == "__main__":
    raise SystemExit(run_center_gui())
