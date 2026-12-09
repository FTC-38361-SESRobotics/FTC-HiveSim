"""BIOBUZZ 融合验收终端 —— 交互 REPL。

启动::

    python run_accept.py

命令见 ``help``。会话结果可 ``save`` 到 logs/accept_session_*.json。
"""
from __future__ import annotations

import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import List, Optional

from .checklist import CHECKS, CheckItem, Session, by_group, by_id, by_tag
from . import runners

ROOT = Path(__file__).resolve().parents[3]


# ── 彩色（Windows 10+ VT；失败则降级）──────────────────────────
class C:
    RESET = "\033[0m"
    BOLD = "\033[1m"
    DIM = "\033[2m"
    RED = "\033[91m"
    GREEN = "\033[92m"
    YELLOW = "\033[93m"
    BLUE = "\033[94m"
    MAGENTA = "\033[95m"
    CYAN = "\033[96m"
    GRAY = "\033[90m"
    WHITE = "\033[97m"
    BG = "\033[48;5;235m"


def _enable_vt() -> None:
    if sys.platform != "win32":
        return
    try:
        import ctypes
        kernel32 = ctypes.windll.kernel32
        h = kernel32.GetStdHandle(-11)
        mode = ctypes.c_uint32()
        if kernel32.GetConsoleMode(h, ctypes.byref(mode)):
            kernel32.SetConsoleMode(h, mode.value | 0x0004)
    except Exception:  # noqa: BLE001
        pass


def paint(text: str, *styles: str) -> str:
    if not sys.stdout.isatty() or os.environ.get("NO_COLOR"):
        return text
    return "".join(styles) + text + C.RESET


def hr(char: str = "─", n: int = 72) -> str:
    return paint(char * n, C.DIM)


STATUS_STYLE = {
    "PENDING": (C.GRAY, "····"),
    "PASS": (C.GREEN, "PASS"),
    "FAIL": (C.RED, "FAIL"),
    "SKIP": (C.YELLOW, "SKIP"),
    "MANUAL_OK": (C.CYAN, "M-OK"),
    "MANUAL_BAD": (C.MAGENTA, "M-BAD"),
}


def fmt_status(st: str) -> str:
    col, lab = STATUS_STYLE.get(st, (C.WHITE, st))
    return paint(f"{lab:6}", col, C.BOLD)


class AcceptTerminal:
    def __init__(self):
        self.session = Session()
        self._last_detail = ""

    # ── 画面 ─────────────────────────────────────────────
    def banner(self) -> None:
        ver = "?"
        try:
            from biobuzz_sim import __version__
            ver = __version__
        except Exception:  # noqa: BLE001
            pass
        print()
        print(paint("╔══════════════════════════════════════════════════════════════════════╗", C.CYAN))
        print(paint("║", C.CYAN) + paint("  BIOBUZZ HiveSim · 融合验收终端", C.BOLD, C.WHITE)
              + paint(f"   v{ver}".ljust(28), C.DIM)
              + paint("║", C.CYAN))
        print(paint("║", C.CYAN) + paint("  把 A人手 / B观赛 / C Pinpoint / D CAD / TIP回归 收进一个 REPL", C.GRAY)
              + paint(" ║", C.CYAN))
        print(paint("╚══════════════════════════════════════════════════════════════════════╝", C.CYAN))
        print(paint(f"  工作目录 {ROOT}", C.DIM))
        print(paint("  输入 help 看命令；list 看清单；auto all 跑全部自动项；quit match 开人机窗", C.DIM))
        print()

    def print_list(self, items: Optional[List[CheckItem]] = None) -> None:
        items = items or CHECKS
        print(hr())
        print(paint(f"{'ID':6} {'组':4} {'状态':6}  标题", C.BOLD))
        print(hr("·"))
        cur_g = None
        for c in items:
            if c.group != cur_g:
                cur_g = c.group
                print(paint(f" ▸ {cur_g}", C.CYAN, C.BOLD))
            st = self.session.get(c.id).status
            kind = {"auto": "⚙", "gui": "🖥", "hybrid": "⇄", "info": "ℹ"}.get(c.kind, "?")
            print(f"  {paint(c.id, C.YELLOW)}  {c.group:4} {fmt_status(st)} {kind} {c.title}")
        print(hr())
        counts = self.session.counts()
        if counts:
            bits = "  ".join(f"{k}={v}" for k, v in sorted(counts.items()))
            print(paint(f"  会话统计: {bits}", C.DIM))
        print()

    def print_detail(self, c: CheckItem) -> None:
        st = self.session.get(c.id)
        print()
        print(paint(f"━━ {c.id} · {c.title} ", C.BOLD, C.CYAN) + paint(f"[{c.group}/{c.kind}]", C.DIM))
        print(paint("期望: ", C.BOLD) + c.expect)
        print(paint("怎么做:", C.BOLD))
        for line in c.how.split("\n"):
            print(f"  {line}")
        print(paint("请确认:", C.BOLD))
        for i, tip in enumerate(c.look_for, 1):
            print(f"  {i}. {tip}")
        if c.cmd_hint:
            print(paint("CLI 等价:", C.DIM))
            print(paint(f"  {c.cmd_hint}", C.GRAY))
        if c.auto_key:
            print(paint(f"自动键: {c.auto_key}  →  命令 run {c.id} 或 auto {c.auto_key}", C.DIM))
        print(paint(f"当前状态: {st.status}", C.BOLD), end="")
        if st.note:
            print(paint(f"  · {st.note}", C.DIM), end="")
        print()
        if st.detail:
            print(hr("·"))
            print(st.detail)
        print()

    def print_help(self) -> None:
        print()
        print(paint("命令一览", C.BOLD, C.CYAN))
        print(hr())
        rows = [
            ("help", "本帮助"),
            ("list [组|tag]", "清单（如 list A / list TIP / list smoke）"),
            ("show <ID>", "某一条的完整验收说明"),
            ("status", "会话通过率摘要"),
            ("env", "版本 / JDK / CAD 开关"),
            ("run <ID>", "跑该条：自动则测，GUI 则打印步骤并可选拉起窗口"),
            ("ok <ID> [备注]", "人工标 MANUAL_OK"),
            ("bad <ID> [备注]", "人工标 MANUAL_BAD"),
            ("skip <ID> [备注]", "跳过"),
            ("reset [ID]", "清会话或单条"),
            ("auto all|env|…", "直接跑 runners 自动键"),
            ("gui <预设>", "新开控制台："
             + ", ".join(runners.GUI_PRESETS.keys())),
            ("guide", "推荐验收路线（按顺序）"),
            ("save [path]", "导出 JSON 报告到 logs/"),
            ("cls / clear", "清屏"),
            ("quit / exit", "离开"),
        ]
        for cmd, desc in rows:
            print(f"  {paint(f'{cmd:18}', C.YELLOW)} {desc}")
        print()
        print(paint("推荐第一次验收:", C.BOLD))
        print("  1) env")
        print("  2) auto all          ← 自动全家桶（几分钟）")
        print("  3) gui match         ← 人手座位 + G AIM MAP")
        print("  4) gui java-full     ← TELEOP 接管")
        print("  5) gui java-pinpoint ← 看闭环轨迹")
        print("  6) ok A01 / ok B01 … ← 人工项打勾")
        print("  7) save")
        print()

    def print_guide(self) -> None:
        print()
        print(paint("推荐验收路线（融合 A–D + TIP）", C.BOLD, C.CYAN))
        print(hr())
        steps = [
            ("① 环境", "env  →  确认版本与 JDK"),
            ("② 自动回归", "auto all  →  pytest + AutoShoot/Pinpoint/Dual ≥26"),
            ("③ 人手 A", "gui match → 切座位红A/蓝C/红AB；TELEOP WASD；双车 IJKL"),
            ("④ 观赛 B", "同窗按 G 看 AIM MAP；` 键位；Z 藏 HUD"),
            ("⑤ Java 接管", "gui java-full → AUTO 后选座位开车"),
            ("⑥ Pinpoint C", "gui java-pinpoint → 看闭环到站射击"),
            ("⑦ CAD D", "近看车身框体；对照 env 里 use_cad_frame=true"),
            ("⑧ 收口", "ok/bad 打人工项 → save → 把 JSON 丢回来或留档"),
        ]
        for a, b in steps:
            print(f"  {paint(a, C.GREEN, C.BOLD)}  {b}")
        print()
        print(paint("纯 GUI 项需要你眼睛确认后用 ok/bad 记账；自动项 run/auto 会自己写 PASS/FAIL。", C.DIM))
        print()

    # ── 动作 ─────────────────────────────────────────────
    def do_run(self, cid: str) -> None:
        c = by_id(cid)
        if c is None:
            print(paint(f"没有 ID {cid}", C.RED))
            return
        self.print_detail(c)
        if c.kind in ("auto", "info", "hybrid") and c.auto_key:
            key = c.auto_key
            if key not in runners.AUTO_HANDLERS:
                print(paint(f"无自动处理器 {key}", C.RED))
                return
            print(paint(f"⏳ 运行自动项 {key} …", C.YELLOW))
            t0 = time.perf_counter()
            ok, detail = runners.AUTO_HANDLERS[key]()
            dt = time.perf_counter() - t0
            self.session.set(c.id, "PASS" if ok else "FAIL",
                             note=("达标" if ok else "未达标"),
                             detail=detail, elapsed_s=dt)
            print(hr("·"))
            print(detail)
            print(paint("PASS" if ok else "FAIL", C.GREEN if ok else C.RED, C.BOLD),
                  paint(f"  ({dt:.1f}s)", C.DIM))
            if c.kind == "hybrid":
                print(paint("这是 hybrid：自动分只证明分数；观赛观感请再用 ok/bad 记一笔。", C.DIM))
            return
        # 纯 GUI
        print(paint("本条以人工为主。可输入:", C.YELLOW))
        print(f"  gui match | gui java-full | gui java-pinpoint | gui center")
        print(f"  看完后:  ok {c.id}   或   bad {c.id} 原因")

    def do_auto(self, key: str) -> None:
        key = key.strip()
        if key not in runners.AUTO_HANDLERS:
            print(paint(f"未知 auto 键: {key}", C.RED))
            print("可选:", ", ".join(sorted(runners.AUTO_HANDLERS)))
            return
        # 若有对应 checklist 项，同步写会话
        linked = [c for c in CHECKS if c.auto_key == key]
        print(paint(f"⏳ auto {key} …", C.YELLOW))
        t0 = time.perf_counter()
        ok, detail = runners.AUTO_HANDLERS[key]()
        dt = time.perf_counter() - t0
        print(hr("·"))
        print(detail)
        print(paint("PASS" if ok else "FAIL", C.GREEN if ok else C.RED, C.BOLD),
              paint(f"  ({dt:.1f}s)", C.DIM))
        for c in linked:
            self.session.set(c.id, "PASS" if ok else "FAIL",
                             note=key, detail=detail, elapsed_s=dt)
        if key == "all_auto":
            # 拆不开子结果时至少 ALL01
            self.session.set("ALL01", "PASS" if ok else "FAIL",
                             detail=detail, elapsed_s=dt)

    def do_gui(self, key: str) -> None:
        ok, msg = runners.launch_gui(key.strip())
        print(paint(msg, C.GREEN if ok else C.RED))

    def do_mark(self, cid: str, status: str, note: str = "") -> None:
        c = by_id(cid)
        if c is None:
            print(paint(f"没有 ID {cid}", C.RED))
            return
        self.session.set(c.id, status, note=note)
        print(fmt_status(status), paint(c.id, C.YELLOW), c.title,
              paint(note, C.DIM) if note else "")

    def do_status(self) -> None:
        total = len(CHECKS)
        counts = self.session.counts()
        done = sum(v for k, v in counts.items() if k != "PENDING")
        print()
        print(paint(f"进度 {done}/{total}", C.BOLD),
              " ".join(f"{paint(k, STATUS_STYLE.get(k, (C.WHITE,))[0])}={v}"
                       for k, v in sorted(counts.items())))
        bad = [cid for cid, r in self.session.results.items()
               if r.status in ("FAIL", "MANUAL_BAD")]
        if bad:
            print(paint("问题项: " + ", ".join(bad), C.RED))
        print()

    def do_save(self, path: Optional[str] = None) -> None:
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        out = Path(path) if path else ROOT / "logs" / f"accept_session_{ts}.json"
        out.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "saved_at": datetime.now().isoformat(timespec="seconds"),
            "root": str(ROOT),
            "counts": self.session.counts(),
            "items": [],
        }
        try:
            from biobuzz_sim import __version__
            payload["version"] = __version__
        except Exception:  # noqa: BLE001
            payload["version"] = None
        for c in CHECKS:
            r = self.session.get(c.id)
            payload["items"].append({
                "id": c.id, "group": c.group, "title": c.title,
                "kind": c.kind, "status": r.status, "note": r.note,
                "elapsed_s": r.elapsed_s, "detail": r.detail,
                "expect": c.expect,
            })
        out.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                       encoding="utf-8")
        print(paint(f"已写入 {out}", C.GREEN))

    # ── REPL ─────────────────────────────────────────────
    def dispatch(self, line: str) -> bool:
        """返回 False 表示退出。"""
        line = line.strip()
        if not line:
            return True
        parts = line.split(maxsplit=1)
        cmd = parts[0].lower()
        arg = parts[1] if len(parts) > 1 else ""

        if cmd in ("q", "quit", "exit"):
            return False
        if cmd in ("cls", "clear"):
            os.system("cls" if sys.platform == "win32" else "clear")
            self.banner()
            return True
        if cmd in ("h", "help", "?"):
            self.print_help()
            return True
        if cmd == "guide":
            self.print_guide()
            return True
        if cmd == "list":
            if not arg:
                self.print_list()
            elif arg.upper() in {c.group for c in CHECKS}:
                self.print_list(by_group(arg))
            else:
                items = by_tag(arg)
                if not items:
                    print(paint(f"无组/标签 {arg}", C.RED))
                else:
                    self.print_list(items)
            return True
        if cmd == "show":
            c = by_id(arg)
            if not c:
                print(paint("用法: show REG03", C.RED))
            else:
                self.print_detail(c)
            return True
        if cmd == "status":
            self.do_status()
            return True
        if cmd == "env":
            self.do_auto("env")
            return True
        if cmd == "run":
            if not arg:
                print(paint("用法: run REG03", C.RED))
            else:
                self.do_run(arg)
            return True
        if cmd == "auto":
            if not arg:
                print(paint("用法: auto all | env | java_pinpoint | …", C.RED))
            else:
                self.do_auto(arg)
            return True
        if cmd == "gui":
            if not arg:
                print("预设:", ", ".join(runners.GUI_PRESETS))
            else:
                self.do_gui(arg)
            return True
        if cmd == "ok":
            bits = arg.split(maxsplit=1)
            if not bits or not bits[0]:
                print(paint("用法: ok A01 [备注]", C.RED))
            else:
                self.do_mark(bits[0], "MANUAL_OK", bits[1] if len(bits) > 1 else "")
            return True
        if cmd == "bad":
            bits = arg.split(maxsplit=1)
            if not bits or not bits[0]:
                print(paint("用法: bad A01 原因", C.RED))
            else:
                self.do_mark(bits[0], "MANUAL_BAD", bits[1] if len(bits) > 1 else "")
            return True
        if cmd == "skip":
            bits = arg.split(maxsplit=1)
            if not bits or not bits[0]:
                print(paint("用法: skip C01", C.RED))
            else:
                self.do_mark(bits[0], "SKIP", bits[1] if len(bits) > 1 else "")
            return True
        if cmd == "reset":
            if not arg:
                self.session = Session()
                print(paint("会话已清空", C.YELLOW))
            else:
                c = by_id(arg)
                if c:
                    self.session.results.pop(c.id, None)
                    print(paint(f"已重置 {c.id}", C.YELLOW))
            return True
        if cmd == "save":
            self.do_save(arg or None)
            return True

        print(paint(f"未知命令: {cmd}  （help 查看）", C.RED))
        return True

    def repl(self) -> int:
        _enable_vt()
        self.banner()
        self.print_guide()
        while True:
            try:
                line = input(paint("accept❯ ", C.CYAN, C.BOLD))
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not self.dispatch(line):
                break
        self.do_status()
        print(paint("可先 save 再退出。再见。", C.DIM))
        return 0


def main(argv: Optional[List[str]] = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    term = AcceptTerminal()
    # 非交互：python run_accept.py auto all
    if argv:
        # 拼成一行命令
        line = " ".join(argv)
        term.banner()
        term.dispatch(line)
        if argv[0].lower() in ("auto", "run", "env"):
            term.do_status()
        return 0
    return term.repl()


if __name__ == "__main__":
    raise SystemExit(main())
