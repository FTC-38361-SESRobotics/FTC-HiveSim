"""控制中心 / 比赛窗口的非可视化逻辑（不建 Tk 窗口，毫秒级）。"""
from __future__ import annotations

import queue
import time
from pathlib import Path

from biobuzz_sim.auto.errors import AutoIssue, AutoLoadError
from biobuzz_sim.gui import control_center as cc
from biobuzz_sim.gui.match_view import _examples_dir, _format_issues


def test_project_root_has_entrypoints():
    root = cc.project_root()
    assert (root / "run.py").is_file()
    assert (root / "run_match.py").is_file()
    assert (root / "run_auto.py").is_file()
    assert (root / "src" / "biobuzz_sim").is_dir()


def test_env_report_shape():
    rows = cc.env_report()
    names = [r[0] for r in rows]
    assert "Python" in names and "MuJoCo" in names
    for _label, _value, ok in rows:
        assert isinstance(ok, bool)


def test_examples_dir_found():
    d = _examples_dir()
    assert d.is_dir()
    assert (d / "red_2bot.json").is_file()


def test_format_issues_truncates():
    issues = [AutoIssue(f"p{i}", "x", f"m{i}") for i in range(20)]
    text = _format_issues(AutoLoadError(issues, "f.json"))
    assert "m0" in text
    assert "还有 8 处" in text
    assert "m19" not in text


def test_launcher_streams_output_and_exit_code():
    launcher = cc.Launcher(cc.project_root())
    proc = launcher.run("t", ["-c", "print('hello-launcher')"])
    assert proc is not None

    seen = []
    deadline = time.time() + 30
    while time.time() < deadline:
        try:
            item = launcher.queue.get(timeout=0.2)
        except queue.Empty:
            if launcher.running() == 0:
                break
            continue
        seen.append(item)
        if "退出码" in str(item[2]):
            break

    text = " ".join(str(i[2]) for i in seen)
    assert "hello-launcher" in text
    assert "退出码 0" in text
    assert launcher.running() == 0


def test_launcher_reports_failure():
    launcher = cc.Launcher(cc.project_root())
    proc = launcher.run("t", ["-c", "import sys; sys.exit(5)"])
    assert proc is not None
    deadline = time.time() + 30
    text = ""
    while time.time() < deadline:
        try:
            item = launcher.queue.get(timeout=0.2)
        except queue.Empty:
            if launcher.running() == 0:
                break
            continue
        text += str(item[2])
        if "退出码" in text:
            break
    assert "退出码 5" in text


def test_stop_all_with_no_jobs_is_safe():
    launcher = cc.Launcher(cc.project_root())
    assert launcher.stop_all() == 0
