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
    assert (root / "run_java_auto.py").is_file()
    assert (root / "run_java_auto_view.py").is_file()
    assert (root / "src" / "biobuzz_sim").is_dir()


def test_env_report_shape():
    rows = cc.env_report()
    names = [r[0] for r in rows]
    assert "Python" in names and "MuJoCo" in names
    assert "JDK" in names
    for _label, _value, ok in rows:
        assert isinstance(ok, bool)


def test_java_example_paths():
    root = cc.project_root()
    java, cfg = cc.java_example_paths(root)
    assert java is not None and java.is_file()
    assert cfg is not None and cfg.is_file()
    assert java.suffix == ".java"
    assert cfg.suffix in (".yaml", ".yml")


def test_rel_or_abs_roundtrip():
    root = cc.project_root()
    java, cfg = cc.java_example_paths(root)
    rel = cc.rel_or_abs(root, str(java))
    assert rel is not None and rel.endswith(".java")
    assert java.name == "DualStarterbotAuto.java"
    assert cfg.name == "robot_config_starterbot_AB.yaml"
    assert cc.rel_or_abs(root, "") is None
    assert cc.rel_or_abs(root, "does/not/exist.java") is None


def test_java_cli_builders():
    cmd_v = cc.build_java_validate_cmd("examples/java/AutoShoot.java",
                                       "examples/java/robot_config_A.yaml")
    assert cmd_v[0] == "tools/robot_config.py"
    assert "--java" in cmd_v
    cmd_r = cc.build_java_run_cmd("a.java", "c.yaml", 7, "logs/out.json")
    assert cmd_r[:2] == ["run_java_auto.py", "a.java"]
    assert "--json" in cmd_r and "logs/out.json" in cmd_r
    assert "--mode" in cmd_r and "auto-only" in cmd_r
    cmd_f = cc.build_java_run_cmd("a.java", "c.yaml", 7, "logs/f.json",
                                  mode="full")
    assert "full" in cmd_f
    cmd_w = cc.build_java_view_cmd("a.java", "c.yaml", 3, 1.0)
    assert cmd_w[0] == "run_java_auto_view.py"
    assert "--speed" in cmd_w and "1.0" in cmd_w
    assert "--hold-ticks" in cmd_w and "4" in cmd_w
    assert "--mode" in cmd_w and "auto-only" in cmd_w
    cmd_f = cc.build_java_view_cmd("a.java", "c.yaml", 3, 1.0, mode="full")
    assert "full" in cmd_f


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
