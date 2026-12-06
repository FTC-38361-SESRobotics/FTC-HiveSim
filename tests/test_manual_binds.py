"""MANUAL V1 键位与帮助表。"""
from biobuzz_sim.gui.manual_binds import HELP_ROWS, ManualBinder


def test_help_rows_cover_core_actions():
    blob = " ".join(f"{a} {b}" for a, b in HELP_ROWS)
    for need in ("前进", "左移", "左转", "进球", "吐球", "投篮", "暂停"):
        assert need in blob


def test_binder_wasd_qe_mecanum():
    b = ManualBinder()
    b.press("w")
    b.press("a")          # 左移，不是转向
    b.press("q")
    i = b.poll()
    assert i.vx > 0 and i.vy > 0 and i.wz > 0
    b.release("w")
    b.release("a")
    b.release("q")
    i = b.poll()
    assert i.vx == 0 and i.vy == 0 and abs(i.wz) < 1e-9


def test_binder_edges_once():
    b = ManualBinder()
    b.press("space")
    assert b.poll().shoot_edge
    assert not b.poll().shoot_edge


def test_outtake_and_force_api():
    from biobuzz_sim.match.runner import MatchRunner
    r = MatchRunner(seed=1, visuals=False, field_collision=False,
                    human_alliance="red")
    ex = r.executors["A"]
    ex.robot.carried.clear()
    assert ex.outtake_one() is False
    assert ex.force_fire() is False
