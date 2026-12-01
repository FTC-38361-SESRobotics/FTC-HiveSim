"""AI 比赛层：时钟、事件计分、策略、执行器、整场 runner。

    from biobuzz_sim.match import MatchRunner
    m = MatchRunner(seed=7, visuals=False)
    print(m.run()["red"])
"""
from .actions import Action
from .clock import MatchClock
from .observation import Observation
from .policies import ManualPolicy, PhasePolicy, ScriptedPolicy
from .runner import MatchRunner
from .scoring import Scoreboard

__all__ = ["Action", "MatchClock", "MatchRunner", "Observation",
           "Scoreboard", "ScriptedPolicy", "ManualPolicy", "PhasePolicy"]
