"""固定种子批量评估：指标、配对比较、置信区间、基线快照。

    python run_eval.py --n 32 --seed 0 --jobs 4 --out docs/baselines/baseline_v020.json
    python run_eval.py --n 32 --seed 0 --compare docs/baselines/baseline_v020.json \
                       --params candidate.json

设计：
  · 每场结果完全由 (seed, PolicyParams) 决定，与进程分配无关 —— 可复现；
  · 配对比较按 seed 对齐（同一 seed 跑 baseline 与 candidate），
    报逐场差值的均值 + 95% t 置信区间；
  · 「卡死」是**代理指标**（上界）：某车连续 8 s **净位移** < 0.10 m、携带数没增加、
    且剩余时间 > 20 s。用净位移是因为卡住的车会按 0.7 s 节奏倒车恢复，
    来回摆动时最大位移很大。该口径会把合法的 `hold`（在站位等队友）也算进去，
    所以它是「长时间不推进」的计数，不是严格的故障判定。
"""
from __future__ import annotations

import argparse
import json
import math
import platform
import subprocess
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np

from . import rules
from .params import PolicyParams

# 卡死代理指标
STUCK_WINDOW_S = 8.0
STUCK_MOVE_M = 0.10
STUCK_BEFORE_REMAINING_S = 20.0
SAMPLE_DT = 0.25

# 双尾 95% 的 t 临界值（df → t）。df ≥ 30 用正态近似。
_T95 = {
    1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447,
    7: 2.365, 8: 2.306, 9: 2.262, 10: 2.228, 11: 2.201, 12: 2.179,
    13: 2.160, 14: 2.145, 15: 2.131, 16: 2.120, 17: 2.110, 18: 2.101,
    19: 2.093, 20: 2.086, 21: 2.080, 22: 2.074, 23: 2.069, 24: 2.064,
    25: 2.060, 26: 2.056, 27: 2.052, 28: 2.048, 29: 2.045, 30: 2.042,
}


# ---------------------------------------------------------------- 统计
def t_critical(df: int, confidence: float = 0.95) -> float:
    """双尾 t 临界值；本文件只支持 0.95，df 超出查表范围用 1.96。"""
    if confidence != 0.95:
        raise ValueError("只实现 0.95")
    if df <= 0:
        return float("nan")
    return _T95.get(df, 1.96)


def mean(values: Sequence[float]) -> float:
    return sum(values) / len(values) if values else 0.0


def paired_ci(deltas: Sequence[float]) -> dict:
    """配对差值的均值与 95% 置信区间。"""
    n = len(deltas)
    if n == 0:
        return {"n": 0, "mean": 0.0, "lo": 0.0, "hi": 0.0, "se": 0.0}
    m = mean(deltas)
    if n == 1:
        return {"n": 1, "mean": round(m, 2), "lo": None, "hi": None, "se": None}
    var = sum((d - m) ** 2 for d in deltas) / (n - 1)
    se = math.sqrt(var / n)
    t = t_critical(n - 1)
    return {"n": n, "mean": round(m, 2), "lo": round(m - t * se, 2),
            "hi": round(m + t * se, 2), "se": round(se, 3)}


# ---------------------------------------------------------------- 单场
def _stuck_events(samples: List[dict]) -> int:
    """按 (robot, ≥8 s 时间窗) 数卡死次数。samples 按时间升序。

    窗口取「刚好跨过 8 s」的那一段；判定后整段跳过，避免同一段被重复计数。
    """
    events = 0
    by_robot: Dict[str, List[dict]] = {}
    for s in samples:
        by_robot.setdefault(s["key"], []).append(s)
    for rows in by_robot.values():
        n = len(rows)
        start = 0
        i = 0
        while i < n:
            while start < i and rows[i]["t"] - rows[start]["t"] > STUCK_WINDOW_S:
                start += 1
            s0 = start - 1 if start > 0 else 0
            if rows[i]["t"] - rows[s0]["t"] >= STUCK_WINDOW_S - 1e-9:
                span = rows[s0:i + 1]
                # 用「净位移」而不是「最大位移」：卡住的车会按 0.7 s 节奏倒车恢复，
                # 来回摆动时最大位移很大，但 8 s 后的净位移接近 0。
                net = math.hypot(span[-1]["x"] - span[0]["x"],
                                 span[-1]["y"] - span[0]["y"])
                gained = span[-1]["carried"] - span[0]["carried"]
                if (net < STUCK_MOVE_M and gained <= 0
                        and rows[i]["remaining"] > STUCK_BEFORE_REMAINING_S):
                    events += 1
                    start = i + 1        # 同一段只记一次
            i += 1
    return events


def build_policies(seed: int, params: Optional[dict] = None,
                   side: str = "both",
                   opponent: str = "scripted_v020",
                   behavior: Optional[dict] = None) -> dict:
    """按「候选控制了哪一边」构建双方策略。

    side = "red" / "blue"：**单边替换** —— 候选只换这一边，另一边是对手；
    side = "both"：两边同参数（配置 A / 配置 B 的配对比较）。

    `opponent` 只作用于非候选那一边，取 `match.opponents.OPPONENTS` 里的名字。
    `behavior` 是行为层参数（`BehaviorParams` 的 dict），只作用于候选方。
    """
    from .behavior import BehaviorParams
    from .opponents import make_opponent
    from .policies import ScriptedPolicy

    cand = PolicyParams.from_dict(params) if params else PolicyParams()
    base = PolicyParams()
    cand_beh = (BehaviorParams.from_dict(behavior) if behavior
                else BehaviorParams())
    base_beh = BehaviorParams()
    red_pp = cand if side in ("both", "red") else base
    blue_pp = cand if side in ("both", "blue") else base
    red_beh = cand_beh if side in ("both", "red") else base_beh
    blue_beh = cand_beh if side in ("both", "blue") else base_beh
    rng = np.random.default_rng(int(seed))

    if side == "both":
        red = ScriptedPolicy("red", rng, params=red_pp, behavior=red_beh)
        blue = ScriptedPolicy("blue", rng, params=blue_pp, behavior=blue_beh)
    elif side == "red":
        red = ScriptedPolicy("red", rng, params=red_pp, behavior=red_beh)
        blue = make_opponent(opponent, "blue", rng, blue_pp)
    else:
        red = make_opponent(opponent, "red", rng, red_pp)
        blue = ScriptedPolicy("blue", rng, params=blue_pp, behavior=blue_beh)
    return {"red": red, "blue": blue}


def run_match(seed: int, params: Optional[dict] = None,
              seconds: Optional[float] = None,
              side: str = "both",
              opponent: str = "scripted_v020",
              behavior: Optional[dict] = None) -> dict:
    """跑一场并返回指标（含卡死代理指标与候选方视角）。"""
    from .runner import MatchRunner

    cand_side = side if side in ("red", "blue") else "red"
    wall0 = time.perf_counter()
    runner = MatchRunner(seed=seed, visuals=False, field_collision=True,
                         policies=build_policies(seed, params, side, opponent,
                                                 behavior))
    samples: List[dict] = []
    next_sample = 0.0
    try:
        ts = float(runner.world.model.opt.timestep)
        while not runner.finished:
            if seconds is not None and runner.world.time >= seconds:
                break
            runner.step(ts)
            t = float(runner.world.time)
            if t >= next_sample:
                next_sample = t + SAMPLE_DT
                rem = float(runner.clock.remaining)
                for key, rob in runner.world.robots.items():
                    p = runner.world.data.xpos[rob.body]
                    samples.append({"key": key, "t": t,
                                    "x": float(p[0]), "y": float(p[1]),
                                    "carried": len(rob.carried),
                                    "remaining": rem})
        result = runner.result()
    finally:
        runner.close()
    wall = time.perf_counter() - wall0

    red, blue = result["red"], result["blue"]
    for s in (red, blue):
        s["rp_total"] = s.get("rp", {}).get("rp", 0)
    me = red if cand_side == "red" else blue
    opp = blue if cand_side == "red" else red
    opp_key = "blue" if cand_side == "red" else "red"
    opp_pol = runner.policies.get(opp_key)
    return {
        "seed": seed,
        "params": (PolicyParams.from_dict(params) if params
                   else PolicyParams()).as_dict(),
        "behavior": dict(behavior or {}),
        "candidate_side": cand_side,
        "opponent": opponent,
        "opponent_state": (opp_pol.snapshot()
                           if hasattr(opp_pol, "snapshot") else None),
        "wall_s": round(wall, 2),
        "time": result["time"],
        "winner": result["winner"],
        "red": _side(red),
        "blue": _side(blue),
        # 候选方视角：单边替换时这就是「候选 vs 基线」的对战结果
        "cand": {
            "score": me["score"],
            "opp_score": opp["score"],
            "score_diff": me["score"] - opp["score"],
            "rp": me["rp_total"],
            "opp_rp": opp["rp_total"],
            "win": result["winner"] == cand_side,
            "tips": me["tips"],
        },
        "tips": red["tips"] + blue["tips"],
        "rp_total": red["rp_total"] + blue["rp_total"],
        "fouls": red["fouls_gained"] + blue["fouls_gained"],
        "stuck": _stuck_events(samples),
    }


def _side(side: dict) -> dict:
    return {
        "score": side["score"],
        "rp": side.get("rp_total", side.get("rp", {}).get("rp", 0)),
        "tips": side["tips"],
        "auto_points": side["auto_points"],
        "teleop_points": side["teleop_points"],
        "leave_park": side["leave_park"],
        "flower_points": side["flower_points"],
        "garden_points": side["garden_points"],
        "remnant_points": side["remnant_points"],
        "fouls": side["fouls_gained"],
    }


# ---------------------------------------------------------------- 汇总
def summarize(rows: List[dict], wall_s: Optional[float] = None) -> dict:
    n = len(rows)
    if n == 0:
        return {"n": 0}
    wins = {"red": 0, "blue": 0, "tie": 0}
    for r in rows:
        wins[r["winner"]] += 1
    cand_side = rows[0].get("candidate_side", "red")
    cand_wins = sum(1 for r in rows if r["winner"] == _cand_side_of(r))
    diffs = [_cand_metrics(r)[2] for r in rows]
    out = {
        "n": n,
        "seeds": [r["seed"] for r in rows],
        "candidate_side": cand_side,
        "opponent": rows[0].get("opponent", "scripted_v020"),
        "opponent_blocks_mean": round(mean([
            (r.get("opponent_state") or {}).get("blocks", 0) for r in rows]), 2),
        "opponent_poaches_mean": round(mean([
            (r.get("opponent_state") or {}).get("poaches", 0) for r in rows]), 2),
        "candidate_win_rate": round(cand_wins / n, 3),
        "candidate_score_mean": round(mean([_cand_metrics(r)[0] for r in rows]), 2),
        "opponent_score_mean": round(mean([_cand_metrics(r)[1] for r in rows]), 2),
        "candidate_rp_mean": round(mean([
            r["cand"]["rp"] if r.get("cand")
            else r[_cand_side_of(r)]["rp"] for r in rows]), 3),
        "cand_score_diff": paired_ci(diffs),
        "red_mean": round(mean([r["red"]["score"] for r in rows]), 2),
        "blue_mean": round(mean([r["blue"]["score"] for r in rows]), 2),
        "rp_per_match": round(mean([r["rp_total"] for r in rows]), 3),
        "tips_per_match": round(mean([r["tips"] for r in rows]), 3),
        "fouls_per_match": round(mean([r["fouls"] for r in rows]), 3),
        "stuck_per_match": round(mean([r["stuck"] for r in rows]), 3),
        "auto_points_mean": round(mean([r["red"]["auto_points"]
                                        + r["blue"]["auto_points"] for r in rows]), 2),
        "flower_points_mean": round(mean([r["red"]["flower_points"]
                                          + r["blue"]["flower_points"] for r in rows]), 2),
        "garden_points_mean": round(mean([r["red"]["garden_points"]
                                          + r["blue"]["garden_points"] for r in rows]), 2),
        "win_rate": {k: round(v / n, 3) for k, v in wins.items()},
        "match_wall_s_mean": round(mean([r["wall_s"] for r in rows]), 2),
    }
    if wall_s is not None:
        out["wall_s"] = round(wall_s, 1)
    return out


# ---------------------------------------------------------------- 配对
def _cand_side_of(row: dict) -> str:
    return row.get("candidate_side", "red")


def _cand_metrics(row: dict) -> tuple:
    """(候选方得分, 对手得分, 分差)；兼容没有 `cand` 字段的旧快照。"""
    if row.get("cand"):
        c = row["cand"]
        return c["score"], c["opp_score"], c["score_diff"]
    side = _cand_side_of(row)
    me = row[side]["score"]
    opp = row["blue" if side == "red" else "red"]["score"]
    return me, opp, me - opp


def _side_metrics(row: dict, side: str) -> tuple:
    """按指定 side 取 (己方分, 对手分, 分差)。"""
    me = row[side]["score"]
    opp = row["blue" if side == "red" else "red"]["score"]
    return me, opp, me - opp


def compare(base_rows: List[dict], cand_rows: List[dict]) -> dict:
    """按 seed 对齐，逐场求差值 + 95% CI。

    单边替换时看 `cand_score` / `cand_score_diff`：那是「候选 vs 基线」的直接对战；
    `red_score` / `blue_score` 只在两边都用同一套参数时才有意义。
    """
    base = {r["seed"]: r for r in base_rows}
    cand = {r["seed"]: r for r in cand_rows}
    seeds = sorted(set(base) & set(cand))
    if not seeds:
        return {"error": "两组没有共同 seed"}

    side = _cand_side_of(cand[seeds[0]])
    out = {"n": len(seeds), "seeds": seeds,
           "candidate_side": side, "metrics": {}}

    # 按每场候选的实际阵营对齐基线，避免 base(both→red) 与 cand(blue) 错位比较
    paired_specs = {
        "cand_score": lambda c, b: _side_metrics(c, _cand_side_of(c))[0] - _side_metrics(b, _cand_side_of(c))[0],
        "opp_score": lambda c, b: _side_metrics(c, _cand_side_of(c))[1] - _side_metrics(b, _cand_side_of(c))[1],
        "cand_score_diff": lambda c, b: _side_metrics(c, _cand_side_of(c))[2] - _side_metrics(b, _cand_side_of(c))[2],
        "red_score": lambda c, b: c["red"]["score"] - b["red"]["score"],
        "blue_score": lambda c, b: c["blue"]["score"] - b["blue"]["score"],
        "rp_total": lambda c, b: c["rp_total"] - b["rp_total"],
        "tips": lambda c, b: c["tips"] - b["tips"],
        "stuck": lambda c, b: c["stuck"] - b["stuck"],
        "fouls": lambda c, b: c["fouls"] - b["fouls"],
    }
    for name, fn in paired_specs.items():
        out["metrics"][name] = paired_ci([fn(cand[s], base[s]) for s in seeds])

    # 候选方在「对齐种子」里的头对头表现
    paired_cand = [cand[s] for s in seeds]
    h2h = [_cand_metrics(r)[2] for r in paired_cand]
    out["head_to_head"] = paired_ci(h2h)
    out["candidate_wins"] = sum(1 for r in paired_cand
                                if r["winner"] == _cand_side_of(r))
    out["candidate_win_rate"] = round(out["candidate_wins"] / len(paired_cand), 3) \
        if paired_cand else 0.0

    better = sum(1 for s in seeds
                 if _side_metrics(cand[s], _cand_side_of(cand[s]))[2]
                 > _side_metrics(base[s], _cand_side_of(cand[s]))[2])
    worse = sum(1 for s in seeds
                if _side_metrics(cand[s], _cand_side_of(cand[s]))[2]
                < _side_metrics(base[s], _cand_side_of(cand[s]))[2])
    out["cand_better"] = {"better": better, "worse": worse,
                          "same": len(seeds) - better - worse}
    return out


# ---------------------------------------------------------------- 驱动
def evaluate(seed0: int, n: int, jobs: int,
             params: Optional[dict] = None,
             seconds: Optional[float] = None,
             side: str = "both",
             opponent: str = "scripted_v020",
             behavior: Optional[dict] = None) -> dict:
    jobs_list = [(seed0 + i, params, seconds, side, opponent, behavior)
                 for i in range(n)]
    t0 = time.perf_counter()
    if jobs > 1 and n > 1:
        with ProcessPoolExecutor(max_workers=jobs) as ex:
            rows = list(ex.map(_run_job, jobs_list))
    else:
        rows = [_run_job(j) for j in jobs_list]
    return {"summary": summarize(rows, time.perf_counter() - t0),
            "matches": rows}


def _run_job(job) -> dict:
    seed, params, seconds, side, opponent, behavior = job
    return run_match(seed, params, seconds, side, opponent, behavior)


def _git_rev(root: Path) -> str:
    try:
        return subprocess.run(["git", "-C", str(root), "rev-parse", "--short", "HEAD"],
                              capture_output=True, text=True, timeout=10
                              ).stdout.strip() or "unknown"
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def build_snapshot(payload: dict, params: PolicyParams,
                   seed0: int, jobs: int, root: Path,
                   side: str = "both") -> dict:
    try:
        import mujoco
        mj = mujoco.__version__
    except ImportError:
        mj = "unknown"
    return {
        "kind": "biobuzz.eval/1",
        "label": "baseline_v020",
        "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "git": _git_rev(root),
        "python": platform.python_version(),
        "mujoco": mj,
        "seed0": seed0,
        "jobs": jobs,
        "candidate_side": side,
        "params": params.as_dict(),
        "summary": payload["summary"],
        "matches": payload["matches"],
    }


def _fmt_ci(ci: dict) -> str:
    if ci.get("lo") is None:
        return f"{ci['mean']:+.2f}（样本太少）"
    return f"{ci['mean']:+.2f}  95% CI [{ci['lo']:+.2f}, {ci['hi']:+.2f}]"


def main(argv: Optional[list] = None) -> int:
    ap = argparse.ArgumentParser(description="BIOBUZZ 固定种子批量评估")
    ap.add_argument("--n", type=int, default=32, help="场数（默认 32）")
    ap.add_argument("--seed", type=int, default=0, help="起始种子（默认 0）")
    ap.add_argument("--jobs", type=int, default=1, help="并行进程数")
    ap.add_argument("--out", default=None, help="把结果写成 JSON（含逐场明细）")
    ap.add_argument("--jsonl", default=None, help="把逐场结果写成 JSONL")
    ap.add_argument("--params", default=None,
                    help="PolicyParams 的 JSON/YAML（当作 candidate）")
    ap.add_argument("--candidate-side", choices=["red", "blue", "both"],
                    default="both",
                    help="候选参数控制哪一边：red/blue = 单边替换（对手保持基线），"
                         "both = 两边同参数（默认）")
    ap.add_argument("--opponent", default="scripted_v020",
                    help="对手策略；单边替换时作用于非候选那一边。"
                         "可选：scripted_v020 / counter_blocker / "
                         "counter_poacher / counter_mix / counter_utility / "
                         "baseline / aggressive / feeder / greedy / searcher")
    ap.add_argument("--compare", default=None,
                    help="与已有的 baseline JSON 做配对比较")
    ap.add_argument("--seconds", type=float, default=None,
                    help="只跑前 N 秒（调试用，指标会失真）")
    args = ap.parse_args(argv)

    root = Path(__file__).resolve().parents[3]
    params = PolicyParams.load(args.params) if args.params else PolicyParams()
    side = args.candidate_side

    payload = evaluate(args.seed, args.n, args.jobs,
                       params.as_dict() if args.params else None,
                       args.seconds, side, args.opponent)
    summary = payload["summary"]
    print(json.dumps(summary, ensure_ascii=False, indent=2))

    if side == "both":
        print("\n提示：--candidate-side both 时两队都用候选参数，"
              "看 red/blue 均分；要做「候选 vs 基线」对战请用 "
              "--candidate-side red 或 blue。")
    elif summary.get("n", 0) > 0:
        opp_side = "blue" if side == "red" else "red"
        print(f"\n单边替换：候选 = {side}（对手 = {opp_side}，"
              f"策略 {args.opponent}）")
        print(f"  候选胜率 {summary['candidate_win_rate']:.1%}"
              f"  ({summary['candidate_win_rate'] * summary['n']:.0f}/{summary['n']})")
        print(f"  头对头分差 {_fmt_ci(summary['cand_score_diff'])}")
        print(f"  对手防守：封站位 {summary['opponent_blocks_mean']:.1f} 次/场，"
              f"抢球 {summary['opponent_poaches_mean']:.1f} 次/场")

    if args.jsonl:
        p = Path(args.jsonl)
        p.parent.mkdir(parents=True, exist_ok=True)
        with open(p, "w", encoding="utf-8") as f:
            for row in payload["matches"]:
                f.write(json.dumps(row, ensure_ascii=False) + "\n")
        print(f"逐场写入 {p}")

    snap = None
    if args.out:
        snap = build_snapshot(payload, params, args.seed, args.jobs, root, side)

    if args.compare:
        base = json.loads(Path(args.compare).read_text(encoding="utf-8"))
        base_rows = base.get("matches", [])
        if not base_rows:
            print(f"{args.compare}: 没有 matches 明细，无法配对比较")
            return 2
        cmp = compare(base_rows, payload["matches"])
        if "error" in cmp:
            print(f"\n配对比较失败：{cmp['error']}")
            return 2
        print(f"\n配对比较（candidate − baseline，按 seed 对齐；"
              f"候选方 = {cmp['candidate_side']}）")
        for name, ci in cmp["metrics"].items():
            print(f"  {name:16s} {_fmt_ci(ci)}")
        h2h = cmp["head_to_head"]
        print(f"  头对头分差（候选自己的 {h2h['n']} 场）{_fmt_ci(h2h)}")
        print(f"  候选胜率 {cmp['candidate_win_rate']:.1%}"
              f"（{cmp['candidate_wins']}/{cmp['n']}）")
        print(f"  分差更好 / 更差 / 持平: "
              f"{cmp['cand_better']['better']} / {cmp['cand_better']['worse']} / "
              f"{cmp['cand_better']['same']}")
        if snap is not None:
            snap["compare_to"] = args.compare
            snap["compare"] = cmp

    if args.out and snap is not None:
        p = Path(args.out)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(snap, ensure_ascii=False, indent=2),
                     encoding="utf-8")
        print(f"快照写入 {p}")
    return 0


if __name__ == "__main__":                        # pragma: no cover
    raise SystemExit(main())
