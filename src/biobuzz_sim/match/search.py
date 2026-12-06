"""参数搜索（P3）：随机搜索 + 局部爬山，评估一律是「单边替换」头对头。

    python run_search.py --candidates 8 --seeds 6 --jobs 4

为什么不做全空间暴力搜索：一场仿真 30–70 s，32 个种子就是 10 分钟。
所以流程是三层漏斗：

    随机采样（粗） → 局部爬山（细） → 32 场训练种子复核 → 32 场留出种子验证

**只用训练种子（默认 0–31）调参，留出种子（默认 32–63）只用来最后验收**，
否则就是拿测试集调参，数字好看但没用。

目标函数（候选方视角，都是「相对基线」的量）：

    obj = 0.1·分差均值 + 1.0·RP 增量 − 1.0·犯规增量 − 0.1·卡死增量

分差按 0.1 折算，是为了让 RP 主导：RP 才是排名真正给分的东西。
"""
from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .eval import evaluate, summarize
from .params import PolicyParams

# 可搜参数：name -> (最小, 最大, 爬山步长, 是否整数)
SEARCH_SPACE: Dict[str, Tuple[float, float, float, bool]] = {
    "farm_timeout_s": (15.0, 60.0, 5.0, False),
    "force_attack_remaining_s": (8.0, 40.0, 4.0, False),
    "park_remaining_s": (4.0, 20.0, 3.0, False),
    "garden_remaining_s": (5.0, 25.0, 4.0, False),
    "garden_max_total": (4.0, 8.0, 1.0, True),
    "flower_reach_m": (0.50, 1.20, 0.10, False),
}

# 行为层可搜空间（2026-12-02）：离散的行为结构，用「枚举邻居」爬山。
# 阈值空间的效应小于比赛噪声（三轮过拟合），大效应在行为层。
BEHAVIOR_SPACE: Dict[str, Tuple[str, ...]] = {
    "role_assign": ("any_any", "feeder_finisher", "finisher_feeder",
                    "finisher_finisher"),
    "shoot_mode": ("any", "pair", "window"),
    "pick_mode": ("nearest", "enemy_first", "hive_side"),
}


def behavior_from_key(key: str) -> dict:
    """把行为空间的一个采样点换成 `BehaviorParams` 的 dict。"""
    role_key, shoot, pick = key.split("|")
    r0, r1 = role_key.split("_")
    return {"role0": r0, "role1": r1, "shoot_mode": shoot, "pick_mode": pick}


def enumerate_behaviors() -> list:
    """行为空间的全部组合（4 × 3 × 3 = 36 个），供全量扫描用。"""
    out = []
    for roles in BEHAVIOR_SPACE["role_assign"]:
        for shoot in BEHAVIOR_SPACE["shoot_mode"]:
            for pick in BEHAVIOR_SPACE["pick_mode"]:
                out.append(f"{roles}|{shoot}|{pick}")
    return out

WEIGHTS = {"score": 1.0, "rp": 0.0, "fouls": 1.0, "stuck": 0.1}
# 2026-12-02：目标只保留「配对分差」。
# 之前 RP 权重 1.0、分差 0.1，两轮搜索都被 RP 的小样本噪声主导
# （训练集分差明明是负的，RP 一抖目标就转正），留出集全部显著更差。
# RP 是离散跳跃量，在 6–16 个种子上方差远大于分差，不该参与打分。


# ---------------------------------------------------------------- 采样
def _quantise(name: str, value: float,
              space: Optional[Dict[str, tuple]] = None) -> float:
    spec = (space or SEARCH_SPACE)[name]
    lo, hi, step, is_int = spec
    value = min(max(value, lo), hi)
    if is_int:
        q = float(int(round(value)))
    elif step < 0.5:
        # 步长 < 0.5（如 flower_reach_m 步长 0.10）不能按 0.5 量化，否则爬山邻居全被吸回原点
        q = round(round(value / step) * step, 6)
    else:
        q = round(value * 2) / 2.0        # 0.5 网格，避免出现 23.37 这种值
    return min(max(q, lo), hi)


def sample_params(rng: np.random.Generator,
                  space: Optional[Dict[str, tuple]] = None) -> dict:
    """在搜索空间里均匀采样一组参数（只返回被搜的字段）。"""
    space = space or SEARCH_SPACE
    out = {}
    for name, (lo, hi, _step, _is_int) in space.items():
        out[name] = _quantise(name, float(rng.uniform(lo, hi)), space)
    return out


def neighbours(params: dict,
               space: Optional[Dict[str, tuple]] = None,
               only: Optional[Sequence[str]] = None) -> List[dict]:
    """每个参数 ±1 步长的邻居（越界自动夹紧，重复的去掉）。"""
    space = space or SEARCH_SPACE
    out: List[dict] = []
    seen = set()
    for name in (only or space.keys()):
        lo, hi, step, _is_int = space[name]
        base = float(params.get(name, lo))
        for delta in (step, -step):
            value = _quantise(name, base + delta, space)
            if not (lo <= value <= hi):
                continue
            cand = dict(params)
            cand[name] = value
            key = _key(cand)
            if key in seen or key == _key(params):
                continue
            seen.add(key)
            out.append(cand)
    return out


def _key(params: dict) -> str:
    return json.dumps({k: params[k] for k in sorted(params)}, sort_keys=True)


def valid(params: dict) -> bool:
    """把参数交给 PolicyParams 校验（范围、类型都对得上才算合法）。"""
    try:
        PolicyParams.from_dict(params)
        return True
    except ValueError:
        return False


# ---------------------------------------------------------------- 目标
def score_summary(summary: dict, base_summary: dict) -> float:
    """候选相对基线的目标值，越大越好。只信配对分差（连续、方差小）。"""
    diff = summary.get("cand_score_diff", {}).get("mean") or 0.0
    fouls = summary.get("fouls_per_match", 0.0) - base_summary.get("fouls_per_match", 0.0)
    stuck = summary.get("stuck_per_match", 0.0) - base_summary.get("stuck_per_match", 0.0)
    return round(WEIGHTS["score"] * diff
                 - WEIGHTS["fouls"] * fouls - WEIGHTS["stuck"] * stuck, 4)


# ---------------------------------------------------------------- 评估
def eval_params(params: Optional[dict], seed0: int, n: int, jobs: int,
                side: str = "red", behavior: Optional[dict] = None) -> dict:
    payload = evaluate(seed0, n, jobs, params, None, side,
                       "scripted_v020", behavior)
    return payload["summary"]


def sweep_behaviors(seed0: int, n: int, jobs: int, side: str = "red",
                    limit: Optional[int] = None, log=print) -> dict:
    """行为层全量扫描：36 个组合各跑 n 场，按配对分差排名。

    行为是离散结构，组合数不多（4 角色分配 × 3 出手时机 × 3 捡球优先级），
    直接扫全量比随机搜索更彻底，也更容易解释「哪个维度真的有用」。
    """
    t0 = time.perf_counter()
    base = eval_params(None, seed0, n, jobs, side)
    log(f"基线（默认行为）：候选均分 {base['candidate_score_mean']:.1f} / "
        f"RP {base['candidate_rp_mean']:.2f}")
    keys = enumerate_behaviors()
    if limit is not None:
        keys = keys[:limit]
    rows = []
    for key in keys:
        beh = behavior_from_key(key)
        summary = eval_params(None, seed0, n, jobs, side, beh)
        obj = score_summary(summary, base)
        rows.append({"key": key, "behavior": beh, "objective": obj,
                     "summary": summary})
        log(f"  {key:38s} obj {obj:+7.2f}  分差 "
            f"{summary['cand_score_diff']['mean']:+6.1f}  "
            f"胜率 {summary['candidate_win_rate']:.0%}")
    rows.sort(key=lambda r: -r["objective"])
    return {
        "kind": "behavior_sweep",
        "side": side, "seed0": seed0, "seeds": n, "jobs": jobs,
        "baseline": base,
        "rows": rows,
        "best": rows[0] if rows else None,
        "wall_s": round(time.perf_counter() - t0, 1),
    }


def search(candidates: int = 4, seeds: int = 16, jobs: int = 8,
           seed0: int = 0, side: str = "red",
           hill_rounds: int = 1, hill_top: int = 2,
           max_evals: int = 6, search_seed: int = 0, log=print) -> dict:
    """粗随机搜索 → 局部爬山；返回历史、基线、最佳参数。

    每次评估要跑 `seeds` 场仿真，很贵，所以有全局预算 `max_evals`：
    预算用完就停，绝不无限爬山。
    """
    t0 = time.perf_counter()
    rng = np.random.default_rng(search_seed)
    budget = int(max_evals)

    log(f"[1/3] 基线（默认参数，{seeds} 个种子）…")
    base_summary = eval_params(PolicyParams().as_dict(), seed0, seeds, jobs, side)
    log(f"      基线：候选均分 {base_summary['candidate_score_mean']:.1f} / "
        f"RP {base_summary['candidate_rp_mean']:.2f} / "
        f"卡死 {base_summary['stuck_per_match']:.1f}")

    history: List[dict] = []
    base_full = PolicyParams().as_dict()
    base_sub = {k: base_full[k] for k in SEARCH_SPACE if k in base_full}
    tried = {_key(base_full), _key(base_sub)}
    spent = {"n": 0}

    def attempt(params: dict, phase: str) -> Optional[dict]:
        if spent["n"] >= budget:
            return None
        key = _key(params)
        if key in tried:
            return None
        tried.add(key)
        spent["n"] += 1
        summary = eval_params(params, seed0, seeds, jobs, side)
        obj = score_summary(summary, base_summary)
        rec = {"params": params, "objective": obj, "summary": summary,
               "phase": phase}
        history.append(rec)
        log(f"      [{spent['n']:2d}/{budget}] {phase}: obj {obj:+.3f}  "
            f"分差 {summary['cand_score_diff']['mean']:+.1f}  "
            f"RP {summary['candidate_rp_mean']:.2f}")
        return rec

    def ranked() -> List[dict]:
        return sorted(history, key=lambda h: -h["objective"])

    log(f"[2/3] 随机搜索（最多 {candidates} 组，预算 {budget} 次评估）…")
    for _ in range(candidates):
        if spent["n"] >= budget:
            break
        params = sample_params(rng)
        if valid(params):
            attempt(params, "random")

    for rnd in range(hill_rounds):
        if spent["n"] >= budget:
            break
        log(f"[3/3] 第 {rnd + 1} 轮局部爬山（top {hill_top}，每个只试 1 个随机邻居）…")
        for item in ranked()[:max(1, hill_top)]:
            if spent["n"] >= budget:
                break
            cands = neighbours(item["params"])
            rng.shuffle(cands)
            for cand in cands:
                if spent["n"] >= budget:
                    break
                if valid(cand):
                    if attempt(cand, f"hill{rnd + 1}") is not None:
                        break                 # 每个个体只真正评估 1 个新邻居

    final = ranked()
    return {
        "side": side,
        "seed0": seed0,
        "seeds": seeds,
        "jobs": jobs,
        "candidates": candidates,
        "hill_rounds": hill_rounds,
        "search_seed": search_seed,
        "max_evals": budget,
        "evals_used": spent["n"],
        "baseline": base_summary,
        "baseline_params": PolicyParams().as_dict(),
        "history": history,
        "best": final[0] if final else None,
        "wall_s": round(time.perf_counter() - t0, 1),
    }


def validate_holdout(best_params: dict, base_params: dict, seed0: int, n: int,
                     jobs: int, side: str = "red") -> dict:
    """留出种子上做一次正式验收：候选 vs 基线，配对比较。"""
    from .eval import compare

    cand_rows = evaluate(seed0, n, jobs, best_params, None, side)["matches"]
    base_rows = evaluate(seed0, n, jobs, base_params, None, side)["matches"]
    cand_sum = summarize(cand_rows)
    base_sum = summarize(base_rows)
    return {
        "seed0": seed0,
        "n": n,
        "candidate": cand_sum,
        "baseline": base_sum,
        "compare": compare(base_rows, cand_rows),
        "passed": _acceptance(cand_sum, base_sum),
    }


def _acceptance(cand: dict, base: dict) -> dict:
    """计划 §9 P3 的验收线：留出种子上胜率 ≥60% 或 RP +0.5，且不退化。"""
    win_ok = cand["candidate_win_rate"] >= 0.60
    rp_delta = cand["candidate_rp_mean"] - base["candidate_rp_mean"]
    rp_ok = rp_delta >= 0.5
    no_regress = (cand["stuck_per_match"] <= base["stuck_per_match"] + 2.0
                  and cand["fouls_per_match"] <= base["fouls_per_match"] + 0.5)
    return {"win_rate_ok": bool(win_ok), "rp_ok": bool(rp_ok),
            "rp_delta": round(rp_delta, 3),
            "no_regression": bool(no_regress),
            "passed": bool((win_ok or rp_ok) and no_regress)}


# ---------------------------------------------------------------- 保存
def save_result(result: dict, path, holdout: Optional[dict] = None) -> Path:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    payload = dict(result)
    if holdout is not None:
        payload["holdout"] = holdout
    p.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                 encoding="utf-8")
    return p
