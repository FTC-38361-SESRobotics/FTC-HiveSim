"""运维大屏遥测快照。"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional


def tip_load_pct(world, alliance: str) -> float:
    load = 0.0
    try:
        up = world.up_cell_index(alliance)
        for bid, rec in world.elements.items():
            if rec.get("carried") or rec.get("disabled"):
                continue
            if world._inside_cell(alliance, bid, up, strict=True):
                load += float(rec.get("mass", 0.0))
        return 100.0 * load / max(1e-6, float(world.tip_mass_kg))
    except Exception:  # noqa: BLE001
        return 0.0


def robot_row(world, key: str, ex=None) -> Dict[str, Any]:
    rob = world.robots.get(key)
    if rob is None:
        return {"key": key, "alive": False}
    p = world.data.xpos[rob.body]
    yaw = float(world.robot_yaw(key))
    va = world._qvel_adr(rob.body)
    vx = float(world.data.qvel[va])
    vy = float(world.data.qvel[va + 1])
    spd = math.hypot(vx, vy)
    kinds: List[str] = []
    for bid in rob.carried:
        kinds.append(str(world.elements[bid].get("kind", "?")))
    row: Dict[str, Any] = {
        "key": key,
        "alive": True,
        "alliance": rob.alliance,
        "x": round(float(p[0]), 3),
        "y": round(float(p[1]), 3),
        "z": round(float(p[2]), 3),
        "yaw_deg": round(math.degrees(yaw), 1),
        "speed": round(spd, 3),
        "carried": len(rob.carried),
        "kinds": kinds,
        "fly_omega": round(float(getattr(rob, "fly_omega", 0.0)), 2),
    }
    if ex is not None:
        try:
            sol = ex.compute_turret() if rob.carried else {}
            row["aim_err_deg"] = round(math.degrees(ex._aim_error()), 1)
            row["turret_ok"] = float(sol.get("ok", 0.0)) if sol else 0.0
            row["fly_rpm"] = round(float(sol.get("rpm", 0.0)), 0) if sol else 0.0
            row["shots"] = int(getattr(ex, "shots", 0))
        except Exception:  # noqa: BLE001
            row["aim_err_deg"] = 0.0
            row["turret_ok"] = 0.0
            row["fly_rpm"] = 0.0
            row["shots"] = 0
    return row


def build_telemetry(session) -> Dict[str, Any]:
    """从 MatchSession 抽一帧遥测 dict（可 JSON）。"""
    m = session.runner
    w = m.world
    sc = m.score.summary()
    phase = m.clock.phase
    robots = {
        k: robot_row(w, k, m.executors.get(k))
        for k in ("A", "B", "C", "D")
        if k in w.robots
    }
    events = []
    try:
        for e in list(m.score.events)[-12:]:
            events.append({
                "t": round(float(e.t), 2),
                "phase": e.phase,
                "alliance": e.alliance,
                "kind": e.kind,
                "points": int(e.points),
                "note": getattr(e, "note", "") or "",
            })
    except Exception:  # noqa: BLE001
        pass

    drive = session.drive_key
    primary = robots.get(drive) or {}
    return {
        "type": "tele",
        "t": round(float(m.clock.t), 3),
        "phase": phase,
        "remaining": round(float(m.clock.remaining), 2),
        "finished": bool(m.finished),
        "paused": bool(session.paused),
        "speed": float(session.speed),
        "seed": int(session.seed),
        "mode": session.mode,
        "seat": session.seat,
        "human_on": bool(session.human_on),
        "aim_map": bool(session.aim_map),
        "camera": session.orbit.mode,
        "score": {
            "red": int(sc["red"]["score"]),
            "blue": int(sc["blue"]["score"]),
            "red_tips": int(sc["red"]["tips"]),
            "blue_tips": int(sc["blue"]["tips"]),
        },
        "tip_pct": {
            "red": round(tip_load_pct(w, "red"), 1),
            "blue": round(tip_load_pct(w, "blue"), 1),
        },
        "hive_tips": {
            "red": int(w._tips.get("red", 0)),
            "blue": int(w._tips.get("blue", 0)),
        },
        "robots": robots,
        "primary": primary,
        "events": events,
        "accept": dict(session.accept_status),
        "java": dict(session.java_status),
        "history": {
            "score_diff": list(session.hist_score_diff[-120:]),
            "tip_red": list(session.hist_tip_red[-120:]),
            "speed_a": list(session.hist_speed_a[-120:]),
        },
    }
