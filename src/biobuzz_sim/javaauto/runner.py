"""把 Java 程序与 MuJoCo 世界接起来的主循环。

一次 tick = **Java 提交一次功率 → Python 步进一个控制周期 → 写回状态**。
两边严格交替，用共享内存的 tick/seq 握手。

控制周期取 4 ms（250 Hz），与真实 FTC 的 4 ms 控制环一致。
AUTO 30 s = 7500 个 tick。
"""
from __future__ import annotations

import json
import math
import struct
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from biobuzz_sim.javaauto.bus import (CMD_HEADER, MAGIC, STATE_HEADER,
                                      FLAG_FINISHED, SharedBus)

CTRL_DT = 0.004          # 4 ms 控制周期（与真实 FTC 一致）
AUTO_SECONDS = 30.0

# 底盘几何（与 physics/robot_model.py StarterBot 一致）
WHEEL_R = 0.052                # 104 mm GripForce
DRIVE_RPM = 312.0              # 5203 19.2:1
WHEEL_SPEED = DRIVE_RPM * 2 * math.pi / 60.0 * WHEEL_R     # m/s
HALF_TRACK = 0.415 * 0.5 + 0.005  # 轮心 y = ROBOT_W/2 + 0.005（与 robot_model 一致）
HALF_WB = 0.258 * 0.5          # WHEELBASE / 2（robot_model）
MAX_WZ = 3.2


def wheels_to_body(motors: List[float]) -> Tuple[float, float, float]:
    """四轮功率 → 机体系 (vx, vy, wz)。X 型麦轮正解（与 mj_match 逆解对偶）。

    轮序：0=LF 1=RF 2=LB 3=RB。功率 ∈ [-1,1] × WHEEL_SPEED → 线速度贡献。
    """
    if len(motors) < 4:
        return 0.0, 0.0, 0.0
    lf, rf, lb, rb = (float(motors[i]) * WHEEL_SPEED for i in range(4))
    vx = 0.25 * (lf + rf + lb + rb)
    vy = 0.25 * (-lf + rf + lb - rb)
    k = HALF_WB + HALF_TRACK
    wz = 0.25 * (lf - rf + lb - rb) / max(k, 1e-3)
    vx = max(-WHEEL_SPEED, min(WHEEL_SPEED, vx))
    vy = max(-WHEEL_SPEED, min(WHEEL_SPEED, vy))
    wz = max(-MAX_WZ, min(MAX_WZ, wz))
    return vx, vy, wz


def wheels_to_vx_wz(motors: List[float]) -> Tuple[float, float]:
    """兼容旧测试：四轮 → (vx, wz)。侧移见 wheels_to_body。"""
    vx, _vy, wz = wheels_to_body(motors)
    return vx, wz


def car_key_from_sim(sim: str) -> Optional[str]:
    """从模拟器端口名取出车号：`m_A0` / `m_B_launch0` / `imu_C` → A/B/C。"""
    if not sim:
        return None
    if sim.startswith("imu_") and len(sim) >= 5 and sim[4] in "ABCD":
        return sim[4]
    parts = sim.split("_")
    if len(parts) < 2:
        return None
    token = parts[1]
    if token in ("A", "B", "C", "D"):
        return token
    if token and token[0] in "ABCD":
        return token[0]
    return None


def drive_powers_for_car(motor_sim: Sequence[str], powers: Sequence[float],
                         car: str) -> List[float]:
    """抽出某车四个驱动轮功率，下标 0..3 对应 m_<车>0..3；缺的填 0。"""
    out = [0.0, 0.0, 0.0, 0.0]
    for i, sim in enumerate(motor_sim):
        if car_key_from_sim(sim) != car:
            continue
        if len(sim) >= 2 and sim[-1].isdigit() and "intake" not in sim \
                and "launch" not in sim:
            idx = int(sim[-1])
            if 0 <= idx < 4 and i < len(powers):
                out[idx] = float(powers[i])
    return out


def launch_power_for_car(motor_sim: Sequence[str], powers: Sequence[float],
                         car: str) -> float:
    best = 0.0
    for i, sim in enumerate(motor_sim):
        if car_key_from_sim(sim) != car or "launch" not in sim:
            continue
        if i < len(powers):
            best = max(best, abs(float(powers[i])))
    return best


def intake_power_for_car(motor_sim: Sequence[str], powers: Sequence[float],
                         car: str) -> float:
    """该车 intake 电机功率绝对值（多口取最大）。"""
    best = 0.0
    for i, sim in enumerate(motor_sim):
        if car_key_from_sim(sim) != car or "intake" not in sim:
            continue
        if i < len(powers):
            best = max(best, abs(float(powers[i])))
    return best


def cars_with_drive(motor_sim: Sequence[str]) -> List[str]:
    """配置里出现过驱动轮的车号（有序列表）。"""
    seen = []
    for sim in motor_sim:
        car = car_key_from_sim(sim)
        if car is None or car in seen:
            continue
        if "intake" in sim or "launch" in sim:
            continue
        # m_A0 这类
        if sim.startswith(f"m_{car}") and sim[-1:].isdigit():
            seen.append(car)
    return seen


class JavaMatch:
    """一场「Java 程序 vs 内置策略」的比赛。

    红方由用户的 Java 程序控制，蓝方仍用内置策略 —— 这样能直接对比
    「用户程序」和「内置 AI」在同一局面下的表现。
    """

    def __init__(self, cfg: dict, seed: int, java_class: str,
                 bus_dir: Path, classpath: Path, alliance: str = "red"):
        self.cfg = cfg
        self.seed = seed
        self.java_class = java_class
        self.bus_dir = bus_dir
        self.classpath = classpath
        self.alliance = alliance
        self.proc: Optional[subprocess.Popen] = None
        self.tick = 0
        self.java_exited = False
        self.trace = []
        self.java_done = False
        self.timed_out = False
        self._last_motors = []
        self._last_servos = []
        self._cmd_by_car: Dict[str, Tuple[float, float, float]] = {}
        self._acked_seq = -1
        self._cmd_log = []
        self.java_stdout = ""
        self.java_stderr = ""
        self._shot_gate = {"red": 0.0, "blue": 0.0}
        self._execs: Dict[str, object] = {}

        motors, servos, sensors = self._port_order()
        self.motors, self.servos, self.sensors = motors, servos, sensors
        self.motor_sim = [sim for sim, _n in motors]
        self.servo_sim = [sim for sim, _n in servos]
        self.sensor_sim = [sim for sim, _n in sensors]
        self.drive_cars = cars_with_drive(self.motor_sim)

    def _port_order(self):
        motors = sorted((v["sim"], k) for k, v in
                        (self.cfg.get("motors") or {}).items())
        servos = sorted((v["sim"], k) for k, v in
                        (self.cfg.get("servos") or {}).items())
        sensors = sorted((v["sim"], k) for k, v in
                         (self.cfg.get("sensors") or {}).items())
        return motors, servos, sensors

    def _drive_cmd_for(self, key: str) -> Tuple[float, float, float]:
        if key in self._cmd_by_car:
            return self._cmd_by_car[key]
        if not self._cmd_by_car and self.drive_cars == []:
            return self._vx, self._vy, self._wz
        return 0.0, 0.0, 0.0

    def _sync_drive_actions(self, m) -> None:
        """把当前 Java (vx, vy, wz) 写入本方执行器的 drive 动作，避免 inner(dt) 先 _stop()
        再二次调 _apply_mecanum（v0.8.0 惯性减速 3.6 > 加速 2.4 会把车速压死在 0.01 m/s）。"""
        from biobuzz_sim.match.actions import Action
        for key, ex in m.executors.items():
            if ex.alliance != self.alliance:
                continue
            vx, vy, wz = self._drive_cmd_for(key)
            ex.action = Action("drive", vx=vx, vy=vy, wz=wz)

    def _apply_aux(self, w) -> None:
        """舵机状态记录 + intake 吸球 + 发射电机门控出手（不再重复调 _apply_mecanum）。"""
        for key, rob in w.robots.items():
            if rob.alliance != self.alliance:
                continue
            self._apply_servos(w, key)
            self._maybe_intake_from_motor(w, key, rob)
            self._maybe_fire_from_motor(w, key, rob)

    def _sensor_kind_map(self) -> Dict[str, str]:
        """端口名 → 传感器类型（YAML 省略 kind 时按端口前缀推断）。

        pinpoint = goBILDA Pinpoint 里程计，占 3 槽（x 米 / y 米 / yaw 弧度，
        世界系），与 imu 同为多槽传感器。
        """
        kinds: Dict[str, str] = {}
        for _name, spec in (self.cfg.get("sensors") or {}).items():
            sim = spec["sim"]
            kind = spec.get("kind", "")
            if not kind:
                if sim.startswith("imu_"):
                    kind = "imu"
                elif sim.endswith("_color"):
                    kind = "color"
                elif sim.endswith("_touch"):
                    kind = "touch"
                elif sim.endswith("_pinpoint"):
                    kind = "pinpoint"
                else:
                    kind = "distance"
            kinds[sim] = kind
        return kinds

    def attach(self, w, m) -> None:
        """让外部主循环接管（可视化运行器用它）。

        与 run() 的区别：这里不自己步进，只把 Java 的功率准备好，
        由调用方在 `_driving=True` 时通过 `Action("drive")` 驱动，每物理步只调一次 `_apply_mecanum`。
        """
        from biobuzz_sim.match.actions import Action

        self._vx = self._vy = self._wz = 0.0
        self._driving = False
        self._java_driving = False
        inner = w.controller
        jm = self
        orig_pol = m.policies.get(self.alliance)

        class _JavaBridgePolicy:
            def act(self, obs):
                if jm._driving:
                    keys = ("A", "B") if jm.alliance == "red" else ("C", "D")
                    return {
                        k: Action("drive",
                                  vx=jm._drive_cmd_for(k)[0],
                                  vy=jm._drive_cmd_for(k)[1],
                                  wz=jm._drive_cmd_for(k)[2])
                        for k in keys
                    }
                if orig_pol is not None:
                    return orig_pol.act(obs)
                return {}

        m.policies[self.alliance] = _JavaBridgePolicy()

        def _ctrl(dt: float) -> None:
            if self._driving and m.clock.phase == "AUTO":
                self._sync_drive_actions(m)
            if inner is not None:
                inner(dt)
            if self._driving and m.clock.phase == "AUTO":
                self._apply_aux(w)

        w.controller = _ctrl

    def kill(self) -> None:
        """结束 Java 子进程并回收句柄。"""
        if self.proc is None:
            return
        if self.proc.poll() is None:
            try:
                self.proc.kill()
                self.proc.wait(timeout=3.0)
            except Exception:       # noqa: BLE001
                pass
        for pipe in (self.proc.stdout, self.proc.stderr):
            if pipe is not None:
                try:
                    pipe.close()
                except Exception:   # noqa: BLE001
                    pass

    # ------------------------------------------------------------ 子进程
    def start_java(self, step_ms: Optional[float] = None) -> None:
        # 真实物理步长（240 Hz = 4.1667 ms；若 hold_ticks/steps_per_tick > 1 需按实际推进步长传入）
        if step_ms is not None and step_ms > 0:
            self._step_ms = float(step_ms)
        else:
            w0 = getattr(self, "_world_ref", None)
            self._step_ms = (float(w0.model.opt.timestep) * 1000.0
                             if w0 is not None else 4.0)
        from biobuzz_sim.javaauto.env import find_jdk, java_executable
        jdk = find_jdk()
        if jdk is None:
            raise RuntimeError("未找到 JDK，请安装 JDK 17+ 或设置 JAVA_HOME")
        java = java_executable(jdk)

        name_to_sim = {n: v["sim"] for n, v in
                       (self.cfg.get("motors") or {}).items()}
        # YAML motors.*.inverted=true → Java 侧 DcMotorImpl 的接线符号取反
        # （wiringSign=-1），模拟"接线反了"；key 用 sim 端口名与
        # HardwareMap.MOTOR_INVERTED 的查询键一致。
        motor_inverted = {
            v["sim"]: bool(v.get("inverted", False))
            for v in (self.cfg.get("motors") or {}).values()
            if isinstance(v, dict)
        }
        servo_name_to_sim = {n: v["sim"] for n, v in
                             (self.cfg.get("servos") or {}).items()}
        sensor_name_to_sim = {n: v["sim"] for n, v in
                              (self.cfg.get("sensors") or {}).items()}
        # SensorReader 对 imu/pinpoint 输出 3 个浮点，其余占 1 格；
        # 索引必须按步长累加。
        sensor_kinds = self._sensor_kind_map()
        sensor_index: Dict[str, int] = {}
        sensor_off = 0
        for sim in self.sensor_sim:
            sensor_index[sim] = sensor_off
            sensor_off += 3 if sensor_kinds.get(sim) in ("imu", "pinpoint") else 1
        mapping = {
            "name_to_sim": name_to_sim,
            "motor_inverted": motor_inverted,
            "servo_name_to_sim": servo_name_to_sim,
            "sensor_name_to_sim": sensor_name_to_sim,
            "motor_index": {sim: i for i, sim in enumerate(self.motor_sim)},
            "servo_index": {sim: i for i, sim in enumerate(self.servo_sim)},
            "sensor_index": sensor_index,
            # 真实物理步长（240 Hz = 4.1667 ms）。Java 的 sleep() 必须用它
            # 算步数，硬编码 4.0 会和模拟器逐渐错开（2026-12-05 实测）。
            "step_ms": float(self._step_ms),
            "n_motor": len(self.motor_sim),
            "n_servo": len(self.servo_sim),
            "n_sensor": sensor_off,
        }
        ports_path = self.bus_dir / "ports.json"
        ports_path.write_text(json.dumps(mapping, ensure_ascii=False),
                              encoding="utf-8")
        self.proc = subprocess.Popen(
            [str(java), "-Dfile.encoding=UTF-8", "-cp", str(self.classpath),
             "biobuzz.JavaLauncher", self.java_class,
             str(self.bus_dir), str(ports_path)],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, encoding="utf-8", errors="replace")

    # ------------------------------------------------------------ 主循环
    def run(self, max_seconds: float = AUTO_SECONDS,
            wall_budget: float = 180.0,
            hold_ticks: int = 1,
            mode: str = "auto_only") -> dict:
        """跑一场。

        mode:
          · ``auto_only`` — 只跑 AUTO 30 s（默认）
          · ``full`` — AUTO 用 Java，换场清功率，TELEOP 交回内置 AI
        """
        from biobuzz_sim.match import rules
        from biobuzz_sim.match.actions import Action
        from biobuzz_sim.match.policies import ScriptedPolicy
        from biobuzz_sim.match.runner import MatchRunner

        if mode not in ("auto_only", "full"):
            raise ValueError(f"未知 mode={mode!r}，应为 auto_only|full")

        bus = SharedBus(self.bus_dir)
        bus.create()

        # 蓝方用内置策略；用户联盟 AUTO 阶段由 Java 接管（策略给空动作）
        self_alliance = self.alliance

        class _Null:
            def act(self, obs):
                keys = ("A", "B") if self_alliance == "red" else ("C", "D")
                return {k: Action() for k in keys}

        rng = np.random.default_rng(self.seed)
        policies = {"red": _Null(), "blue": ScriptedPolicy("blue", rng)}
        if self.alliance == "blue":
            policies = {"red": ScriptedPolicy("red", rng), "blue": _Null()}

        m = MatchRunner(seed=self.seed, visuals=False, policies=policies,
                        auto_only=(mode == "auto_only"),
                        auto_alliance=self.alliance)
        # 惯性底盘下：Null 策略的 _stop 若先跑，会把 Java 的加速每步打回 0。
        for key, rob in m.world.robots.items():
            if rob.alliance == self.alliance and key in m.executors:
                m.executors[key].external_drive = True
        # MatchRunner 的 controller 上再包一层：AUTO 期间在 inner 之后直接写麦轮。
        inner = m.world.controller
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._cmd_by_car = {}
        self._java_driving = True

        def _ctrl(dt: float) -> None:
            if inner is not None:
                inner(dt)
            if self._java_driving and m.clock.phase == "AUTO":
                self._apply_mecanum(w_ref[0])

        w_ref = [m.world]
        m.world.controller = _ctrl
        ts0 = float(m.world.model.opt.timestep)
        steps_per_tick0 = max(1, int(round(CTRL_DT / ts0)))
        self._write_state(bus, m.world, m)
        self._world_ref = m.world
        self.start_java(step_ms=ts0 * 1000.0 * steps_per_tick0 * max(1, int(hold_ticks)))
        prev_seq = -1
        t_start = time.perf_counter()
        ticks = 0
        auto_cap = min(float(max_seconds), float(rules.AUTO_S))

        try:
            w = m.world
            ts = float(w.model.opt.timestep)
            steps_per_tick = max(1, int(round(CTRL_DT / ts)))

            while m.clock.t < auto_cap and m.clock.phase == "AUTO":
                if not self.java_done:
                    # 严格握手：必须拿到新的一条 cmd 才步进（见 v0.5.3 确定性修复）
                    cmd = self._wait_cmd(bus, prev_seq, timeout=30.0)
                    if cmd is None:
                        self.java_done = True
                        self._vx = self._vy = self._wz = 0.0
                        self._cmd_by_car = {}
                    else:
                        prev_seq = cmd["seq"]
                        self._acked_seq = cmd["seq"]
                        if __import__("os").environ.get("FTC_TRACE_CMDS"):
                            self._cmd_log.append(
                                (self.tick, cmd["seq"],
                                 tuple(round(v, 4) for v in cmd["motors"])))
                        if cmd["finished"]:
                            self.java_done = True
                        self._apply_cmd(w, cmd)
                for _ in range(steps_per_tick * hold_ticks):
                    m.step(ts)
                ticks += hold_ticks
                self._record_trace(w)
                self._write_state(bus, w, m)
                if time.perf_counter() - t_start > wall_budget:
                    self.timed_out = True
                    if self.proc is not None and self.proc.poll() is None:
                        self.proc.kill()
                    break

            # —— AUTO 结束：停 Java 覆盖，让 JVM 看见 active=0 后正常收尾 ——
            self._java_driving = False
            self._vx = self._vy = self._wz = 0.0
            self._cmd_by_car = {}
            for key, rob in w.robots.items():
                if rob.alliance == self.alliance and key in m.executors:
                    m.executors[key].external_drive = False
            self._write_state(bus, w, m)   # phase 已非 AUTO → opmode_active=0
            # DualShoot 等会卡在 while(opModeIsActive)；必须先给它机会
            # 退出并打印 [OK]，不能立刻 kill（否则 stdout 空、returncode≠0）。
            self._await_java_exit(timeout=8.0)
            self._collect_java()

            auto = m.auto_result()
            match_result = None

            # 只有 AUTO 阶段自然走完才进 TELEOP；max_seconds 提前截断 / 墙钟超时不算
            reached_auto_end = (
                m.clock.phase != "AUTO"
                or m.clock.t >= rules.AUTO_S - 1e-9
            )
            if (mode == "full" and reached_auto_end
                    and not self.timed_out and not m.finished):
                # 用户联盟交回内置 AI；TRANSITION 由 MatchRunner 自己清功率
                m.policies[self.alliance] = ScriptedPolicy(self.alliance, rng)
                while not m.finished:
                    m.step(ts)
                    ticks += 1
                    if ticks % 50 == 0:
                        self._record_trace(w)
                    if time.perf_counter() - t_start > wall_budget:
                        self.timed_out = True
                        break
                match_result = m.result()

            if __import__("os").environ.get("FTC_TRACE_CMDS"):
                import json as _j
                from pathlib import Path as _P
                _log = _P("logs")
                _log.mkdir(parents=True, exist_ok=True)
                (_log / "_cmds.json").write_text(
                    _j.dumps(self._cmd_log), encoding="utf-8")

            return {"ticks": ticks, "trace": self.trace, "auto": auto,
                    "match": match_result, "mode": mode,
                    "timed_out": self.timed_out,
                    "sim_seconds": round(float(m.clock.t), 3)}
        finally:
            self._java_driving = False
            self._collect_java()
            try:
                bus.close()
            except Exception:            # noqa: BLE001
                pass
            try:
                m.world.close()
            except Exception:            # noqa: BLE001
                pass

    def _await_java_exit(self, timeout: float = 8.0) -> None:
        """等 Java 自己退出；超时再交给 _collect_java 强杀。"""
        if self.proc is None:
            return
        deadline = time.perf_counter() + timeout
        while self.proc.poll() is None and time.perf_counter() < deadline:
            time.sleep(0.05)

    def _collect_java(self) -> None:
        """收 Java 子进程的 stdout/stderr（只收一次）。"""
        if self.proc is None:
            return
        if getattr(self, "_java_collected", False):
            return
        try:
            if self.proc.poll() is None:
                self.proc.kill()
            out, err = self.proc.communicate(timeout=10)
            self.java_stdout = out or ""
            self.java_stderr = err or ""
        except subprocess.TimeoutExpired:
            self.proc.kill()
            out, err = self.proc.communicate()
            self.java_stdout = out or ""
            self.java_stderr = err or ""
        except Exception:                # noqa: BLE001
            pass
        self._java_collected = True

    def _wait_cmd(self, bus: SharedBus, prev_seq: int,
                  timeout: float = 10.0) -> Optional[dict]:
        """等 Java 写出新的一条 cmd。"""
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            if self.proc is not None and self.proc.poll() is not None:
                # 不要再 communicate()：它会把 stdout 读干，之后
                # run_java_auto 就拿不到程序输出、returncode 也会被覆盖成 1。
                # 只把它标记为「已结束」，输出留给上层统一收。
                self.java_exited = True
                return None
            try:
                cmd = bus.read_cmd()
            except (ValueError, struct.error, OSError):
                time.sleep(0.001)
                continue
            if cmd["seq"] != prev_seq:
                # 统一在这里记录「已消费」，不要依赖调用方各自赋值
                # （2026-12-04 踩坑：漏了一处 → acked 永远是 0 → Java 卡死）
                self._acked_seq = cmd["seq"]
                return cmd
            time.sleep(0.0005)
        return None

    def _record_trace(self, w) -> None:
        """每 0.1 s 记一次本方每台车的位置（双车时两条）。"""
        if self.tick % 25:
            return
        for key, rob in w.robots.items():
            if rob.alliance != self.alliance:
                continue
            p = w.data.xpos[rob.body]
            self.trace.append({"t": round(float(w.time), 3),
                               "key": key,
                               "x": round(float(p[0]), 4),
                               "y": round(float(p[1]), 4)})

    def _apply_cmd(self, w, cmd: dict) -> None:
        """把各车电机功率分别换算成 (vx, wz)。

        2026-12-05 前：把整表功率当成一台车，再广播给同联盟所有车。
        双车独立控制时必须按 `m_A*` / `m_B*` 分车。
        """
        if cmd.get("finished"):
            self._vx = self._vy = self._wz = 0.0
            self._cmd_by_car = {}
            self._last_motors = [0.0] * len(cmd["motors"])
            return
        self._last_motors = list(cmd["motors"])
        self._last_servos = list(cmd.get("servos") or [])
        by_car: Dict[str, Tuple[float, float, float]] = {}
        for car in self.drive_cars or cars_with_drive(self.motor_sim):
            wheels = drive_powers_for_car(self.motor_sim, self._last_motors, car)
            by_car[car] = wheels_to_body(wheels)
        self._cmd_by_car = by_car
        if by_car:
            first = next(iter(by_car.values()))
            self._vx, self._vy, self._wz = first
        else:
            self._vx, self._vy, self._wz = wheels_to_body(self._last_motors)
            self._cmd_by_car = {}

    def _apply_mecanum(self, w) -> None:
        """按车：四轮功率直写 velocity 执行器（真轮地驱动）+ 发射门控。"""
        dt = float(w.model.opt.timestep)
        for key, rob in w.robots.items():
            if rob.alliance != self.alliance:
                continue
            wheels = drive_powers_for_car(
                self.motor_sim, self._last_motors, key)
            if any(abs(p) > 1e-6 for p in wheels):
                w.apply_wheel_powers(rob, wheels, dt=dt)
            elif key in self._cmd_by_car:
                vx, vy, wz = self._cmd_by_car[key]
                w._apply_mecanum(rob, vx, vy, wz, dt=dt)
            elif not self._cmd_by_car and self.drive_cars == []:
                w._apply_mecanum(
                    rob, self._vx, self._vy, self._wz, dt=dt)
            else:
                w._apply_mecanum(rob, 0.0, 0.0, 0.0, dt=dt)
            self._apply_servos(w, key)
            self._maybe_intake_from_motor(w, key, rob)
            self._maybe_fire_from_motor(w, key, rob)

    def _apply_servos(self, w, key: str) -> None:
        """舵机状态只在 Java/Python 侧记录，不写进物理。"""
        self._servo_state = list(self._last_servos)

    def _maybe_intake_from_motor(self, w, key: str, rob) -> None:
        """intake 功率够大 → 与 AI 同一套车头口运动学吸球（官方 TeleOp 开吸即收）。"""
        ip = intake_power_for_car(self.motor_sim, self._last_motors, key)
        if ip < 0.30:
            return
        ex = self._execs.get(key)
        if ex is None:
            ex = self._make_executor(w, key)
            if ex is None:
                return
            self._execs[key] = ex
        try:
            ex.manual_intake = True
            ex._try_pickup()
        except Exception:  # noqa: BLE001
            pass

    def _maybe_fire_from_motor(self, w, key: str, rob) -> None:
        """发射电机功率够大 → 仅在站位/朝向合格时出手。

        2026-12-05 前：功率一够就 `_fire_one()`，半路/朝向歪也会出球 → 准度差。
        现与 AI 执行器同一套门禁（略放宽），不到位只空转电机、不出球。
        """
        if not rob.carried:
            return
        lp = launch_power_for_car(self.motor_sim, self._last_motors, key)
        if lp < 0.5:
            return
        ex = self._execs.get(key)
        if ex is None:
            ex = self._make_executor(w, key)
            if ex is None:
                return
            self._execs[key] = ex
        if w.time < ex.shot_gate.get(ex.alliance, 0.0):
            return
        if not self._java_shot_allowed(w, key, ex):
            return
        try:
            from biobuzz_sim.match.executor import FIRE_INTERVAL
            if ex._fire_one():
                ex.shot_gate[ex.alliance] = w.time + FIRE_INTERVAL
        except Exception:            # noqa: BLE001
            pass

    def _java_shot_allowed(self, w, key: str, ex) -> bool:
        """站位靠近任一本方站位，且朝向对准格口。"""
        from biobuzz_sim.match.executor import AIM_TOL_DEG, STANCE_TOL

        # Java 开环走位比 AI 跟踪粗，门禁再放宽（观赛开环难以锁 10°）
        stance_tol = STANCE_TOL + 0.55          # ≈0.85 m
        aim_tol = math.radians(AIM_TOL_DEG + 28.0)  # ≈37°

        pos = w.data.xpos[ex.robot.body]
        p2 = (float(pos[0]), float(pos[1]))
        try:
            up = w.up_cell_index(ex.alliance)
            cell = w._cell_world_centers(ex.alliance)[up]
            s0 = w._pick_stance(ex.alliance, cell, prefer_dx=-0.32)
            s1 = w._pick_stance(ex.alliance, cell, prefer_dx=+0.32)
            d0 = math.hypot(p2[0] - float(s0[0]), p2[1] - float(s0[1]))
            d1 = math.hypot(p2[0] - float(s1[0]), p2[1] - float(s1[1]))
            near = min(d0, d1) <= stance_tol
        except Exception:                # noqa: BLE001
            # 回退：距格口水平距离落在可打区间
            try:
                mouth = ex._mouth_world()
                dist_m = math.hypot(p2[0] - float(mouth[0]),
                                    p2[1] - float(mouth[1]))
                near = 0.55 <= dist_m <= 1.40
            except Exception:            # noqa: BLE001
                return False

        if not near:
            return False
        return abs(ex._aim_error()) <= aim_tol

    def _make_executor(self, w, key: str):
        from biobuzz_sim.match.executor import RobotExecutor
        try:
            # 用确定性偏置代替内置 hash()，保证 --seed 跨进程完全可复现
            offset = sum(ord(c) for c in key)
            rng = np.random.default_rng(self.seed + offset)
            return RobotExecutor(w, key, rng, self._shot_gate)
        except Exception:            # noqa: BLE001
            return None

    def _encoder_count(self, w, sim: str) -> float:
        cache = getattr(self, "_enc_qadr", None)
        if cache is None or getattr(self, "_enc_model", None) is not w.model:
            cache = {}
            self._enc_qadr = cache
            self._enc_model = w.model
        qadr = cache.get(sim)
        if qadr is None:
            import mujoco
            aid = mujoco.mj_name2id(w.model, mujoco.mjtObj.mjOBJ_ACTUATOR, sim)
            if aid < 0:
                qadr = -1
            else:
                joint = int(w.model.actuator_trnid[aid, 0])
                qadr = int(w.model.jnt_qposadr[joint]) if joint >= 0 else -1
            cache[sim] = qadr
        if qadr < 0:
            return 0.0
        angle = float(w.data.qpos[qadr])
        return angle / (2 * math.pi) * 28.0

    def _write_state(self, bus: SharedBus, w, m) -> None:
        counts = [self._encoder_count(w, sim) for sim in self.motor_sim]
        from biobuzz_sim.javaauto.sensors import SensorReader
        if not hasattr(self, "_sens"):
            self._sens = SensorReader(w, self.alliance, self._sensor_kind_map())
        sensors = self._sens.read(self.sensor_sim)
        self.tick += 1
        bus.write_state(tick=self.tick,
                        sim_time=float(w.time),
                        elapsed=float(m.clock.t),
                        active=m.clock.phase == "AUTO",
                        motor_counts=counts, sensors=sensors,
                        acked_seq=self._acked_seq)
