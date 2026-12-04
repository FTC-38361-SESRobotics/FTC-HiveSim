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
from typing import Dict, List, Optional, Tuple

import numpy as np

from biobuzz_sim.javaauto.bus import (CMD_HEADER, MAGIC, STATE_HEADER,
                                      FLAG_FINISHED, SharedBus)

CTRL_DT = 0.004          # 4 ms 控制周期（与真实 FTC 一致）
AUTO_SECONDS = 30.0

# 底盘几何（与 physics/robot_model.py 一致）
WHEEL_R = 0.048
DRIVE_RPM = 435.0
WHEEL_SPEED = DRIVE_RPM * 2 * math.pi / 60.0 * WHEEL_R     # m/s
HALF_TRACK = 0.2336
MAX_WZ = 2.5


def wheels_to_vx_wz(motors: List[float]) -> Tuple[float, float]:
    """四轮功率 → (vx, wz)。

    模拟器里轮子编号 (1,1)(1,-1)(-1,1)(-1,-1)，即
    0/2 = +x 侧（右），1/3 = -x 侧（左）。真实差速底盘也是这样成对的。

    差速运动学：
        vx = (left + right) / 2 * 轮速
        wz = (right - left) / 2 * 轮速 / 半轮距

    **注意不要乘 abs(lin)**：那会让「左右各半、原地转」时的 wz 变成 0
    （2026-12-04 实测踩到）。原地转必须能转。
    """
    if len(motors) < 4:
        return 0.0, 0.0
    right = 0.5 * (motors[0] + motors[2])
    left = 0.5 * (motors[1] + motors[3])
    lin = 0.5 * (left + right)
    vx = max(-WHEEL_SPEED, min(WHEEL_SPEED, lin * WHEEL_SPEED))
    wz = (right - left) * WHEEL_SPEED / (2.0 * HALF_TRACK)
    wz = max(-MAX_WZ, min(MAX_WZ, wz))
    return vx, wz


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
        self.java_stdout = ""
        self.java_stderr = ""

        motors, servos, sensors = self._port_order()
        self.motors, self.servos, self.sensors = motors, servos, sensors
        self.motor_sim = [sim for sim, _n in motors]
        self.servo_sim = [sim for sim, _n in servos]
        self.sensor_sim = [sim for sim, _n in sensors]

    def _port_order(self):
        motors = sorted((v["sim"], k) for k, v in
                        (self.cfg.get("motors") or {}).items())
        servos = sorted((v["sim"], k) for k, v in
                        (self.cfg.get("servos") or {}).items())
        sensors = sorted((v["sim"], k) for k, v in
                         (self.cfg.get("sensors") or {}).items())
        return motors, servos, sensors

    # ------------------------------------------------------------ 子进程
    def start_java(self) -> None:
        from biobuzz_sim.javaauto.env import find_jdk
        jdk = find_jdk()
        java = jdk / "bin" / "java.exe"

        name_to_sim = {n: v["sim"] for n, v in
                       (self.cfg.get("motors") or {}).items()}
        servo_name_to_sim = {n: v["sim"] for n, v in
                             (self.cfg.get("servos") or {}).items()}
        sensor_name_to_sim = {n: v["sim"] for n, v in
                              (self.cfg.get("sensors") or {}).items()}
        mapping = {
            "name_to_sim": name_to_sim,
            "servo_name_to_sim": servo_name_to_sim,
            "sensor_name_to_sim": sensor_name_to_sim,
            "motor_index": {sim: i for i, sim in enumerate(self.motor_sim)},
            "servo_index": {sim: i for i, sim in enumerate(self.servo_sim)},
            "sensor_index": {sim: i for i, sim in enumerate(self.sensor_sim)},
            "n_motor": len(self.motor_sim),
            "n_servo": len(self.servo_sim),
            "n_sensor": len(self.sensor_sim),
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
    def run(self, max_seconds: float = AUTO_SECONDS) -> dict:
        from biobuzz_sim.match.runner import MatchRunner

        bus = SharedBus(self.bus_dir)
        bus.create()
        self.start_java()

        # 蓝方用内置策略（规则策略）；红方由 Java 接管，策略给空动作
        from biobuzz_sim.match.actions import Action
        from biobuzz_sim.match.policies import ScriptedPolicy

        class _Null:
            def act(self, obs):
                return {k: Action() for k in ("A", "B")}

        rng = np.random.default_rng(self.seed)
        policies = {"red": _Null(), "blue": ScriptedPolicy("blue", rng)}
        if self.alliance == "blue":
            policies = {"red": ScriptedPolicy("red", rng), "blue": _Null()}

        m = MatchRunner(seed=self.seed, visuals=False, policies=policies)
        # 关键：MatchRunner 会把自己的 controller 挂到 world 上；
        # 我们必须再包一层，在它之后用 Java 的功率覆盖底盘驱动，
        # 否则内置 AI 每步都会把功率改回去（2026-12-04 实测：车纹丝不动）。
        inner = w_controller = m.world.controller
        self._vx = 0.0
        self._wz = 0.0

        def _ctrl(dt: float) -> None:
            if inner is not None:
                inner(dt)
            self._apply_mecanum(w_ref[0])
        w_ref = [m.world]
        m.world.controller = _ctrl
        # 必须先写一帧 state：否则 Java 读到的 opmode_active=0，
        # sleep() 的 while 条件立刻失败，车只动一下就停
        # （2026-12-04 实测：轨迹前 0.3 s 冲出去然后定格）。
        self._write_state(bus, m.world, m)
        prev_seq = -1
        t_start = time.perf_counter()
        ticks = 0
        try:
            w = m.world
            ts = float(w.model.opt.timestep)
            steps_per_tick = max(1, int(round(CTRL_DT / ts)))

            while m.clock.t < max_seconds and m.clock.phase == "AUTO":
                cmd = self._wait_cmd(bus, prev_seq)
                if cmd is None:
                    break
                prev_seq = cmd["seq"]
                if cmd["finished"]:
                    break
                self._apply_cmd(w, cmd)
                for _ in range(steps_per_tick):
                    m.step(ts)
                ticks += 1
                self._record_trace(w)
                self._write_state(bus, w, m)
                if time.perf_counter() - t_start > 120.0:
                    break       # 安全阀：模拟不该比真实慢太多
        finally:
            try:
                m.close()
            except Exception:      # noqa: BLE001
                pass
            if self.proc is not None:
                try:
                    out, err = self.proc.communicate(timeout=10)
                    self.java_stdout = out or ""
                    self.java_stderr = err or ""
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    out, err = self.proc.communicate()
                    self.java_stdout = out or ""
                    self.java_stderr = err or ""
            m = None
        return {"ticks": ticks, "trace": self.trace}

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
                return cmd
            time.sleep(0.0005)
        return None

    def _record_trace(self, w) -> None:
        """每 0.1 s 记一次红方机器人的位置，用来验证程序确实驱动了车。"""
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
            break

    def _apply_cmd(self, w, cmd: dict) -> None:
        """把电机功率换算成 (vx, wz)，暂存起来等 controller 每步施加。"""
        self._vx, self._wz = wheels_to_vx_wz(cmd["motors"])

    def _apply_mecanum(self, w) -> None:
        """在 world.controller 回调里执行：真正驱动本方机器人。"""
        for key, rob in w.robots.items():
            if rob.alliance != self.alliance:
                continue
            w._apply_mecanum(rob, self._vx, 0.0, self._wz)

    def _write_state(self, bus: SharedBus, w, m) -> None:
        robot = None
        for key, rob in w.robots.items():
            if rob.alliance == self.alliance:
                robot = rob
                break
        counts = []
        for i in range(len(self.motor_sim)):
            if i < len(robot.actuators):
                ai = robot.actuators[i]
                joint = int(w.model.actuator_trnid[ai, 0])
                if joint >= 0:
                    qadr = int(w.model.jnt_qposadr[joint])
                    angle = float(w.data.qpos[qadr])
                else:
                    angle = 0.0
            else:
                angle = 0.0
            # FTC 的 getCurrentPosition() 返回「刻度」：一圈 = 28 刻度
            # （goBILDA 5203 常用 28 线），这里按弧度换算。
            counts.append(angle / (2 * math.pi) * 28.0)
        sensors = [0.0] * len(self.sensor_sim)
        self.tick += 1
        bus.write_state(tick=self.tick,
                        sim_time=float(w.time),
                        elapsed=float(m.clock.t),
                        active=m.clock.phase == "AUTO",
                        motor_counts=counts, sensors=sensors)
