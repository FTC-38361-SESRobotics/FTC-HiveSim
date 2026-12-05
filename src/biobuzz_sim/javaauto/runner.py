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
        self.java_done = False
        self.timed_out = False
        self._last_motors = []
        self._last_servos = []
        self._acked_seq = -1
        self._cmd_log = []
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

    def attach(self, w, m) -> None:
        """让外部主循环接管（可视化运行器用它）。

        与 run() 的区别：这里不自己步进，只把 Java 的功率准备好，
        由调用方在 `_driving=True` 时每步调用 `_apply_mecanum`。
        """
        self._vx = self._wz = 0.0
        self._driving = False
        inner = w.controller

        def _ctrl(dt: float) -> None:
            if inner is not None:
                inner(dt)
            if self._driving:
                self._apply_mecanum(w)

        w.controller = _ctrl

    def kill(self) -> None:
        """结束 Java 子进程。"""
        if self.proc is not None and self.proc.poll() is None:
            try:
                self.proc.kill()
            except Exception:       # noqa: BLE001
                pass

    # ------------------------------------------------------------ 子进程
    def start_java(self) -> None:
        # 真实物理步长（240 Hz = 4.1667 ms）
        w0 = getattr(self, '_world_ref', None)
        self._step_ms = (float(w0.model.opt.timestep) * 1000.0
                         if w0 is not None else 4.0)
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
            # 真实物理步长（240 Hz = 4.1667 ms）。Java 的 sleep() 必须用它
            # 算步数，硬编码 4.0 会和模拟器逐渐错开（2026-12-05 实测）。
            "step_ms": float(self._step_ms),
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
    def run(self, max_seconds: float = AUTO_SECONDS,
            wall_budget: float = 180.0,
            hold_ticks: int = 1) -> dict:
        from biobuzz_sim.match.runner import MatchRunner

        bus = SharedBus(self.bus_dir)
        bus.create()
        # 必须先写初始 state 再启动 Java：否则 Java 启动时读不到 MAGIC，
        # ackedSeq() 返回 -1，第一条 commit 会一直等到超时
        # （2026-12-04 实测：程序卡死不打印任何东西）。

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
        m.auto_alliance = self.alliance
        m_holder = [m]
        m.world.controller = _ctrl
        # 必须先写一帧 state：否则 Java 读到的 opmode_active=0，
        # sleep() 的 while 条件立刻失败，车只动一下就停
        # （2026-12-04 实测：轨迹前 0.3 s 冲出去然后定格）。
        self._write_state(bus, m.world, m)
        self._world_ref = m.world
        self.start_java()
        prev_seq = -1
        t_start = time.perf_counter()
        ticks = 0
        try:
            w = m.world
            ts = float(w.model.opt.timestep)
            steps_per_tick = max(1, int(round(CTRL_DT / ts)))

            while m.clock.t < max_seconds and m.clock.phase == "AUTO":
                if not self.java_done:
                    # 严格握手：必须拿到**新的一条** cmd 才步进。
                    # 绝对不能在没有新指令时自行推进 —— 那会让 Java 与
                    # Python 的步数失去一一对应，同一程序跑出不同轨迹
                    # （2026-12-05 实测：最终位置在 -1.43~-1.25 之间漂）。
                    cmd = self._wait_cmd(bus, prev_seq, timeout=30.0)
                    if cmd is None:
                        # 程序结束/崩溃/超时 —— 之后的 30 s 里功率保持 0
                        self.java_done = True
                        self._vx = self._wz = 0.0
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
                # 一份电机指令连跑 hold_ticks 个控制周期。
                # 默认 1 = 逐拍同步（**确定性优先**）。
                # 设 >1 会快很多（5 → 95 s 降到 31 s），但机器负载高时
                # 时序抖动会让同一程序跑出不同结果 —— 只适合「只是想看」的场合。
                for _ in range(steps_per_tick * hold_ticks):
                    m.step(ts)
                ticks += hold_ticks
                self._record_trace(w)
                self._write_state(bus, w, m)
                if time.perf_counter() - t_start > wall_budget:
                    # 硬超时：程序的 sleep 走模拟时钟，如果它陷入
                    # 「不调 sleep 的死循环」，模拟时间就不会推进，
                    # 这里按墙钟兜底并强杀子进程。
                    self.timed_out = True
                    if self.proc is not None and self.proc.poll() is None:
                        self.proc.kill()
                    break
        finally:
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
        # AUTO 计分：复用本场 MatchRunner 的 auto_result（LEAVE / PARK / TIP）
        auto = None
        try:
            auto = m_holder[0].auto_result() if m_holder[0] else None
        except Exception as exc:                 # noqa: BLE001
            auto = {"ok": False, "error": str(exc)}
        if __import__("os").environ.get("FTC_TRACE_CMDS"):
            import json as _j, pathlib as _p
            _p.Path("logs/_cmds.json").write_text(
                _j.dumps(self._cmd_log), encoding="utf-8")
        return {"ticks": ticks, "trace": self.trace, "auto": auto,
                "timed_out": self.timed_out,
                "sim_seconds": round(float(m_holder[0].clock.t), 3)
                if m_holder[0] else 0.0}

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
        if cmd.get("finished"):
            self._vx = self._wz = 0.0
            self._last_motors = [0.0] * len(cmd["motors"])
            return
        self._last_motors = list(cmd["motors"])
        self._last_servos = list(cmd.get("servos") or [])
        self._vx, self._wz = wheels_to_vx_wz(cmd["motors"])

    def _apply_mecanum(self, w) -> None:
        """在 world.controller 回调里执行：驱动本方机器人 + 处理发射电机。

        真实 FTC 里射门就是「发射电机转起来 → 球被甩出去」。
        模拟器的弹道逻辑在 RobotExecutor._fire_one() 里（含真实弹道数学），
        所以这里把「发射电机功率够大」翻译成一次 _fire_one()。
        """
        for key, rob in w.robots.items():
            if rob.alliance != self.alliance:
                continue
            w._apply_mecanum(rob, self._vx, 0.0, self._wz)
            self._apply_servos(w, key)
            self._maybe_fire_from_motor(w, key, rob)

    def _apply_servos(self, w, key: str) -> None:
        """舵机状态只在 Java/Python 侧记录，不写进物理。

        2026-12-04 实测：给舵机加可动关节 + 直接写 qpos 会让 MuJoCo 报
        「Nan/Inf or huge value in QACC」并毁掉整车物理；改成渐进移动也一样。
        简化底盘是验证过最稳的组合，不该为视觉件引入新动力学。
        舵机位置由 Java 侧 `Servo.getPosition()` 读回，语义完整，只是不影响物理。
        """
        self._servo_state = list(self._last_servos)

    def _motor_index(self) -> dict:
        """sim 端口名 → 它在 cmd.motors 里的下标（与 Java 侧同一排序）。"""
        return {sim: i for i, sim in enumerate(self.motor_sim)}

    def _launch_power(self) -> float:
        """取发射电机的最大功率（0..1）。"""
        best = 0.0
        for sim, idx in self._motor_index().items():
            if "launch" in sim and idx < len(self._last_motors):
                best = max(best, abs(self._last_motors[idx]))
        return best

    def _maybe_fire_from_motor(self, w, key: str, rob) -> None:
        """发射电机功率够大 → 触发一次真实弹道发射。"""
        if not rob.carried:
            return
        lp = self._launch_power()
        if lp < 0.5:
            return
        ex = getattr(self, "_exec", None)
        if ex is None:
            ex = self._make_executor(w, key)
            if ex is None:
                return
            self._exec = ex
        if w.time < ex.shot_gate.get(ex.alliance, 0.0):
            return
        try:
            if ex._fire_one():
                ex.shot_gate[ex.alliance] = w.time + 0.62
                ex.shots += 1
        except Exception:            # noqa: BLE001
            pass

    def _make_executor(self, w, key: str):
        from biobuzz_sim.match.executor import RobotExecutor
        try:
            return RobotExecutor(w, key, np.random.default_rng(self.seed),
                                 {"red": 0.0, "blue": 0.0})
        except Exception:            # noqa: BLE001
            return None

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
        from biobuzz_sim.javaauto.sensors import SensorReader
        if not hasattr(self, "_sens"):
            kinds = {sim: kind for sim, kind in
                     zip(self.sensor_sim,
                         (self.cfg.get("sensors") or {}).values())}
            # 更可靠：用配置里的 kind，按 sim 名对齐
            kinds = {}
            for name, spec in (self.cfg.get("sensors") or {}).items():
                kinds[spec["sim"]] = spec.get("kind", "")
            self._sens = SensorReader(w, self.alliance, kinds)
        sensors = self._sens.read(self.sensor_sim)
        self.tick += 1
        bus.write_state(tick=self.tick,
                        sim_time=float(w.time),
                        elapsed=float(m.clock.t),
                        active=m.clock.phase == "AUTO",
                        motor_counts=counts, sensors=sensors,
                        acked_seq=self._acked_seq)
