"""Java 程序 ↔ Python 模拟器的共享内存协议。

    +----------------+       共享文件（mmap）        +----------------+
    |  Java 子进程    | <---------------------------> |  Python 模拟器  |
    |  (用户的 OpMode)|   cmd.bin / state.bin / tick |  (MuJoCo)      |
    +----------------+                                 +----------------+

为什么不用 socket：AUTO 30 s 按 4 ms 一步算要同步 7500 次，
本地回环 socket 每次 ~0.1 ms，累计仍可接受；但**文件 mmap 更简单**，
没有端口占用、没有防火墙问题、崩溃后还能留现场。

## 文件布局（全部小端）

`cmd.bin`（Java 写 → Python 读），每步一条固定长度记录：

| 偏移 | 类型 | 含义 |
|---|---|---|
| 0  | i32 | magic，固定 0x46544331（"FTC1"） |
| 4  | i32 | seq，逐步递增 |
| 8  | i32 | n_motor，随后 n_motor 个 f64 功率（-1..1） |
| …  | f64 | 每个电机功率 |
| …  | i32 | n_servo |
| …  | f64 | 每个舵机位置（0..1） |
| …  | i32 | flags（bit0: 程序已结束） |

`state.bin`（Python 写 → Java 读）：

| 偏移 | 类型 | 含义 |
|---|---|---|
| 0  | i32 | magic |
| 4  | i32 | tick，与写入时刻对应 |
| 8  | f64 | sim_time（秒，**程序里的时间必须用它**） |
| 16 | f64 | elapsed（AUTO 阶段已过秒数） |
| 24 | f64 | opmode_active（0/1） |
| 32 | i32 | n_motor_state |
| 36 | i32 | acked_seq（最近已消费的 cmd seq） |
| 40 | f64 | 每个电机的编码器计数（n_motor_state 个） |
| …  | i32 | n_sensor |
| …  | f64 | 每个传感器的值（n_sensor 个） |

`tick`：Python 每步完写自己 +1；Java 等它变化。这样两边严格交替，
不会出现 Java 跑飞或 Python 空转。

## 时钟

**关键约束**：`sleep(ms)` 和 `ElapsedTime` 必须用 `state.sim_time`，
不能用 `System.currentTimeMillis()`。否则 AUTO 30 秒会随机器负载漂移
（模拟器一步 4 ms 但墙钟可能要 20 ms，程序会以为只跑了 1/5 的时间）。
"""
from __future__ import annotations

import mmap as mmap_module
import struct
from pathlib import Path
from typing import Sequence

MAGIC = 0x46544331          # "FTC1"
FLAG_FINISHED = 1

# ---------------------------------------------------------------- 记录布局
CMD_HEADER = struct.Struct("<iii")       # magic, seq, n_motor
STATE_HEADER = struct.Struct("<iidddii")  # magic, tick, sim_time, elapsed,
#                                           opmode_active, n_motor_state,
#                                           acked_seq  → size 40；acked 在偏移 36
STATE_ACK_OFFSET = 36         # acked_seq 固定在头里，不在电机数组之后
STATE_MOTORS_OFFSET = 40      # = STATE_HEADER.size；与 Java SharedBus 对齐


class SharedBus:
    """两个固定大小的共享文件：`cmd.bin`（Java→Python）与 `state.bin`（反向）。

    大小固定 64 KiB，够 4 车 × (7 电机 + 4 舵机 + 8 传感器) 还有余量。
    两边都用 `mmap` 直接读写，不需要 socket / 端口。

    一致性：Python 是**唯一写入者**，Java 只读 state、只写 cmd，
    各自单写单读，配合 seq/tick 递增即可判断"有没有更新"，无需加锁。
    """

    SIZE = 64 * 1024

    def __init__(self, directory: Path):
        d = Path(directory)
        self.dir = d
        self.cmd_path = d / "cmd.bin"
        self.state_path = d / "state.bin"
        self._state_map = None
        self._state_file = None
        self._cmd_map = None
        self._cmd_file = None

    def __enter__(self) -> "SharedBus":
        return self

    def __exit__(self, *args) -> None:
        self.close()

    def close(self) -> None:
        """关闭 mmap 与底层文件句柄（Windows 上未关 mmap 会锁住临时目录导致无法删除）。"""
        for attr in ("_state_map", "_state_file", "_cmd_map", "_cmd_file"):
            obj = getattr(self, attr, None)
            if obj is not None:
                try:
                    obj.close()
                except Exception:  # noqa: BLE001
                    pass
                setattr(self, attr, None)

    # ------------------------------------------------------------ Python 侧
    def create(self) -> None:
        self.close()
        self.dir.mkdir(parents=True, exist_ok=True)
        for p in (self.cmd_path, self.state_path):
            with open(p, "wb") as f:
                f.write(b"\0" * self.SIZE)

    def write_state(self, tick: int, sim_time: float, elapsed: float,
                    active: bool, motor_counts: Sequence[float],
                    sensors: Sequence[float], acked_seq: int = -1) -> None:
        """写一帧状态。

        `acked_seq` = 「刚刚消费掉的那条 cmd 的 seq」。Java 用**它**判断
        自己那一步有没有被模拟器采纳 —— 只靠 tick 会漏步：
        Java 写完 cmd 才去读 t0，如果模拟器在这之前就推进了 tick，
        Java 会把"更早的一次推进"当成自己的确认，于是时间线错位
        （2026-12-04 实测：同一程序三次跑出两种轨迹）。

        写入顺序：先写载荷（sim_time/elapsed/active/n_motor/motors/sensors），
        最后再发布 acked_seq 与 tick，避免 Java 在半写状态被提前唤醒或读到撕裂数据。
        """
        n_m = len(motor_counts)
        n_s = len(sensors)
        total = STATE_HEADER.size + 8 * n_m + 4 + 8 * n_s
        if total > self.SIZE:
            raise ValueError(f"state 载荷超限：{total} > {self.SIZE}")
        buf = bytearray(total)
        STATE_HEADER.pack_into(buf, 0, MAGIC, tick, sim_time, elapsed,
                               1.0 if active else 0.0, n_m, int(acked_seq))
        off = STATE_HEADER.size
        if n_m:
            struct.pack_into(f"<{n_m}d", buf, off, *(float(v) for v in motor_counts))
            off += 8 * n_m
        struct.pack_into("<i", buf, off, n_s)
        off += 4
        if n_s:
            struct.pack_into(f"<{n_s}d", buf, off, *(float(v) for v in sensors))
        # 用 mmap 写：Java 侧是 MappedByteBuffer，普通 write() 不会让它的
        # 映射页可见（2026-12-04 实测：Java 永远等不到 tick 变化而卡死）。
        # 两端都走 mmap 才能共享同一块页。
        if self._state_map is None:
            self._state_file = open(self.state_path, "r+b")
            self._state_map = mmap_module.mmap(
                self._state_file.fileno(), self.SIZE)
        mv = self._state_map
        # 先写 [8:36] 元数据与 [40:total] 载荷，不碰 [0:8](magic,tick) 和 [36:40](acked_seq)
        mv[8:36] = buf[8:36]
        mv[STATE_MOTORS_OFFSET:total] = buf[STATE_MOTORS_OFFSET:total]
        # 最后原子级发布 acked_seq 与 (MAGIC, tick)，绝不把 tick 临时清零
        struct.pack_into("<i", mv, STATE_ACK_OFFSET, int(acked_seq))
        struct.pack_into("<ii", mv, 0, MAGIC, int(tick))

    def read_cmd(self) -> dict:
        # 同样用 mmap 读：Java 也是 mmap 写的，普通 read() 会读到
        # 文件系统的缓存副本，可能与映射页不一致。
        if self._cmd_map is None:
            self._cmd_file = open(self.cmd_path, "rb")
            self._cmd_map = mmap_module.mmap(
                self._cmd_file.fileno(), 0, access=mmap_module.ACCESS_READ)
        mv = self._cmd_map
        magic, seq, n_motor = CMD_HEADER.unpack_from(mv, 0)
        if magic != MAGIC:
            raise ValueError(f"cmd magic 不匹配：{magic:#x}")
        max_elems = (self.SIZE - CMD_HEADER.size - 8) // 8
        if n_motor < 0 or n_motor > max_elems:
            raise ValueError(f"cmd n_motor 越界：{n_motor}")
        off = CMD_HEADER.size
        motors = (list(struct.unpack_from(f"<{n_motor}d", mv, off))
                  if n_motor else [])
        off += 8 * n_motor
        (n_servo,) = struct.unpack_from("<i", mv, off)
        off += 4
        if n_servo < 0 or off + 8 * n_servo + 4 > self.SIZE:
            raise ValueError(f"cmd n_servo 越界：{n_servo}")
        servos = (list(struct.unpack_from(f"<{n_servo}d", mv, off))
                  if n_servo else [])
        off += 8 * n_servo
        (flags,) = struct.unpack_from("<i", mv, off)
        return {"seq": seq, "motors": motors, "servos": servos,
                "finished": bool(flags & FLAG_FINISHED)}
