"""共享内存 state.bin 布局：Python 与 Java 必须对齐。

2026-12-05：Java SharedBus.ackedSeq 曾误读「电机数组之后」，
读到编码器位型变成大正数 → waitNextTick 立刻放行 → 程序瞬间跑飞。
"""
from __future__ import annotations

import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from biobuzz_sim.javaauto.bus import (  # noqa: E402
    MAGIC, STATE_ACK_OFFSET, STATE_HEADER, STATE_MOTORS_OFFSET, SharedBus,
)


def test_state_header_size_and_ack_offset():
    assert STATE_HEADER.size == 40
    assert STATE_ACK_OFFSET == 36
    assert STATE_MOTORS_OFFSET == STATE_HEADER.size


def test_write_state_puts_acked_at_offset_36(tmp_path):
    bus = SharedBus(tmp_path)
    bus.create()
    bus.write_state(tick=7, sim_time=1.5, elapsed=1.5, active=True,
                    motor_counts=[0.1, 0.2, 0.3], sensors=[9.0],
                    acked_seq=42)
    data = Path(tmp_path / "state.bin").read_bytes()
    magic, tick, sim, elapsed, active, n_mot, acked = STATE_HEADER.unpack_from(
        data, 0)
    assert magic == MAGIC
    assert tick == 7
    assert acked == 42
    assert n_mot == 3
    # 电机从 40 起
    m0, m1, m2 = struct.unpack_from("<3d", data, STATE_MOTORS_OFFSET)
    assert m0 == 0.1 and m1 == 0.2 and m2 == 0.3


def test_java_sharedbus_source_uses_fixed_ack_offset():
    """锁死 Java 源码：acked 必须读固定偏移，不能再写成 36+8*n。"""
    src = (ROOT / "java_shim" / "src" / "com" / "qualcomm" / "robotcore"
           / "util" / "SharedBus.java").read_text(encoding="utf-8")
    assert "ACKED_SEQ_OFFSET" in src
    assert "STATE_HEADER_SIZE" in src
    assert "36 + 8 * stateMotorCount()" not in src
    assert "getInt(ACKED_SEQ_OFFSET)" in src
