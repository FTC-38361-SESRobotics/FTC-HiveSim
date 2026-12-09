"""最小 WebSocket（RFC6455）编解码 —— 仅文本帧，stdlib。"""
from __future__ import annotations

import base64
import hashlib
import os
import struct
from typing import Optional, Tuple

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def accept_key(sec_key: str) -> str:
    dig = hashlib.sha1((sec_key + GUID).encode("utf-8")).digest()
    return base64.b64encode(dig).decode("ascii")


def handshake_response(sec_key: str) -> bytes:
    ack = accept_key(sec_key)
    return (
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Accept: {ack}\r\n"
        "\r\n"
    ).encode("ascii")


async def read_frame(reader) -> Optional[Tuple[int, bytes]]:
    """读一帧；返回 (opcode, payload) 或 None（关闭/错误）。"""
    hdr = await reader.readexactly(2)
    b0, b1 = hdr[0], hdr[1]
    opcode = b0 & 0x0F
    masked = (b1 & 0x80) != 0
    length = b1 & 0x7F
    if length == 126:
        ext = await reader.readexactly(2)
        length = struct.unpack("!H", ext)[0]
    elif length == 127:
        ext = await reader.readexactly(8)
        length = struct.unpack("!Q", ext)[0]
    mask = await reader.readexactly(4) if masked else b""
    data = await reader.readexactly(length) if length else b""
    if masked:
        data = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
    if opcode == 0x8:  # close
        return None
    if opcode == 0x9:  # ping → caller may pong
        return (0x9, data)
    if opcode == 0xA:  # pong
        return (0xA, data)
    return (opcode, data)


def encode_frame(payload: bytes, opcode: int = 0x1) -> bytes:
    """服务端→客户端：不掩码。"""
    fin_op = 0x80 | (opcode & 0x0F)
    n = len(payload)
    if n < 126:
        header = bytes([fin_op, n])
    elif n < 65536:
        header = bytes([fin_op, 126]) + struct.pack("!H", n)
    else:
        header = bytes([fin_op, 127]) + struct.pack("!Q", n)
    return header + payload


def encode_text(text: str) -> bytes:
    return encode_frame(text.encode("utf-8"), 0x1)


def encode_pong(data: bytes = b"") -> bytes:
    return encode_frame(data, 0xA)
