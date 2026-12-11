"""BIOBUZZ 运维控制台：现代网页 + 中间 MuJoCo Renderer 视口。

    python run_ops.py
"""
from __future__ import annotations

import asyncio
import json
import mimetypes
import traceback
from pathlib import Path
from typing import Optional, Set
from urllib.parse import unquote, urlparse

from biobuzz_sim.gui.camera import PRESET_LABELS, PRESET_ORDER
from biobuzz_sim.ops import wsutil
from biobuzz_sim.ops.session import MatchSession

STATIC_DIR = Path(__file__).resolve().parent / "static"
STATIC_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".ico": "image/x-icon",
}


class OpsServer:
    def __init__(self, host: str = "127.0.0.1", port: int = 8765,
                 seed: int = 0):
        self.host = host
        self.port = int(port)
        self.session = MatchSession(seed=seed, prefer_gl_present=False)
        self.clients: Set[asyncio.StreamWriter] = set()
        self.mjpeg: Set[asyncio.StreamWriter] = set()
        self._broadcast_lock = asyncio.Lock()
        self._jpeg = b""

    async def handle(self, reader: asyncio.StreamReader,
                     writer: asyncio.StreamWriter) -> None:
        try:
            raw = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"),
                                         timeout=10.0)
        except Exception:  # noqa: BLE001
            writer.close()
            return
        try:
            head = raw.decode("iso-8859-1")
        except Exception:  # noqa: BLE001
            writer.close()
            return
        lines = head.split("\r\n")
        if not lines or " " not in lines[0]:
            writer.close()
            return
        method, path, *_ = lines[0].split(" ")
        headers = {}
        for ln in lines[1:]:
            if ":" in ln:
                k, v = ln.split(":", 1)
                headers[k.strip().lower()] = v.strip()

        if (headers.get("upgrade", "").lower() == "websocket"
                and path.split("?", 1)[0] in ("/ws", "/ws/")):
            await self._ws(reader, writer, headers)
            return

        await self._http(writer, method, path)

    async def _http(self, writer: asyncio.StreamWriter,
                    method: str, path: str) -> None:
        path = unquote(urlparse(path).path or "/")
        if path in ("/stream", "/stream.mjpg"):
            await self._mjpeg(writer)
            return
        if path in ("/frame.jpg", "/frame.jpeg"):
            jpeg = self._jpeg or self.session.render_jpeg()
            if jpeg:
                self._jpeg = jpeg
            await self._send(writer, 200, jpeg or b"", "image/jpeg")
            return
        if path == "/":
            path = "/ops.html"
        # security: only static
        rel = path.lstrip("/").replace("\\", "/")
        if ".." in rel.split("/"):
            await self._send(writer, 403, b"forbidden", "text/plain")
            return
        fp = (STATIC_DIR / rel).resolve()
        if not str(fp).startswith(str(STATIC_DIR.resolve())):
            await self._send(writer, 403, b"forbidden", "text/plain")
            return
        if not fp.is_file():
            await self._send(writer, 404, b"not found", "text/plain")
            return
        data = fp.read_bytes()
        ctype = STATIC_TYPES.get(fp.suffix.lower()) or (
            mimetypes.guess_type(str(fp))[0] or "application/octet-stream")
        await self._send(writer, 200, data, ctype)

    async def _send(self, writer: asyncio.StreamWriter, code: int,
                    body: bytes, ctype: str) -> None:
        reason = {200: "OK", 403: "Forbidden", 404: "Not Found"}.get(
            code, "OK")
        hdr = (
            f"HTTP/1.1 {code} {reason}\r\n"
            f"Content-Type: {ctype}\r\n"
            f"Content-Length: {len(body)}\r\n"
            "Cache-Control: no-cache\r\n"
            "Connection: close\r\n"
            "\r\n"
        ).encode("ascii")
        try:
            writer.write(hdr + body)
            await writer.drain()
        except Exception:  # noqa: BLE001
            pass
        try:
            writer.close()
            await writer.wait_closed()
        except Exception:  # noqa: BLE001
            pass

    async def _ws(self, reader: asyncio.StreamReader,
                  writer: asyncio.StreamWriter, headers: dict) -> None:
        key = headers.get("sec-websocket-key")
        if not key:
            writer.close()
            return
        writer.write(wsutil.handshake_response(key))
        await writer.drain()
        self.clients.add(writer)
        # hello
        await self._send_json(writer, {
            "type": "hello",
            "presets": list(PRESET_ORDER),
            "labels": dict(PRESET_LABELS),
            "seats": ["off", "red_a", "blue_c", "red_ab"],
        })
        await self._send_json(writer, self.session.telemetry())

        recv_task = asyncio.create_task(self._ws_recv(reader, writer))
        try:
            await recv_task
        finally:
            self.clients.discard(writer)
            try:
                writer.close()
                await writer.wait_closed()
            except Exception:  # noqa: BLE001
                pass

    async def _ws_recv(self, reader: asyncio.StreamReader,
                       writer: asyncio.StreamWriter) -> None:
        while True:
            try:
                frame = await wsutil.read_frame(reader)
            except (asyncio.IncompleteReadError, ConnectionResetError,
                    asyncio.LimitOverrunError):
                break
            except Exception:  # noqa: BLE001
                break
            if frame is None:
                break
            opcode, data = frame
            if opcode == 0x9:
                writer.write(wsutil.encode_pong(data))
                await writer.drain()
                continue
            if opcode != 0x1:
                continue
            try:
                msg = json.loads(data.decode("utf-8"))
            except Exception:  # noqa: BLE001
                continue
            await self._on_control(msg)

    async def _on_control(self, msg: dict) -> None:
        typ = msg.get("type") or msg.get("cmd")
        s = self.session
        try:
            if typ == "pause":
                s.set_paused(bool(msg.get("value", True)))
            elif typ == "toggle_pause":
                s.toggle_pause()
            elif typ == "speed":
                s.set_speed(float(msg.get("value", 1.0)))
            elif typ == "camera":
                s.set_camera(str(msg.get("value", "overview")))
            elif typ == "seat":
                s.set_seat(str(msg.get("value", "off")))
            elif typ == "aim_map":
                s.set_aim_map(bool(msg.get("value", False)))
            elif typ == "toggle_aim_map":
                s.toggle_aim_map()
            elif typ == "restart":
                seed = msg.get("seed")
                s.rebuild(seed=int(seed) if seed is not None else None)
            elif typ == "orbit":
                s.orbit_drag(float(msg.get("dx", 0)), float(msg.get("dy", 0)))
            elif typ == "zoom":
                s.zoom(float(msg.get("factor", 1.0)))
            elif typ in ("manual_axes", "manual_drive"):
                s.apply_manual_drive(
                    str(msg.get("key", "A")),
                    float(msg.get("vx", 0)),
                    float(msg.get("vy", 0)),
                    float(msg.get("wz", 0)),
                    intake=bool(msg.get("intake", False)),
                    shoot=bool(msg.get("shoot", False)),
                    outtake=bool(msg.get("outtake", False)),
                )
            elif typ == "manual_batch":
                for row in msg.get("axes") or []:
                    s.set_manual_axes(
                        str(row.get("key", "A")),
                        float(row.get("vx", 0)),
                        float(row.get("vy", 0)),
                        float(row.get("wz", 0)),
                    )
            elif typ == "run_accept":
                s.run_accept_async(str(msg.get("key", "all_auto")))
            elif typ == "run_java":
                s.run_java_async(str(msg.get("which", "autoshoot")))
            elif typ == "ping":
                pass
        except Exception:  # noqa: BLE001
            traceback.print_exc()
        if typ not in ("manual_axes", "manual_drive", "manual_batch",
                       "orbit", "zoom", "ping"):
            try:
                await self.broadcast(self.session.telemetry())
            except Exception:  # noqa: BLE001
                pass

    async def _send_json(self, writer: asyncio.StreamWriter,
                         obj: dict) -> None:
        try:
            writer.write(wsutil.encode_text(json.dumps(
                obj, ensure_ascii=False, separators=(",", ":"))))
            await writer.drain()
        except Exception:  # noqa: BLE001
            self.clients.discard(writer)

    async def broadcast(self, obj: dict) -> None:
        dead = []
        data = wsutil.encode_text(json.dumps(
            obj, ensure_ascii=False, separators=(",", ":")))
        async with self._broadcast_lock:
            for w in list(self.clients):
                try:
                    w.write(data)
                    await w.drain()
                except Exception:  # noqa: BLE001
                    dead.append(w)
        for w in dead:
            self.clients.discard(w)

    async def _mjpeg(self, writer: asyncio.StreamWriter) -> None:
        hdr = (
            "HTTP/1.1 200 OK\r\n"
            "Cache-Control: no-cache, no-store, must-revalidate\r\n"
            "Pragma: no-cache\r\n"
            "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
            "\r\n"
        ).encode("ascii")
        try:
            writer.write(hdr)
            await writer.drain()
        except Exception:  # noqa: BLE001
            try:
                writer.close()
            except Exception:  # noqa: BLE001
                pass
            return
        self.mjpeg.add(writer)
        if self._jpeg:
            try:
                writer.write(self._mjpeg_chunk(self._jpeg))
                await writer.drain()
            except Exception:  # noqa: BLE001
                self.mjpeg.discard(writer)
                try:
                    writer.close()
                except Exception:  # noqa: BLE001
                    pass
                return
        try:
            while writer in self.mjpeg:
                await asyncio.sleep(1.0)
        finally:
            self.mjpeg.discard(writer)
            try:
                writer.close()
                await writer.wait_closed()
            except Exception:  # noqa: BLE001
                pass

    @staticmethod
    def _mjpeg_chunk(jpeg: bytes) -> bytes:
        return (
            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
            + str(len(jpeg)).encode("ascii")
            + b"\r\n\r\n" + jpeg + b"\r\n"
        )

    async def _push_mjpeg(self, jpeg: bytes) -> None:
        if not jpeg or not self.mjpeg:
            return
        chunk = self._mjpeg_chunk(jpeg)
        dead = []
        for w in list(self.mjpeg):
            try:
                w.write(chunk)
                await w.drain()
            except Exception:  # noqa: BLE001
                dead.append(w)
        for w in dead:
            self.mjpeg.discard(w)
            try:
                w.close()
            except Exception:  # noqa: BLE001
                pass

    async def loop_sim(self) -> None:
        """物理在实时线程里跑；这里只渲 MuJoCo 视口并推遥测。"""
        self.session.start_realtime()
        tele_i = 0
        while True:
            try:
                jpeg = self.session.render_jpeg()
                if jpeg:
                    self._jpeg = jpeg
                    await self._push_mjpeg(jpeg)
                tele_i += 1
                if self.clients and tele_i % 2 == 0:
                    tele = self.session.telemetry()
                    await self.broadcast(tele)
            except Exception:  # noqa: BLE001
                traceback.print_exc()
            await asyncio.sleep(0.04)

    async def start(self) -> None:
        server = await asyncio.start_server(
            self.handle, self.host, self.port)
        print(f"[ops] 控制台  http://{self.host}:{self.port}/")
        print("[ops] 中间视口 = MuJoCo Renderer（ops LOD）", flush=True)
        async with server:
            await asyncio.gather(server.serve_forever(), self.loop_sim())


def serve_ops(host: str = "127.0.0.1", port: int = 8765,
              seed: int = 0, open_browser: bool = True) -> None:
    if open_browser:
        import threading
        import webbrowser
        import time

        def _open():
            time.sleep(0.6)
            webbrowser.open(f"http://{host}:{port}/")

        threading.Thread(target=_open, daemon=True).start()
    print("[ops] 加载比赛世界（MuJoCo Renderer 视口）…", flush=True)
    ops = OpsServer(host=host, port=port, seed=seed)
    try:
        asyncio.run(ops.start())
    finally:
        ops.session.close()
