#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Offline unit tests for car_gateway/gateway.py (pure stdlib, no Pi/camera/GPIO)."""

from __future__ import annotations

import base64
import hashlib
import http.client
import json
import os
import socket
import struct
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gateway  # noqa: E402

TEST_TOKEN = "unit-test-token"


def _py_cmd_builder(cmd: str):
    """Cross-platform command builder for Windows/Linux unit tests using Python -c."""
    return [sys.executable, "-c", cmd]


class TestCarGateway(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.shm_dir = Path(self._tmp.name).resolve()
        self.server = gateway.create_server(
            host="127.0.0.1",
            port=0,
            token=TEST_TOKEN,
            shm_root=self.shm_dir,
            command_builder=_py_cmd_builder,
        )
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.gateway_state.close_all()
        self.server.server_close()
        self.thread.join(timeout=2.0)
        self._tmp.cleanup()

    def _req(self, method: str, path: str, body=None, token: str | None = TEST_TOKEN):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10.0)
        headers = {}
        if token is not None:
            headers["X-Gateway-Token"] = token
        raw = None
        if body is not None:
            raw = json.dumps(body).encode("utf-8")
            headers["Content-Type"] = "application/json"
        conn.request(method, path, body=raw, headers=headers)
        resp = conn.getresponse()
        data = resp.read()
        conn.close()
        return resp.status, dict(resp.getheaders()), data

    def test_root_unauthenticated_and_auth_enforced(self) -> None:
        status, headers, data = self._req("GET", "/", token=None)
        self.assertEqual(status, 200)
        self.assertIn("text/html", headers.get("Content-Type", ""))
        self.assertNotIn(TEST_TOKEN.encode(), data)

        for ep in ("/api/gw/ping", "/api/gw/shm_preview"):
            st, _, raw = self._req("GET", ep, token=None)
            self.assertEqual(st, 401)
            self.assertEqual(json.loads(raw), {"ok": False, "error": "unauthorized"})

        st, _, raw = self._req("POST", "/api/gw/exec", body={"cmd": "print(1)"}, token="wrong")
        self.assertEqual(st, 401)
        self.assertEqual(json.loads(raw), {"ok": False, "error": "unauthorized"})

    def test_ping_and_exec_text_binary_stdin(self) -> None:
        st, _, raw = self._req("GET", "/api/gw/ping")
        self.assertEqual(st, 200)
        ping = json.loads(raw)
        self.assertTrue(ping["ok"])
        self.assertFalse(ping["active_task"])
        self.assertEqual(ping["task_id"], "")

        # Text stdout + stderr + rc
        st, _, raw = self._req(
            "POST",
            "/api/gw/exec",
            body={"cmd": "import sys; print('hello'); print('oops', file=sys.stderr); sys.exit(7)"},
        )
        self.assertEqual(st, 200)
        res = json.loads(raw)
        self.assertTrue(res["ok"])
        self.assertEqual(res["rc"], 7)
        self.assertIn("hello", res["stdout"])
        self.assertIn("oops", res["stderr"])

        # Binary stdin -> binary stdout
        payload = bytes(range(256))
        st, _, raw = self._req(
            "POST",
            "/api/gw/exec",
            body={
                "cmd": "import sys; data = sys.stdin.buffer.read(); sys.stdout.buffer.write(data[::-1])",
                "stdin_b64": base64.b64encode(payload).decode("ascii"),
                "binary_stdout": True,
            },
        )
        self.assertEqual(st, 200)
        res = json.loads(raw)
        self.assertEqual(res["rc"], 0)
        self.assertEqual(res["stdout"], "")
        self.assertEqual(base64.b64decode(res["stdout_b64"]), payload[::-1])

        # Timeout handling
        st, _, raw = self._req(
            "POST",
            "/api/gw/exec",
            body={"cmd": "import time; time.sleep(5)", "timeout_s": 0.5},
        )
        self.assertEqual(st, 504)
        self.assertFalse(json.loads(raw)["ok"])

    def test_task_start_sse_conflict_and_watcher_stop(self) -> None:
        # Start a task that prints a ready line then waits on stdin (WATCHER pattern)
        cmd = (
            "import sys; "
            "print('ready_line', flush=True); "
            "ch = sys.stdin.buffer.read(1); "
            "print(f'got={ch!r}', flush=True); "
            "sys.exit(0 if ch == b'\\x03' else 9)"
        )
        st, _, raw = self._req("POST", "/api/gw/task/start", body={"cmd": cmd, "task_id": "t1"})
        self.assertEqual(st, 200)
        started = json.loads(raw)
        self.assertEqual(started["task_id"], "t1")
        self.assertGreater(started["pid"], 0)

        # Second start while active must return 409
        st2, _, _ = self._req("POST", "/api/gw/task/start", body={"cmd": "print(1)"})
        self.assertEqual(st2, 409)

        # Ping reflects active task
        st_p, _, raw_p = self._req("GET", "/api/gw/ping")
        self.assertEqual(st_p, 200)
        self.assertTrue(json.loads(raw_p)["active_task"])
        self.assertEqual(json.loads(raw_p)["task_id"], "t1")

        # Connect SSE stream via query token
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10.0)
        conn.request("GET", f"/api/gw/task/stream?task_id=t1&token={TEST_TOKEN}")
        resp = conn.getresponse()
        self.assertEqual(resp.status, 200)
        self.assertIn("text/event-stream", resp.getheader("Content-Type", ""))
        self.assertEqual(resp.getheader("X-Accel-Buffering"), "no")

        # Read until ready_line arrives
        collected = []
        while True:
            ln = resp.fp.readline().decode("utf-8")
            collected.append(ln)
            if "ready_line" in ln:
                break

        # Stop task via /api/gw/task/stop (writes \x03 + closes stdin)
        st_stop, _, raw_stop = self._req("POST", "/api/gw/task/stop", body={"task_id": "t1"})
        self.assertEqual(st_stop, 200)
        stop_res = json.loads(raw_stop)
        self.assertTrue(stop_res["ok"])
        self.assertEqual(stop_res["rc"], 0)

        # Drain remaining SSE until exit event
        rest = resp.read().decode("utf-8")
        conn.close()
        full_sse = "".join(collected) + rest
        self.assertIn("event: line", full_sse)
        self.assertIn("event: exit", full_sse)
        self.assertIn('"rc": 0', full_sse)

        # Ping should now show idle
        _, _, raw_p2 = self._req("GET", "/api/gw/ping")
        self.assertFalse(json.loads(raw_p2)["active_task"])

    def test_task_stop_with_kill_cmd(self) -> None:
        cmd = "import time; print('running', flush=True); time.sleep(10)"
        st, _, _ = self._req("POST", "/api/gw/task/start", body={"cmd": cmd, "task_id": "t_kill"})
        self.assertEqual(st, 200)
        time.sleep(0.15)
        st_s, _, raw_s = self._req(
            "POST",
            "/api/gw/task/stop",
            body={"task_id": "t_kill", "kill_cmd": "print('killed_ok')"},
        )
        self.assertEqual(st_s, 200)
        res = json.loads(raw_s)
        self.assertTrue(res["ok"])
        self.assertEqual(res["rc"], 0)
        self.assertIn("killed_ok", res["stdout"])

    def test_rc_persistent_keepalive_and_telemetry(self) -> None:
        udp_srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp_srv.bind(("127.0.0.1", 0))
        udp_port = udp_srv.getsockname()[1]
        stop_udp = threading.Event()
        received = []

        def udp_echo() -> None:
            udp_srv.settimeout(0.2)
            while not stop_udp.is_set():
                try:
                    data, addr = udp_srv.recvfrom(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                pkt = json.loads(data.decode("utf-8"))
                received.append(pkt)
                reply = {
                    "magic": "rc2026",
                    "version": 1,
                    "seq": pkt["seq"],
                    "client_ms": pkt["client_ms"],
                    "age_ms": 2,
                    "ok": True,
                    "motor": 10000,
                    "steering": 71,
                    "deadman": False,
                }
                udp_srv.sendto(json.dumps(reply).encode("utf-8"), addr)

        t = threading.Thread(target=udp_echo, daemon=True)
        t.start()
        try:
            conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5.0)
            for seq in (1, 2, 3):
                body = json.dumps({
                    "udp_port": udp_port,
                    "payload": {
                        "magic": "rc2026",
                        "version": 1,
                        "seq": seq,
                        "client_ms": 1000 + seq,
                        "up": False,
                        "down": False,
                        "left": False,
                        "right": False,
                    },
                }).encode("utf-8")
                conn.request(
                    "POST",
                    "/api/gw/rc",
                    body=body,
                    headers={"X-Gateway-Token": TEST_TOKEN, "Content-Type": "application/json"},
                )
                resp = conn.getresponse()
                self.assertEqual(resp.status, 200)
                data = json.loads(resp.read())
                self.assertTrue(data["ok"])
                time.sleep(0.03)
            # One more call to observe telemetry reply from earlier packets
            conn.request(
                "POST",
                "/api/gw/rc",
                body=json.dumps({"udp_port": udp_port, "payload": {"seq": 4, "client_ms": 1004}}).encode("utf-8"),
                headers={"X-Gateway-Token": TEST_TOKEN, "Content-Type": "application/json"},
            )
            resp = conn.getresponse()
            data = json.loads(resp.read())
            conn.close()
            self.assertEqual(len(received), 4)
            self.assertIsNotNone(data["telemetry"])
            self.assertEqual(data["telemetry"]["motor"], 10000)
            self.assertGreaterEqual(data["rx_age_ms"], 0)

            st_c, _, raw_c = self._req("POST", "/api/gw/rc/close", body={"udp_port": udp_port})
            self.assertEqual(st_c, 200)
            self.assertTrue(json.loads(raw_c)["ok"])
        finally:
            stop_udp.set()
            udp_srv.close()
            t.join(timeout=1.0)

    def test_video_mjpeg_handshake_and_reconnect(self) -> None:
        tcp_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        tcp_srv.bind(("127.0.0.1", 0))
        tcp_srv.listen(2)
        tcp_port = tcp_srv.getsockname()[1]
        tokens_seen = []

        def fake_video_server() -> None:
            tcp_srv.settimeout(2.0)
            for idx in range(2):
                try:
                    cli, _ = tcp_srv.accept()
                except OSError:
                    break
                with cli:
                    line = b""
                    while not line.endswith(b"\n"):
                        ch = cli.recv(1)
                        if not ch:
                            break
                        line += ch
                    tokens_seen.append(line.decode("utf-8").strip())
                    jpg = b"\xff\xd8\xff\xe0FAKEJPEG" + bytes([idx + 1]) + b"\xff\xd9"
                    cli.sendall(struct.pack(">I", len(jpg)) + jpg)
                    time.sleep(0.08)

        vt = threading.Thread(target=fake_video_server, daemon=True)
        vt.start()
        try:
            conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5.0)
            conn.request(
                "GET",
                f"/api/gw/video?tcp_port={tcp_port}&fps=20&token={TEST_TOKEN}&video_token=change-me-token",
            )
            resp = conn.getresponse()
            self.assertEqual(resp.status, 200)
            self.assertIn("multipart/x-mixed-replace; boundary=frame", resp.getheader("Content-Type", ""))
            self.assertEqual(resp.getheader("X-Accel-Buffering"), "no")

            buf = b""
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                chunk = resp.fp.read1(4096)
                if not chunk:
                    break
                buf += chunk
                if b"FAKEJPEG\x02" in buf:
                    break
            conn.close()
            self.assertIn(b"FAKEJPEG\x01", buf)
            self.assertIn(b"FAKEJPEG\x02", buf)
            self.assertEqual(tokens_seen, ["change-me-token", "change-me-token"])
        finally:
            tcp_srv.close()
            vt.join(timeout=2.0)

    def test_shm_preview(self) -> None:
        # Outside shm_root -> 403
        outside = Path(self._tmp.name).parent / "outside.jpg"
        st, _, _ = self._req("GET", f"/api/gw/shm_preview?path={outside}")
        self.assertEqual(st, 403)

        # Missing inside shm_root -> 204
        preview = self.shm_dir / "rc2026_preview.jpg"
        st, _, _ = self._req("GET", f"/api/gw/shm_preview?path={preview}")
        self.assertEqual(st, 204)

        # Fresh file -> 200 image/jpeg
        preview.write_bytes(b"\xff\xd8\xff\xd9")
        st, headers, data = self._req("GET", f"/api/gw/shm_preview?path={preview}")
        self.assertEqual(st, 200)
        self.assertEqual(headers.get("Content-Type"), "image/jpeg")
        self.assertEqual(data, b"\xff\xd8\xff\xd9")

        # Stale file -> 204
        old = time.time() - 30.0
        os.utime(preview, (old, old))
        st, _, _ = self._req("GET", f"/api/gw/shm_preview?path={preview}&max_age_s=2.0")
        self.assertEqual(st, 204)

    def test_video_disconnect_when_idle_stops_reader(self) -> None:
        # Pick an unused TCP port so reader_loop has no frames and stays in reconnect loop
        probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        probe.bind(("127.0.0.1", 0))
        unused_port = probe.getsockname()[1]
        probe.close()

        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5.0)
        conn.request("GET", f"/api/gw/video?tcp_port={unused_port}&fps=15&token={TEST_TOKEN}")
        resp = conn.getresponse()
        self.assertEqual(resp.status, 200)
        time.sleep(0.2)
        self.assertTrue(any(t.name == f"gw-video-{unused_port}" for t in threading.enumerate()))

        # Client disconnects while no frames are arriving
        resp.close()
        conn.close()
        deadline = time.monotonic() + 2.5
        while time.monotonic() < deadline:
            if not any(t.name == f"gw-video-{unused_port}" for t in threading.enumerate()):
                break
            time.sleep(0.05)
        self.assertFalse(any(t.name == f"gw-video-{unused_port}" for t in threading.enumerate()))

    @staticmethod
    def _ws_pack_client(opcode: int, payload: bytes, fin: bool = True) -> bytes:
        b0 = (0x80 if fin else 0x00) | (opcode & 0x0F)
        mask = b"\x12\x34\x56\x78"
        n = len(payload)
        if n < 126:
            hdr = struct.pack("!BB", b0, 0x80 | n)
        elif n <= 0xFFFF:
            hdr = struct.pack("!BBH", b0, 0x80 | 126, n)
        else:
            hdr = struct.pack("!BBQ", b0, 0x80 | 127, n)
        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        return hdr + mask + masked

    @staticmethod
    def _ws_read_server_frame(sock: socket.socket):
        def _rx(n: int) -> bytes:
            buf = b""
            while len(buf) < n:
                ch = sock.recv(n - len(buf))
                if not ch:
                    raise EOFError("ws closed")
                buf += ch
            return buf

        b0, b1 = _rx(2)
        opcode = b0 & 0x0F
        n = b1 & 0x7F
        if n == 126:
            (n,) = struct.unpack("!H", _rx(2))
        elif n == 127:
            (n,) = struct.unpack("!Q", _rx(8))
        return opcode, _rx(n)

    def test_rc_ws_auth_and_upgrade_validation(self) -> None:
        st, _, _ = self._req("GET", "/api/gw/rc_ws", token=None)
        self.assertEqual(st, 401)
        st, _, _ = self._req("GET", "/api/gw/rc_ws?udp_port=5005")
        self.assertEqual(st, 400)

    def test_rc_ws_bidirectional_udp_telemetry_and_ping_pong(self) -> None:
        udp_srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp_srv.bind(("127.0.0.1", 0))
        udp_port = udp_srv.getsockname()[1]
        stop_udp = threading.Event()
        seen = []

        def udp_echo() -> None:
            udp_srv.settimeout(0.2)
            while not stop_udp.is_set():
                try:
                    data, addr = udp_srv.recvfrom(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                pkt = json.loads(data.decode("utf-8"))
                seen.append(pkt)
                reply = {
                    "magic": "rc2026",
                    "version": 1,
                    "seq": pkt["seq"],
                    "client_ms": pkt["client_ms"],
                    "age_ms": 1,
                    "ok": True,
                    "motor": 10000,
                    "steering": 71,
                    "deadman": False,
                }
                udp_srv.sendto(json.dumps(reply).encode("utf-8"), addr)

        ut = threading.Thread(target=udp_echo, daemon=True)
        ut.start()

        ws_sock = socket.create_connection(("127.0.0.1", self.port), timeout=5.0)
        try:
            key = base64.b64encode(os.urandom(16)).decode("ascii")
            req = (
                f"GET /api/gw/rc_ws?udp_port={udp_port}&token={TEST_TOKEN} HTTP/1.1\r\n"
                f"Host: 127.0.0.1:{self.port}\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {key}\r\n"
                "Sec-WebSocket-Version: 13\r\n\r\n"
            ).encode("ascii")
            ws_sock.sendall(req)

            hdr_buf = b""
            while b"\r\n\r\n" not in hdr_buf:
                hdr_buf += ws_sock.recv(1024)
            hdr_text = hdr_buf.split(b"\r\n\r\n", 1)[0].decode("ascii")
            self.assertIn("101 Switching Protocols", hdr_text)
            expected_accept = base64.b64encode(
                hashlib.sha1((key + gateway.WS_GUID).encode("ascii")).digest()
            ).decode("ascii")
            self.assertIn(f"Sec-WebSocket-Accept: {expected_accept}", hdr_text)

            # 1. Wire ping/pong JSON
            ws_sock.sendall(self._ws_pack_client(0x1, json.dumps({"_gw_ping_ms": 123456}).encode("utf-8")))
            op, data = self._ws_read_server_frame(ws_sock)
            self.assertEqual(op, 0x1)
            self.assertEqual(json.loads(data), {"_gw_pong_ms": 123456})

            # 2. Control ping frame (0x9 -> 0xA)
            ws_sock.sendall(self._ws_pack_client(0x9, b"hb"))
            op, data = self._ws_read_server_frame(ws_sock)
            self.assertEqual(op, 0xA)
            self.assertEqual(data, b"hb")

            # 3. Fragmented RC JSON text frame -> UDP -> telemetry push
            rc_msg = json.dumps({"magic": "rc2026", "version": 1, "seq": 99, "client_ms": 7777}).encode("utf-8")
            mid = len(rc_msg) // 2
            ws_sock.sendall(self._ws_pack_client(0x1, rc_msg[:mid], fin=False))
            ws_sock.sendall(self._ws_pack_client(0x0, rc_msg[mid:], fin=True))

            op, data = self._ws_read_server_frame(ws_sock)
            self.assertEqual(op, 0x1)
            pushed = json.loads(data)
            self.assertIn("telemetry", pushed)
            self.assertEqual(pushed["telemetry"]["seq"], 99)
            self.assertEqual(len(seen), 1)

            # 4. Close handshake -> UDP receiver thread must exit <= 0.5s
            ws_sock.sendall(self._ws_pack_client(0x8, b"\x03\xe8"))
            op, _ = self._ws_read_server_frame(ws_sock)
            self.assertEqual(op, 0x8)
        finally:
            ws_sock.close()
            stop_udp.set()
            udp_srv.close()
            ut.join(timeout=1.0)

        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            if not any(t.name == f"gw-rcws-udp-{udp_port}" for t in threading.enumerate()):
                break
            time.sleep(0.02)
        self.assertFalse(any(t.name == f"gw-rcws-udp-{udp_port}" for t in threading.enumerate()))


if __name__ == "__main__":
    unittest.main(verbosity=2)
