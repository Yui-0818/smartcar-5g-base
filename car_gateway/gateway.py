#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""5G SmartCar HTTP Gateway.

Runs on Raspberry Pi 127.0.0.1:8080 behind frpc (e.g. https://car.example.com).
Pure Python 3 standard library ONLY:
- Zero background polling
- Zero camera or GPIO access in the gateway itself
- Compatible with car_bridge.py & rc_proxy.py over 5G tunnel
"""

from __future__ import annotations

import argparse
import base64
import binascii
import collections
import getpass
import hashlib
import hmac
import json
import os
import queue
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Deque, Dict, List, Optional, Set, Tuple
from urllib.parse import parse_qs, urlparse

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 8080
DEFAULT_VIDEO_TOKEN = "change-me-token"
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
MAX_BODY_BYTES = 32 * 1024 * 1024
MAX_WS_PAYLOAD_BYTES = 64 * 1024
MAX_FRAME_BYTES = 4 * 1024 * 1024
MAX_TASK_LINES = 2000
MAX_TASK_HISTORY = 8


def _default_command_builder(cmd: str) -> List[str]:
    return ["bash", "-lc", cmd]


def _kill_process_tree(proc: subprocess.Popen, force: bool = False) -> None:
    sig = (getattr(signal, "SIGKILL", signal.SIGTERM) if force else signal.SIGTERM)
    if os.name == "posix":
        try:
            os.killpg(proc.pid, sig)
            return
        except ProcessLookupError:
            return
        except OSError:
            pass
    try:
        if force:
            proc.kill()
        else:
            proc.terminate()
    except OSError:
        pass


class TaskRecord:
    """Tracks a single launched long-running task, its line buffer, and SSE subscribers."""

    def __init__(self, task_id: str, proc: subprocess.Popen) -> None:
        self.task_id = task_id
        self.proc = proc
        self.pid = proc.pid
        self.lines: Deque[str] = collections.deque(maxlen=MAX_TASK_LINES)
        self.subs: Set[queue.Queue] = set()
        self.exited: bool = False
        self.exit_code: Optional[int] = None
        self.started_at: float = time.monotonic()


class RcChannel:
    """Maintains a persistent local UDP socket and latest telemetry for a car UDP port."""

    def __init__(self, port: int) -> None:
        self.port = port
        self.lock = threading.Lock()
        self.sock: Optional[socket.socket] = None
        self.last_telemetry: Optional[Dict[str, Any]] = None
        self.last_rx_mono: Optional[float] = None

    def ensure_socket(self) -> socket.socket:
        if self.sock is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(("127.0.0.1", 0))
            sock.setblocking(False)
            self.sock = sock
        return self.sock

    def close(self) -> None:
        with self.lock:
            if self.sock is not None:
                try:
                    self.sock.close()
                except OSError:
                    pass
                self.sock = None
            self.last_telemetry = None
            self.last_rx_mono = None


class GatewayState:
    """Thread-safe shared state for the car HTTP gateway (zero background polling)."""

    def __init__(
        self,
        token: str,
        shm_root: Optional[Path] = None,
        command_builder: Optional[Callable[[str], List[str]]] = None,
    ) -> None:
        if not token:
            raise ValueError("Gateway token must be non-empty")
        self.token = token
        self.start_mono = time.monotonic()
        self.shm_root = (shm_root or Path("/dev/shm")).resolve()
        self.command_builder = command_builder or _default_command_builder

        self._task_lock = threading.Lock()
        self._active_task_id: Optional[str] = None
        self._tasks: collections.OrderedDict[str, TaskRecord] = collections.OrderedDict()

        self._rc_lock = threading.Lock()
        self._rc_channels: Dict[int, RcChannel] = {}
        self._ws_lock = threading.Lock()
        self._ws_sessions: Set[Tuple[threading.Event, socket.socket]] = set()

    def register_ws(self, stop_event: threading.Event, ws_sock: socket.socket) -> None:
        with self._ws_lock:
            self._ws_sessions.add((stop_event, ws_sock))

    def unregister_ws(self, stop_event: threading.Event, ws_sock: socket.socket) -> None:
        with self._ws_lock:
            self._ws_sessions.discard((stop_event, ws_sock))

    def verify_token(self, candidate: Optional[str]) -> bool:
        if not isinstance(candidate, str) or not candidate:
            return False
        return hmac.compare_digest(candidate, self.token)

    def get_ping(self) -> Dict[str, Any]:
        with self._task_lock:
            active_id = self._active_task_id or ""
            active = False
            if active_id:
                rec = self._tasks.get(active_id)
                active = bool(rec is not None and not rec.exited and rec.proc.poll() is None)
                if not active:
                    active_id = ""
        return {
            "ok": True,
            "hostname": socket.gethostname(),
            "user": getpass.getuser(),
            "uptime_s": round(time.monotonic() - self.start_mono, 2),
            "active_task": active,
            "task_id": active_id,
        }

    def exec_command(
        self,
        cmd: str,
        timeout_s: float = 25.0,
        stdin_b64: Optional[str] = None,
        binary_stdout: bool = False,
    ) -> Tuple[int, Dict[str, Any]]:
        if not isinstance(cmd, str) or not cmd.strip():
            return 400, {"ok": False, "error": "cmd must be a non-empty string"}
        timeout_s = max(0.5, min(600.0, float(timeout_s)))

        stdin_bytes: Optional[bytes] = None
        if stdin_b64 is not None:
            if not isinstance(stdin_b64, str):
                return 400, {"ok": False, "error": "stdin_b64 must be a base64 string or null"}
            try:
                stdin_bytes = base64.b64decode(stdin_b64, validate=True)
            except (binascii.Error, ValueError) as exc:
                return 400, {"ok": False, "error": f"invalid stdin_b64: {exc}"}

        argv = self.command_builder(cmd)
        popen_kwargs: Dict[str, Any] = {
            "stdin": subprocess.PIPE if stdin_bytes is not None else subprocess.DEVNULL,
            "stdout": subprocess.PIPE,
            "stderr": subprocess.PIPE,
        }
        if os.name == "posix":
            popen_kwargs["start_new_session"] = True

        try:
            proc = subprocess.Popen(argv, **popen_kwargs)
        except OSError as exc:
            return 500, {"ok": False, "error": f"failed to spawn command: {exc}"}

        try:
            out_bytes, err_bytes = proc.communicate(input=stdin_bytes, timeout=timeout_s)
        except subprocess.TimeoutExpired:
            _kill_process_tree(proc, force=True)
            try:
                out_bytes, err_bytes = proc.communicate(timeout=2.0)
            except (OSError, subprocess.TimeoutExpired):
                out_bytes, err_bytes = b"", b""
            return 504, {
                "ok": False,
                "error": f"command timed out after {timeout_s}s",
                "rc": -1,
                "stdout": "" if binary_stdout else out_bytes.decode("utf-8", errors="replace"),
                "stderr": err_bytes.decode("utf-8", errors="replace"),
            }

        err_str = err_bytes.decode("utf-8", errors="replace")
        if binary_stdout:
            return 200, {
                "ok": True,
                "rc": int(proc.returncode),
                "stdout": "",
                "stderr": err_str,
                "stdout_b64": base64.b64encode(out_bytes).decode("ascii"),
            }
        return 200, {
            "ok": True,
            "rc": int(proc.returncode),
            "stdout": out_bytes.decode("utf-8", errors="replace"),
            "stderr": err_str,
        }

    def start_task(self, cmd: str, task_id: Optional[str] = None) -> Tuple[int, Dict[str, Any]]:
        if not isinstance(cmd, str) or not cmd.strip():
            return 400, {"ok": False, "error": "cmd must be a non-empty string"}
        if task_id is not None and not isinstance(task_id, str):
            return 400, {"ok": False, "error": "task_id must be a string or null"}

        with self._task_lock:
            if self._active_task_id:
                cur = self._tasks.get(self._active_task_id)
                if cur is not None and not cur.exited and cur.proc.poll() is None:
                    return 409, {
                        "ok": False,
                        "error": "active task already running",
                        "task_id": cur.task_id,
                    }
                self._active_task_id = None

            tid = (task_id or "").strip() or uuid.uuid4().hex[:12]
            argv = self.command_builder(cmd)
            popen_kwargs: Dict[str, Any] = {
                "stdin": subprocess.PIPE,
                "stdout": subprocess.PIPE,
                "stderr": subprocess.STDOUT,
                "bufsize": 0,
            }
            if os.name == "posix":
                popen_kwargs["start_new_session"] = True
            try:
                proc = subprocess.Popen(argv, **popen_kwargs)
            except OSError as exc:
                return 500, {"ok": False, "error": f"failed to start task: {exc}"}

            rec = TaskRecord(tid, proc)
            self._tasks[tid] = rec
            self._active_task_id = tid

            while len(self._tasks) > MAX_TASK_HISTORY:
                oldest_id, oldest_rec = next(iter(self._tasks.items()))
                if oldest_id == self._active_task_id or not oldest_rec.exited:
                    break
                self._tasks.pop(oldest_id, None)

            t = threading.Thread(
                target=self._task_reader_loop,
                args=(rec,),
                name=f"gw-task-{tid}",
                daemon=True,
            )
            t.start()
            return 200, {"ok": True, "task_id": tid, "pid": int(proc.pid)}

    def _task_reader_loop(self, rec: TaskRecord) -> None:
        rc = -1
        try:
            assert rec.proc.stdout is not None
            for raw_line in iter(rec.proc.stdout.readline, b""):
                line = raw_line.decode("utf-8", errors="replace").rstrip("\r\n")
                with self._task_lock:
                    rec.lines.append(line)
                    for q in list(rec.subs):
                        try:
                            q.put_nowait(("line", line))
                        except queue.Full:
                            try:
                                q.get_nowait()
                                q.put_nowait(("line", line))
                            except queue.Empty:
                                pass
            rc = rec.proc.wait()
        except Exception:
            try:
                rc = rec.proc.wait()
            except Exception:
                rc = -1
        finally:
            for stream in (rec.proc.stdout, rec.proc.stdin):
                if stream is not None:
                    try:
                        stream.close()
                    except OSError:
                        pass
            with self._task_lock:
                rec.exited = True
                rec.exit_code = int(rc)
                if self._active_task_id == rec.task_id:
                    self._active_task_id = None
                for q in list(rec.subs):
                    try:
                        q.put_nowait(("exit", int(rc)))
                    except queue.Full:
                        try:
                            q.get_nowait()
                            q.put_nowait(("exit", int(rc)))
                        except queue.Empty:
                            pass

    def subscribe_task(
        self, task_id: Optional[str] = None
    ) -> Tuple[Optional[TaskRecord], List[str], bool, Optional[int], Optional[queue.Queue]]:
        with self._task_lock:
            tid = (task_id or "").strip()
            if not tid:
                if self._active_task_id:
                    tid = self._active_task_id
                elif self._tasks:
                    tid = next(reversed(self._tasks))
            rec = self._tasks.get(tid) if tid else None
            if rec is None:
                return None, [], False, None, None
            snapshot = list(rec.lines)
            if rec.exited:
                return rec, snapshot, True, rec.exit_code, None
            q: queue.Queue = queue.Queue(maxsize=2048)
            rec.subs.add(q)
            return rec, snapshot, False, None, q

    def unsubscribe_task(self, rec: TaskRecord, q: Optional[queue.Queue]) -> None:
        if q is None:
            return
        with self._task_lock:
            rec.subs.discard(q)

    def stop_task(
        self,
        task_id: Optional[str] = None,
        kill_cmd: Optional[str] = None,
        force: bool = False,
    ) -> Tuple[int, Dict[str, Any]]:
        with self._task_lock:
            tid = (task_id or "").strip() or self._active_task_id
            rec = self._tasks.get(tid) if tid else None

        if rec is not None and rec.proc.poll() is None:
            stdin_pipe = rec.proc.stdin
            if stdin_pipe is not None:
                try:
                    stdin_pipe.write(b"\x03")
                    stdin_pipe.flush()
                except OSError:
                    pass
                try:
                    stdin_pipe.close()
                except OSError:
                    pass

            if force or not kill_cmd:
                try:
                    rec.proc.wait(timeout=0.1 if force else 0.5)
                except subprocess.TimeoutExpired:
                    _kill_process_tree(rec.proc, force=False)
                    try:
                        rec.proc.wait(timeout=1.0)
                    except subprocess.TimeoutExpired:
                        _kill_process_tree(rec.proc, force=True)
                        try:
                            rec.proc.wait(timeout=1.0)
                        except subprocess.TimeoutExpired:
                            pass
            else:
                try:
                    rec.proc.wait(timeout=0.25)
                except subprocess.TimeoutExpired:
                    _kill_process_tree(rec.proc, force=False)

        if isinstance(kill_cmd, str) and kill_cmd.strip():
            status, res = self.exec_command(kill_cmd, timeout_s=15.0)
            if rec is not None and rec.proc.poll() is None:
                _kill_process_tree(rec.proc, force=True)
                try:
                    rec.proc.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    pass
            if status != 200:
                return status, res
            return 200, {
                "ok": True,
                "rc": res["rc"],
                "stdout": res["stdout"],
                "stderr": res["stderr"],
            }

        rc = 0
        if rec is not None and rec.proc.returncode is not None:
            rc = int(rec.proc.returncode)
        return 200, {"ok": True, "rc": rc, "stdout": "", "stderr": ""}

    def send_rc(self, udp_port: int, payload: Dict[str, Any]) -> Tuple[int, Dict[str, Any]]:
        if isinstance(udp_port, bool) or not isinstance(udp_port, int) or not (1 <= udp_port <= 65535):
            return 400, {"ok": False, "error": "invalid udp_port"}
        if not isinstance(payload, dict):
            return 400, {"ok": False, "error": "payload must be a JSON object"}

        raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        with self._rc_lock:
            ch = self._rc_channels.get(udp_port)
            if ch is None:
                ch = RcChannel(udp_port)
                self._rc_channels[udp_port] = ch

        with ch.lock:
            sock = ch.ensure_socket()
            try:
                sock.sendto(raw, ("127.0.0.1", udp_port))
            except OSError as exc:
                return 502, {"ok": False, "error": f"udp send failed: {exc}"}

            for _ in range(64):
                try:
                    data, _ = sock.recvfrom(8192)
                except (BlockingIOError, OSError):
                    break
                try:
                    parsed = json.loads(data.decode("utf-8"))
                except (UnicodeDecodeError, ValueError):
                    continue
                if isinstance(parsed, dict):
                    ch.last_telemetry = parsed
                    ch.last_rx_mono = time.monotonic()

            now = time.monotonic()
            if ch.last_telemetry is not None and ch.last_rx_mono is not None:
                telemetry = dict(ch.last_telemetry)
                rx_age_ms = int(max(0.0, (now - ch.last_rx_mono) * 1000.0))
            else:
                telemetry = None
                rx_age_ms = -1

        return 200, {"ok": True, "telemetry": telemetry, "rx_age_ms": rx_age_ms}

    def close_rc(self, udp_port: Optional[int] = 5005) -> Tuple[int, Dict[str, Any]]:
        with self._rc_lock:
            if udp_port is None:
                channels = list(self._rc_channels.values())
                self._rc_channels.clear()
            else:
                if isinstance(udp_port, bool) or not isinstance(udp_port, int) or not (1 <= udp_port <= 65535):
                    return 400, {"ok": False, "error": "invalid udp_port"}
                ch = self._rc_channels.pop(udp_port, None)
                channels = [ch] if ch is not None else []
        for ch in channels:
            ch.close()
        return 200, {"ok": True}

    def close_all(self) -> None:
        with self._ws_lock:
            ws_items = list(self._ws_sessions)
        for ev, ws_sock in ws_items:
            ev.set()
            try:
                ws_sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                ws_sock.close()
            except OSError:
                pass
        self.close_rc(None)
        with self._task_lock:
            active_recs = [r for r in self._tasks.values() if r.proc.poll() is None]
        for rec in active_recs:
            self.stop_task(task_id=rec.task_id, force=True)


def _recv_exact(sock: socket.socket, n: int, stop_event: threading.Event) -> bytes:
    chunks: List[bytes] = []
    got = 0
    while got < n:
        if stop_event.is_set():
            raise OSError("stopped")
        chunk = sock.recv(n - got)
        if not chunk:
            raise OSError("tcp video EOF")
        chunks.append(chunk)
        got += len(chunk)
    return b"".join(chunks)


def _client_disconnected(conn: socket.socket) -> bool:
    try:
        r, _, _ = select.select([conn], [], [], 0)
        if r:
            peek = conn.recv(1, socket.MSG_PEEK)
            if peek == b"":
                return True
    except BlockingIOError:
        return False
    except (OSError, ValueError):
        return True
    return False


def _ws_send_frame(
    sock: socket.socket, send_lock: threading.Lock, opcode: int, payload: bytes
) -> None:
    length = len(payload)
    first = 0x80 | (opcode & 0x0F)
    if length < 126:
        header = struct.pack("!BB", first, length)
    elif length <= 0xFFFF:
        header = struct.pack("!BBH", first, 126, length)
    else:
        header = struct.pack("!BBQ", first, 127, length)
    with send_lock:
        sock.sendall(header + payload)


def _ws_read_exact(sock: socket.socket, n: int, stop_event: threading.Event) -> bytes:
    chunks: List[bytes] = []
    got = 0
    while got < n:
        if stop_event.is_set():
            raise OSError("ws stopped")
        r, _, _ = select.select([sock], [], [], 0.5)
        if not r:
            continue
        chunk = sock.recv(n - got)
        if not chunk:
            raise OSError("ws EOF")
        chunks.append(chunk)
        got += len(chunk)
    return b"".join(chunks)


def _ws_recv_frame(
    sock: socket.socket, stop_event: threading.Event
) -> Tuple[bool, int, bytes]:
    b0, b1 = _ws_read_exact(sock, 2, stop_event)
    fin = bool(b0 & 0x80)
    opcode = b0 & 0x0F
    masked = bool(b1 & 0x80)
    length = b1 & 0x7F
    if length == 126:
        (length,) = struct.unpack("!H", _ws_read_exact(sock, 2, stop_event))
    elif length == 127:
        (length,) = struct.unpack("!Q", _ws_read_exact(sock, 8, stop_event))
    if length > MAX_WS_PAYLOAD_BYTES:
        raise ValueError(f"ws frame too large: {length}")
    if not masked:
        raise ValueError("unmasked client ws frame")
    mask = _ws_read_exact(sock, 4, stop_event)
    data = _ws_read_exact(sock, length, stop_event) if length > 0 else b""
    if length > 0:
        data = bytes(b ^ mask[i & 3] for i, b in enumerate(data))
    return fin, opcode, data


class GatewayHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    rbufsize = 0
    state: GatewayState

    def setup(self) -> None:
        super().setup()
        try:
            self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        pass

    def _send_json(self, status: int, payload: Dict[str, Any]) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if self.close_connection:
            self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)
        self.wfile.flush()

    def _send_empty(self, status: int) -> None:
        self.send_response(status)
        self.send_header("Content-Length", "0")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.flush()

    def _read_json_body(self) -> Tuple[Optional[Dict[str, Any]], Optional[str]]:
        raw_len = self.headers.get("Content-Length", "0") or "0"
        try:
            length = int(raw_len)
        except ValueError:
            return None, "invalid Content-Length"
        if length < 0:
            return None, "invalid Content-Length"
        if length > MAX_BODY_BYTES:
            self.close_connection = True
            return None, "request body too large"
        if length == 0:
            return {}, None
        raw = self.rfile.read(length)
        if len(raw) != length:
            return None, "incomplete request body"
        try:
            data = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as exc:
            return None, f"invalid JSON: {exc}"
        if not isinstance(data, dict):
            return None, "JSON body must be an object"
        return data, None

    def _check_auth(self, query: Dict[str, List[str]]) -> bool:
        hdr_tok = self.headers.get("X-Gateway-Token")
        if hdr_tok is not None and self.state.verify_token(hdr_tok):
            return True
        q_tok = query.get("token", [None])[0]
        if q_tok is not None and self.state.verify_token(q_tok):
            return True
        self.close_connection = True
        self._send_json(401, {"ok": False, "error": "unauthorized"})
        return False

    def do_GET(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        path = parsed.path
        query = parse_qs(parsed.query, keep_blank_values=True)

        if path == "/":
            ping = self.state.get_ping()
            html = (
                "<!doctype html><html><head><meta charset='utf-8'>"
                "<title>XT-NetRC 5G Car Gateway</title></head>"
                "<body><h3>XT-NetRC 5G Car Gateway</h3>"
                f"<p>host={ping['hostname']} uptime_s={ping['uptime_s']} "
                f"active_task={ping['active_task']}</p>"
                "</body></html>"
            ).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(html)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(html)
            self.wfile.flush()
            return

        if not path.startswith("/api/gw/"):
            self._send_json(404, {"ok": False, "error": "not found"})
            return

        if not self._check_auth(query):
            return

        if path == "/api/gw/ping":
            self._send_json(200, self.state.get_ping())
        elif path == "/api/gw/task/stream":
            task_id = query.get("task_id", [None])[0]
            self._handle_task_stream(task_id)
        elif path == "/api/gw/rc_ws":
            self._handle_rc_ws(query)
        elif path == "/api/gw/video":
            self._handle_video_stream(query)
        elif path == "/api/gw/shm_preview":
            self._handle_shm_preview(query)
        else:
            self._send_json(404, {"ok": False, "error": "not found"})

    def do_POST(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        path = parsed.path
        query = parse_qs(parsed.query, keep_blank_values=True)

        if not path.startswith("/api/gw/"):
            self._send_json(404, {"ok": False, "error": "not found"})
            return

        if not self._check_auth(query):
            return

        body, err = self._read_json_body()
        if err is not None or body is None:
            self._send_json(400, {"ok": False, "error": err or "invalid body"})
            return

        if path == "/api/gw/exec":
            cmd = body.get("cmd", "")
            timeout_raw = body.get("timeout_s", 25.0)
            try:
                timeout_s = float(25.0 if timeout_raw is None else timeout_raw)
            except (TypeError, ValueError):
                self._send_json(400, {"ok": False, "error": "invalid timeout_s"})
                return
            stdin_b64 = body.get("stdin_b64")
            binary_stdout = bool(body.get("binary_stdout", False))
            status, resp = self.state.exec_command(
                cmd, timeout_s=timeout_s, stdin_b64=stdin_b64, binary_stdout=binary_stdout
            )
            self._send_json(status, resp)
        elif path == "/api/gw/task/start":
            status, resp = self.state.start_task(
                cmd=body.get("cmd", ""),
                task_id=body.get("task_id"),
            )
            self._send_json(status, resp)
        elif path == "/api/gw/task/stop":
            status, resp = self.state.stop_task(
                task_id=body.get("task_id"),
                kill_cmd=body.get("kill_cmd"),
                force=bool(body.get("force", False)),
            )
            self._send_json(status, resp)
        elif path == "/api/gw/rc":
            port_raw = body.get("udp_port", 5005)
            if isinstance(port_raw, bool) or not isinstance(port_raw, int):
                self._send_json(400, {"ok": False, "error": "invalid udp_port"})
                return
            status, resp = self.state.send_rc(port_raw, body.get("payload"))
            self._send_json(status, resp)
        elif path == "/api/gw/rc/close":
            port_raw = body.get("udp_port", 5005)
            status, resp = self.state.close_rc(port_raw)
            self._send_json(status, resp)
        else:
            self._send_json(404, {"ok": False, "error": "not found"})

    def _handle_task_stream(self, task_id: Optional[str]) -> None:
        rec, snapshot, exited, exit_code, q = self.state.subscribe_task(task_id)
        if rec is None:
            self._send_json(404, {"ok": False, "error": "task not found"})
            return

        self.close_connection = True
        try:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("X-Accel-Buffering", "no")
            self.send_header("Connection", "close")
            self.end_headers()

            for line in snapshot:
                payload = json.dumps({"line": line}, ensure_ascii=False)
                self.wfile.write(f"event: line\ndata: {payload}\n\n".encode("utf-8"))
            self.wfile.flush()

            if exited:
                payload = json.dumps({"rc": exit_code if exit_code is not None else -1})
                self.wfile.write(f"event: exit\ndata: {payload}\n\n".encode("utf-8"))
                self.wfile.flush()
                return

            assert q is not None
            last_keepalive = time.monotonic()
            while True:
                try:
                    kind, val = q.get(timeout=0.5)
                except queue.Empty:
                    if _client_disconnected(self.connection):
                        break
                    now = time.monotonic()
                    if (now - last_keepalive) >= 5.0:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
                        last_keepalive = now
                    continue
                if kind == "line":
                    payload = json.dumps({"line": val}, ensure_ascii=False)
                    self.wfile.write(f"event: line\ndata: {payload}\n\n".encode("utf-8"))
                    self.wfile.flush()
                elif kind == "exit":
                    payload = json.dumps({"rc": val})
                    self.wfile.write(f"event: exit\ndata: {payload}\n\n".encode("utf-8"))
                    self.wfile.flush()
                    break
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass
        finally:
            self.state.unsubscribe_task(rec, q)

    def _handle_video_stream(self, query: Dict[str, List[str]]) -> None:
        try:
            tcp_port = int(query.get("tcp_port", ["5006"])[0])
            fps_val = float(query.get("fps", ["15"])[0])
        except ValueError:
            self._send_json(400, {"ok": False, "error": "invalid tcp_port or fps"})
            return
        if not (1 <= tcp_port <= 65535):
            self._send_json(400, {"ok": False, "error": "tcp_port out of range"})
            return
        fps = max(1.0, min(30.0, fps_val))
        min_interval = 0.0 if fps >= 30.0 else (1.0 / fps)

        video_token = query.get("video_token", [None])[0]
        if video_token is None:
            video_token = query.get("rc_token", [None])[0]
        if video_token is None:
            video_token = query.get("stream_token", [None])[0]
        if video_token is None:
            video_token = DEFAULT_VIDEO_TOKEN

        self.close_connection = True
        stop_event = threading.Event()
        cond = threading.Condition()
        state_box: Dict[str, Any] = {"seq": 0, "jpeg": None, "sock": None}

        def reader_loop() -> None:
            while not stop_event.is_set():
                sock: Optional[socket.socket] = None
                try:
                    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    with cond:
                        state_box["sock"] = sock
                    sock.settimeout(2.0)
                    sock.connect(("127.0.0.1", tcp_port))
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    sock.settimeout(3.0)
                    sock.sendall(video_token.encode("utf-8") + b"\n")
                    while not stop_event.is_set():
                        hdr = _recv_exact(sock, 4, stop_event)
                        size = struct.unpack(">I", hdr)[0]
                        if size < 1 or size > MAX_FRAME_BYTES:
                            raise OSError(f"frame size out of bounds: {size}")
                        jpeg = _recv_exact(sock, size, stop_event)
                        with cond:
                            state_box["jpeg"] = jpeg
                            state_box["seq"] += 1
                            cond.notify_all()
                except OSError:
                    pass
                finally:
                    with cond:
                        if state_box["sock"] is sock:
                            state_box["sock"] = None
                    if sock is not None:
                        try:
                            sock.close()
                        except OSError:
                            pass
                if stop_event.wait(0.25):
                    break

        reader = threading.Thread(target=reader_loop, name=f"gw-video-{tcp_port}", daemon=True)
        reader.start()

        try:
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("X-Accel-Buffering", "no")
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.flush()

            last_seq = 0
            last_sent_at = 0.0
            while not stop_event.is_set():
                with cond:
                    if state_box["seq"] == last_seq:
                        cond.wait(timeout=0.5)
                    seq = state_box["seq"]
                    jpg = state_box["jpeg"]
                if seq == last_seq or jpg is None:
                    if _client_disconnected(self.connection):
                        break
                    continue

                now = time.monotonic()
                wait_s = min_interval - (now - last_sent_at)
                if wait_s > 0.0:
                    if stop_event.wait(wait_s):
                        break
                    # Grab the freshest frame that arrived during rate-limit wait
                    with cond:
                        seq = state_box["seq"]
                        jpg = state_box["jpeg"]
                    if jpg is None:
                        continue

                header = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                )
                self.wfile.write(header + jpg + b"\r\n")
                self.wfile.flush()
                last_seq = seq
                last_sent_at = time.monotonic()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass
        finally:
            stop_event.set()
            with cond:
                sock = state_box["sock"]
                state_box["sock"] = None
                cond.notify_all()
            if sock is not None:
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                try:
                    sock.close()
                except OSError:
                    pass
            reader.join(timeout=1.5)

    def _handle_rc_ws(self, query: Dict[str, List[str]]) -> None:
        try:
            udp_port = int(query.get("udp_port", ["5005"])[0])
        except ValueError:
            self._send_json(400, {"ok": False, "error": "invalid udp_port"})
            return
        if not (1 <= udp_port <= 65535):
            self._send_json(400, {"ok": False, "error": "invalid udp_port"})
            return

        upgrade = (self.headers.get("Upgrade") or "").strip().lower()
        ws_key = (self.headers.get("Sec-WebSocket-Key") or "").strip()
        if upgrade != "websocket" or not ws_key:
            self._send_json(400, {"ok": False, "error": "missing websocket upgrade headers"})
            return

        accept = base64.b64encode(
            hashlib.sha1((ws_key + WS_GUID).encode("ascii")).digest()
        ).decode("ascii")

        self.close_connection = True
        ws_sock = self.connection
        try:
            ws_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass

        handshake = (
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept}\r\n"
            "\r\n"
        ).encode("ascii")
        self.wfile.write(handshake)
        self.wfile.flush()

        udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp_sock.bind(("127.0.0.1", 0))
        udp_sock.settimeout(0.2)

        stop_event = threading.Event()
        send_lock = threading.Lock()
        self.state.register_ws(stop_event, ws_sock)

        def udp_rx_loop() -> None:
            while not stop_event.is_set():
                try:
                    data, _ = udp_sock.recvfrom(8192)
                except socket.timeout:
                    continue
                except OSError:
                    break
                try:
                    parsed = json.loads(data.decode("utf-8"))
                except (UnicodeDecodeError, ValueError):
                    continue
                if isinstance(parsed, dict):
                    payload = json.dumps(
                        {"telemetry": parsed},
                        separators=(",", ":"),
                        ensure_ascii=False,
                    ).encode("utf-8")
                    try:
                        _ws_send_frame(ws_sock, send_lock, 0x1, payload)
                    except OSError:
                        stop_event.set()
                        break

        rx_thread = threading.Thread(
            target=udp_rx_loop, name=f"gw-rcws-udp-{udp_port}", daemon=True
        )
        rx_thread.start()

        frag_buf = bytearray()
        frag_active = False
        try:
            while not stop_event.is_set():
                fin, opcode, payload = _ws_recv_frame(ws_sock, stop_event)
                if opcode == 0x8:
                    try:
                        _ws_send_frame(ws_sock, send_lock, 0x8, payload[:2])
                    except OSError:
                        pass
                    break
                if opcode == 0x9:
                    _ws_send_frame(ws_sock, send_lock, 0xA, payload)
                    continue
                if opcode == 0xA:
                    continue
                if opcode == 0x1:
                    frag_buf = bytearray(payload)
                    frag_active = not fin
                elif opcode == 0x0:
                    if not frag_active:
                        continue
                    frag_buf.extend(payload)
                    if len(frag_buf) > MAX_WS_PAYLOAD_BYTES:
                        raise ValueError("ws fragmented message too large")
                    if fin:
                        frag_active = False
                else:
                    continue

                if not fin:
                    continue

                raw_text = bytes(frag_buf)
                frag_buf.clear()
                try:
                    pkt = json.loads(raw_text.decode("utf-8"))
                except (UnicodeDecodeError, ValueError):
                    continue
                if not isinstance(pkt, dict):
                    continue

                if "_gw_ping_ms" in pkt:
                    pong = json.dumps(
                        {"_gw_pong_ms": pkt["_gw_ping_ms"]},
                        separators=(",", ":"),
                    ).encode("utf-8")
                    _ws_send_frame(ws_sock, send_lock, 0x1, pong)
                    if "magic" not in pkt and "seq" not in pkt:
                        continue

                udp_bytes = json.dumps(pkt, separators=(",", ":")).encode("utf-8")
                udp_sock.sendto(udp_bytes, ("127.0.0.1", udp_port))
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError, ValueError):
            pass
        finally:
            stop_event.set()
            self.state.unregister_ws(stop_event, ws_sock)
            try:
                udp_sock.close()
            except OSError:
                pass
            rx_thread.join(timeout=0.5)

    def _handle_shm_preview(self, query: Dict[str, List[str]]) -> None:
        raw_path = query.get("path", ["/dev/shm/rc2026_preview.jpg"])[0]
        try:
            max_age_s = float(query.get("max_age_s", ["5.0"])[0])
        except ValueError:
            self._send_json(400, {"ok": False, "error": "invalid max_age_s"})
            return
        max_age_s = max(0.1, min(60.0, max_age_s))

        candidate = Path(raw_path)
        if not candidate.is_absolute():
            self._send_json(403, {"ok": False, "error": "forbidden path"})
            return
        try:
            resolved = candidate.resolve()
        except OSError:
            self._send_json(403, {"ok": False, "error": "forbidden path"})
            return

        if self.state.shm_root not in resolved.parents:
            self._send_json(403, {"ok": False, "error": "forbidden path"})
            return

        try:
            st = resolved.stat()
        except OSError:
            self._send_empty(204)
            return

        if not resolved.is_file() or st.st_size <= 0:
            self._send_empty(204)
            return
        if (time.time() - st.st_mtime) > max_age_s:
            self._send_empty(204)
            return

        try:
            data = resolved.read_bytes()
        except OSError:
            self._send_empty(204)
            return
        if not data:
            self._send_empty(204)
            return

        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)
        self.wfile.flush()


class GatewayHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def create_server(
    host: str = DEFAULT_HOST,
    port: int = DEFAULT_PORT,
    token: str = "",
    shm_root: Optional[Path] = None,
    command_builder: Optional[Callable[[str], List[str]]] = None,
) -> GatewayHTTPServer:
    state = GatewayState(token=token, shm_root=shm_root, command_builder=command_builder)
    handler_cls = type(
        "BoundGatewayHandler",
        (GatewayHandler,),
        {"state": state},
    )
    server = GatewayHTTPServer((host, port), handler_cls)
    server.gateway_state = state  # type: ignore[attr-defined]
    return server


def main() -> int:
    parser = argparse.ArgumentParser(description="5G SmartCar HTTP Gateway")
    parser.add_argument("--host", default=os.environ.get("CAR_GW_HOST", DEFAULT_HOST))
    parser.add_argument("--port", type=int, default=int(os.environ.get("CAR_GW_PORT", str(DEFAULT_PORT))))
    parser.add_argument("--token", default=os.environ.get("CAR_GW_TOKEN", ""))
    args = parser.parse_args()

    if not args.token:
        print("Error: CAR_GW_TOKEN or --token must be set", file=sys.stderr)
        return 2

    server = create_server(host=args.host, port=args.port, token=args.token)

    def _handle_sig(_signum: int, _frame: Any) -> None:
        threading.Thread(target=server.shutdown, daemon=True).start()

    for sig_name in ("SIGINT", "SIGTERM"):
        sig = getattr(signal, sig_name, None)
        if sig is not None:
            signal.signal(sig, _handle_sig)

    try:
        server.serve_forever(poll_interval=0.5)
    finally:
        server.gateway_state.close_all()  # type: ignore[attr-defined]
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
