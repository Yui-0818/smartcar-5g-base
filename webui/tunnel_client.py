# -*- coding: utf-8 -*-
"""PC 端 5G FRP HTTP 隧道客户端（纯 Python 标准库，直连不经过系统代理）。

对接车端 car_gateway/gateway.py 的 /api/gw/* 契约：
- 支持自建 FRP HTTPS 域名（如 https://car.example.com，默认 insecure_tls=True）
- 使用 http.client 直连目标 host:port，自动绕过本机 HTTP_PROXY / HTTPS_PROXY（如 127.0.0.1:7897）
- 为高频 /api/gw/rc 维护持久 keep-alive HTTPS 连接 + TCP_NODELAY
- 为 /api/gw/task/stop 与急停中性包提供独立短超时通道，绝不被常规请求锁阻塞
- 支持 /api/gw/task/stream SSE 日志流、/api/gw/video MJPEG 流与 /api/gw/shm_preview
"""

from __future__ import annotations

import base64
import hashlib
import http.client
import json
import os
import re
import select
import socket
import ssl
import struct
import threading
import time
from typing import Any, Callable, Dict, Iterator, List, Optional, Tuple
from urllib.parse import urlencode, urlparse

VIDEO_MAX_FRAME_BYTES = 4 * 1024 * 1024
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
WS_MAX_FRAME_BYTES = 1024 * 1024


class TunnelError(RuntimeError):
    """5G 隧道通信或网关协议异常。"""

    def __init__(self, message: str, status_code: int = 0) -> None:
        super().__init__(message)
        self.status_code = int(status_code)


def normalize_tunnel_url(url: str) -> Tuple[str, str, str, int, str]:
    """校验并解析隧道根 URL，返回 (normalized_url, scheme, host, port, base_path)。"""
    raw = (url or "").strip()
    if not raw:
        raise ValueError("5G 隧道地址不能为空")
    if "://" not in raw:
        raw = "https://" + raw
    parsed = urlparse(raw)
    scheme = (parsed.scheme or "").lower()
    if scheme not in ("http", "https"):
        raise ValueError(f"不支持的隧道协议: {scheme or '空'}（仅支持 http/https）")
    host = parsed.hostname or ""
    if not host:
        raise ValueError(f"无效的隧道主机名: {url}")
    try:
        port = parsed.port or (443 if scheme == "https" else 80)
    except ValueError as exc:
        raise ValueError(f"无效的隧道端口: {url}") from exc
    if not (1 <= port <= 65535):
        raise ValueError(f"无效的隧道端口: {port}")
    base_path = (parsed.path or "").rstrip("/")
    default_port = 443 if scheme == "https" else 80
    host_fmt = f"[{host}]" if ":" in host else host
    port_part = "" if port == default_port else f":{port}"
    normalized = f"{scheme}://{host_fmt}{port_part}{base_path}"
    return normalized, scheme, host, port, base_path


def _extract_boundary(content_type: str) -> bytes:
    """从 multipart/x-mixed-replace Content-Type 中提取 boundary，默认 b'frame'。"""
    m = re.search(r'boundary\s*=\s*"?([^";\s]+)"?', content_type or "", re.IGNORECASE)
    boundary = (m.group(1) if m else "frame").strip()
    if boundary.startswith("--"):
        boundary = boundary[2:]
    return (boundary or "frame").encode("ascii", errors="ignore")


def _read_exact(resp: http.client.HTTPResponse, n: int) -> bytes:
    """从 HTTPResponse 精确读取 n 字节，提前 EOF 抛 OSError。"""
    chunks: List[bytes] = []
    remaining = n
    while remaining > 0:
        chunk = resp.read(remaining)
        if not chunk:
            raise OSError("tunnel stream EOF")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def _abort_connection(conn: Optional[http.client.HTTPConnection]) -> None:
    """尽力中断正在阻塞读写的 HTTPConnection 底层 socket。"""
    if conn is None:
        return
    sock = getattr(conn, "sock", None)
    if sock is not None:
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
    try:
        conn.close()
    except OSError:
        pass


class TunnelRcWebSocket:
    """纯标准库 RFC 6455 全双工 WebSocket 客户端，专供 /api/gw/rc_ws 低延迟通道使用。

    通过 _io_lock + select.select + ssl.pending() 保证在 HTTPS (SSLSocket) 下
    读/写线程绝不并发调用 OpenSSL SSL_read / SSL_write，同时保持 <1ms 唤醒延迟。
    """

    def __init__(
        self,
        sock: socket.socket,
        initial_buf: bytes = b"",
    ) -> None:
        self._sock: Optional[socket.socket] = sock
        self._rx_buf = bytearray(initial_buf)
        self._io_lock = threading.Lock()
        self._closed = False

    @property
    def closed(self) -> bool:
        return self._closed or self._sock is None

    def _wait_and_read_chunk(self, deadline: float) -> bytes:
        """等待 socket 可读（不持 _io_lock），随后在 _io_lock 下安全读取一块字节。"""
        while not self._closed:
            sock = self._sock
            if sock is None:
                raise OSError("websocket closed")

            # TLS 套接字可能已有已解密的缓冲字节，须先检查 pending()
            has_pending = False
            if isinstance(sock, ssl.SSLSocket):
                with self._io_lock:
                    if self._sock is not sock or self._closed:
                        raise OSError("websocket closed")
                    try:
                        has_pending = sock.pending() > 0
                    except OSError:
                        has_pending = False

            if not has_pending:
                rem = deadline - time.monotonic()
                if rem <= 0:
                    raise socket.timeout("websocket read timeout")
                try:
                    rlist, _, _ = select.select([sock], [], [], min(0.05, rem))
                except (OSError, ValueError) as exc:
                    raise OSError(f"websocket select failed: {exc}") from exc
                if not rlist:
                    continue

            with self._io_lock:
                if self._sock is not sock or self._closed:
                    raise OSError("websocket closed")
                try:
                    sock.settimeout(0.2)
                    chunk = sock.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    raise OSError("websocket EOF")
                return chunk
        raise OSError("websocket closed")

    def _fill_at_least(self, n: int, deadline: float) -> None:
        while len(self._rx_buf) < n:
            chunk = self._wait_and_read_chunk(deadline)
            self._rx_buf.extend(chunk)

    def _recv_exact(self, n: int, deadline: float) -> bytes:
        self._fill_at_least(n, deadline)
        out = bytes(self._rx_buf[:n])
        del self._rx_buf[:n]
        return out

    def _send_frame(self, opcode: int, payload: bytes) -> None:
        # RFC 6455: 客户端 -> 服务端帧必须掩码
        length = len(payload)
        header = bytearray()
        header.append(0x80 | (opcode & 0x0F))
        if length < 126:
            header.append(0x80 | length)
        elif length < 65536:
            header.append(0x80 | 126)
            header.extend(struct.pack("!H", length))
        else:
            header.append(0x80 | 127)
            header.extend(struct.pack("!Q", length))
        mask = os.urandom(4)
        header.extend(mask)
        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        frame = bytes(header) + masked
        with self._io_lock:
            sock = self._sock
            if sock is None or self._closed:
                raise OSError("websocket closed")
            sock.settimeout(2.0)
            sock.sendall(frame)

    def send_json(self, obj: Dict[str, Any]) -> None:
        raw = json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        self._send_frame(0x1, raw)

    def recv_json(self, timeout_s: float = 2.0) -> Optional[Dict[str, Any]]:
        """阻塞接收下一条 JSON 文本帧；帧边界超时抛 socket.timeout，对端关闭返回 None。"""
        if self._closed or self._sock is None:
            return None

        fragments: Optional[bytearray] = None
        frag_opcode = 0
        while not self._closed:
            frame_deadline = time.monotonic() + timeout_s
            # 等待完整 2B 帧头（若尚未消耗帧头即超时，可直接重试不破坏帧对齐）
            try:
                self._fill_at_least(2, frame_deadline)
            except socket.timeout:
                if fragments is None:
                    raise
                raise OSError("websocket fragmented frame timeout")

            # 一旦开始解析当前帧，剩余字节必须在合理时间内收齐，否则视作断链重连
            body_deadline = time.monotonic() + max(timeout_s, 3.0)
            try:
                hdr = self._recv_exact(2, body_deadline)
                b0, b1 = hdr[0], hdr[1]
                fin = bool(b0 & 0x80)
                opcode = b0 & 0x0F
                masked = bool(b1 & 0x80)
                length = b1 & 0x7F
                if length == 126:
                    length = struct.unpack("!H", self._recv_exact(2, body_deadline))[0]
                elif length == 127:
                    length = struct.unpack("!Q", self._recv_exact(8, body_deadline))[0]
                if length > WS_MAX_FRAME_BYTES:
                    raise TunnelError(f"WebSocket 帧过大: {length}")
                mask_key = self._recv_exact(4, body_deadline) if masked else b""
                payload = self._recv_exact(length, body_deadline) if length > 0 else b""
            except socket.timeout as exc:
                raise OSError("websocket partial frame timeout") from exc

            if masked and payload:
                payload = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))

            if opcode == 0x8:  # Close
                try:
                    self._send_frame(0x8, b"")
                except OSError:
                    pass
                self.close()
                return None
            if opcode == 0x9:  # Ping -> Pong
                try:
                    self._send_frame(0xA, payload)
                except OSError:
                    pass
                continue
            if opcode == 0xA:  # Pong
                continue

            if opcode in (0x1, 0x2):
                if fin:
                    if opcode == 0x1:
                        try:
                            parsed = json.loads(payload.decode("utf-8"))
                            return parsed if isinstance(parsed, dict) else None
                        except (UnicodeDecodeError, ValueError):
                            continue
                    continue
                fragments = bytearray(payload)
                frag_opcode = opcode
                continue

            if opcode == 0x0 and fragments is not None:
                fragments.extend(payload)
                if len(fragments) > WS_MAX_FRAME_BYTES:
                    raise TunnelError("WebSocket 分片帧总长度超限")
                if fin:
                    full = bytes(fragments)
                    fragments = None
                    if frag_opcode == 0x1:
                        try:
                            parsed = json.loads(full.decode("utf-8"))
                            return parsed if isinstance(parsed, dict) else None
                        except (UnicodeDecodeError, ValueError):
                            continue
        return None

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        sock = self._sock
        self._sock = None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass


class TunnelClient:
    """车端 HTTP 网关客户端（线程安全，直连不走代理）。"""

    def __init__(
        self,
        base_url: str,
        token: str = "",
        insecure_tls: bool = True,
        fps: int = 15,
    ) -> None:
        norm_url, scheme, host, port, base_path = normalize_tunnel_url(base_url)
        self.base_url = norm_url
        self.scheme = scheme
        self.host = host
        self.port = port
        self.base_path = base_path
        self.token = (token or "").strip()
        self.insecure_tls = bool(insecure_tls)
        self.fps = max(1, min(30, int(fps)))

        self._ssl_ctx: Optional[ssl.SSLContext] = None
        if self.scheme == "https":
            ctx = ssl.create_default_context()
            if self.insecure_tls:
                ctx.check_hostname = False
                ctx.verify_mode = ssl.CERT_NONE
            self._ssl_ctx = ctx

        # 持久 keep-alive 连接，专供高频 /api/gw/rc 使用
        self._rc_lock = threading.Lock()
        self._rc_conn: Optional[http.client.HTTPConnection] = None

    def _new_conn(self, timeout_s: float) -> http.client.HTTPConnection:
        if self.scheme == "https":
            return http.client.HTTPSConnection(
                self.host,
                self.port,
                timeout=timeout_s,
                context=self._ssl_ctx,
            )
        return http.client.HTTPConnection(
            self.host,
            self.port,
            timeout=timeout_s,
        )

    @staticmethod
    def _enable_nodelay(conn: http.client.HTTPConnection) -> None:
        sock = getattr(conn, "sock", None)
        if sock is not None:
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass

    def _full_path(self, route: str, query: Optional[Dict[str, Any]] = None) -> str:
        path = f"{self.base_path}{route}"
        if query:
            filtered = {k: v for k, v in query.items() if v is not None and v != ""}
            if filtered:
                path = f"{path}?{urlencode(filtered)}"
        return path

    def _auth_headers(self, extra: Optional[Dict[str, str]] = None) -> Dict[str, str]:
        headers: Dict[str, str] = {}
        if self.token:
            headers["X-Gateway-Token"] = self.token
        if extra:
            headers.update(extra)
        return headers

    def _parse_json_response(self, status: int, raw_body: bytes, endpoint: str) -> Dict[str, Any]:
        text = raw_body.decode("utf-8", errors="replace").strip()
        data: Dict[str, Any] = {}
        if text:
            try:
                parsed = json.loads(text)
                if isinstance(parsed, dict):
                    data = parsed
            except ValueError:
                pass
        if status == 401:
            raise TunnelError(data.get("error") or "网关 Token 认证失败 (401)", status_code=401)
        if status < 200 or status >= 300:
            err_msg = data.get("error") or text[:200] or f"HTTP {status}"
            raise TunnelError(f"网关 {endpoint} 失败 (HTTP {status}): {err_msg}", status_code=status)
        if not data and text:
            raise TunnelError(f"网关 {endpoint} 返回非 JSON: {text[:160]}", status_code=status)
        return data

    def _request_json(
        self,
        method: str,
        route: str,
        payload: Optional[Dict[str, Any]] = None,
        query: Optional[Dict[str, Any]] = None,
        timeout_s: float = 15.0,
    ) -> Dict[str, Any]:
        path = self._full_path(route, query)
        body_bytes: Optional[bytes] = None
        headers = self._auth_headers({"Connection": "close"})
        if payload is not None:
            body_bytes = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
            headers["Content-Type"] = "application/json; charset=utf-8"
            headers["Content-Length"] = str(len(body_bytes))

        conn = self._new_conn(timeout_s=timeout_s)
        try:
            conn.request(method, path, body=body_bytes, headers=headers)
            self._enable_nodelay(conn)
            resp = conn.getresponse()
            raw = resp.read()
            status = resp.status
        except (OSError, http.client.HTTPException) as exc:
            raise TunnelError(f"隧道请求 {route} 失败: {exc}") from exc
        finally:
            try:
                conn.close()
            except OSError:
                pass

        return self._parse_json_response(status, raw, route)

    # ---------- 1. 基础连通与命令执行 ----------
    def ping(self, timeout_s: float = 8.0) -> Dict[str, Any]:
        data = self._request_json("GET", "/api/gw/ping", timeout_s=timeout_s)
        if data.get("ok") is False:
            raise TunnelError(data.get("error") or "网关 ping 返回失败")
        return data

    def exec_cmd(
        self,
        cmd: str,
        timeout_s: float = 25.0,
        stdin_bytes: Optional[bytes] = None,
        binary_stdout: bool = False,
    ) -> Tuple[int, str, str, bytes]:
        req_body: Dict[str, Any] = {
            "cmd": cmd,
            "timeout_s": float(timeout_s),
            "stdin_b64": base64.b64encode(stdin_bytes).decode("ascii") if stdin_bytes is not None else None,
            "binary_stdout": bool(binary_stdout),
        }
        http_timeout = max(float(timeout_s) + 12.0, 15.0)
        data = self._request_json("POST", "/api/gw/exec", payload=req_body, timeout_s=http_timeout)
        if data.get("ok") is False:
            raise TunnelError(data.get("error") or "远端命令执行失败")
        rc = int(data.get("rc", -1))
        stdout_str = str(data.get("stdout") or "")
        stderr_str = str(data.get("stderr") or "")
        stdout_bytes = b""
        if binary_stdout:
            b64 = data.get("stdout_b64")
            if isinstance(b64, str) and b64:
                try:
                    stdout_bytes = base64.b64decode(b64)
                except Exception as exc:
                    raise TunnelError(f"解码二进制输出失败: {exc}") from exc
            else:
                stdout_bytes = stdout_str.encode("utf-8", errors="replace")
        return rc, stdout_str, stderr_str, stdout_bytes

    # ---------- 2. 长任务启停与 SSE 日志流 ----------
    def task_start(
        self,
        cmd: str,
        task_id: Optional[str] = None,
        timeout_s: float = 12.0,
    ) -> Dict[str, Any]:
        data = self._request_json(
            "POST",
            "/api/gw/task/start",
            payload={"cmd": cmd, "task_id": task_id},
            timeout_s=timeout_s,
        )
        if data.get("ok") is False:
            raise TunnelError(data.get("error") or "启动远端任务失败")
        return data

    def task_stop(
        self,
        task_id: Optional[str] = None,
        kill_cmd: Optional[str] = None,
        force: bool = True,
        timeout_s: float = 15.0,
    ) -> Dict[str, Any]:
        """最高优先级停止：使用独立连接，不受 RC keep-alive 锁影响。"""
        return self._request_json(
            "POST",
            "/api/gw/task/stop",
            payload={"task_id": task_id, "kill_cmd": kill_cmd, "force": bool(force)},
            timeout_s=timeout_s,
        )

    def task_stream(
        self,
        task_id: str,
        stop_event: threading.Event,
        on_line: Callable[[str], None],
        on_exit: Optional[Callable[[int], None]] = None,
        on_conn: Optional[Callable[[Optional[http.client.HTTPConnection]], None]] = None,
        read_timeout_s: float = 15.0,
        max_reconnects: int = 3,
    ) -> Optional[int]:
        """订阅 /api/gw/task/stream SSE 日志流，支持断线重连并跳过已消费重放行。"""
        seen_lines = 0
        reconnects = 0

        while not stop_event.is_set():
            conn = self._new_conn(timeout_s=read_timeout_s)
            if on_conn is not None:
                on_conn(conn)
            try:
                query = {"task_id": task_id}
                if self.token:
                    query["token"] = self.token
                path = self._full_path("/api/gw/task/stream", query)
                headers = self._auth_headers({
                    "Accept": "text/event-stream",
                    "Cache-Control": "no-cache",
                    "Connection": "close",
                })
                conn.request("GET", path, headers=headers)
                self._enable_nodelay(conn)
                resp = conn.getresponse()
                if resp.status != 200:
                    raw = resp.read(512)
                    self._parse_json_response(resp.status, raw, "/api/gw/task/stream")

                event_name = "message"
                data_parts: List[str] = []
                stream_line_idx = 0

                while not stop_event.is_set():
                    raw_line = resp.readline()
                    if not raw_line:
                        break
                    line = raw_line.decode("utf-8", errors="replace").rstrip("\r\n")
                    if line == "":
                        if data_parts:
                            payload_str = "\n".join(data_parts)
                            ev = event_name
                            event_name = "message"
                            data_parts = []
                            if ev == "line":
                                stream_line_idx += 1
                                if stream_line_idx <= seen_lines:
                                    continue
                                seen_lines = stream_line_idx
                                text_line = payload_str
                                try:
                                    obj = json.loads(payload_str)
                                    if isinstance(obj, dict) and "line" in obj:
                                        text_line = str(obj["line"])
                                except ValueError:
                                    pass
                                on_line(text_line)
                            elif ev == "exit":
                                exit_rc = 0
                                try:
                                    obj = json.loads(payload_str)
                                    if isinstance(obj, dict) and "rc" in obj:
                                        exit_rc = int(obj["rc"])
                                except (ValueError, TypeError):
                                    pass
                                if on_exit is not None:
                                    on_exit(exit_rc)
                                return exit_rc
                        else:
                            event_name = "message"
                        continue

                    if line.startswith(":"):
                        # keepalive 注释行
                        continue
                    if line.startswith("event:"):
                        event_name = line[6:].strip() or "message"
                    elif line.startswith("data:"):
                        val = line[5:]
                        if val.startswith(" "):
                            val = val[1:]
                        data_parts.append(val)
            except TunnelError:
                raise
            except (OSError, http.client.HTTPException):
                if stop_event.is_set():
                    return None
                reconnects += 1
                if reconnects > max_reconnects:
                    raise
                if stop_event.wait(0.5):
                    return None
                continue
            finally:
                if on_conn is not None:
                    on_conn(None)
                try:
                    conn.close()
                except OSError:
                    pass

            if stop_event.is_set():
                return None
            # 流在收到 exit 前意外 EOF，尝试短间隔重连一次确认退出码
            reconnects += 1
            if reconnects > max_reconnects:
                return None
            if stop_event.wait(0.4):
                return None
        return None

    # ---------- 3. 低延迟遥控通道 (/api/gw/rc) ----------
    def _close_rc_conn_unlocked(self) -> None:
        conn = self._rc_conn
        self._rc_conn = None
        _abort_connection(conn)

    def close_rc_connection(self) -> None:
        """强制关闭本地持久 RC 连接（即使当前正在阻塞等待响应）。"""
        conn = self._rc_conn
        self._rc_conn = None
        _abort_connection(conn)

    def rc_send(
        self,
        udp_port: int,
        payload: Dict[str, Any],
        timeout_s: float = 1.5,
        use_persistent: bool = True,
    ) -> Dict[str, Any]:
        """发送单帧 RC 控制包并取回最新车端遥测。"""
        body_bytes = json.dumps(
            {"udp_port": int(udp_port), "payload": payload},
            separators=(",", ":"),
            ensure_ascii=False,
        ).encode("utf-8")
        path = self._full_path("/api/gw/rc")

        if not use_persistent:
            # 急停/中性突发使用独立短超时连接，绝不等待 _rc_lock
            return self._request_json(
                "POST",
                "/api/gw/rc",
                payload={"udp_port": int(udp_port), "payload": payload},
                timeout_s=timeout_s,
            )

        headers = self._auth_headers({
            "Content-Type": "application/json; charset=utf-8",
            "Content-Length": str(len(body_bytes)),
            "Connection": "keep-alive",
        })
        with self._rc_lock:
            last_exc: Optional[Exception] = None
            for attempt in range(2):
                conn = self._rc_conn
                if conn is None:
                    conn = self._new_conn(timeout_s=timeout_s)
                    self._rc_conn = conn
                else:
                    conn.timeout = timeout_s
                    if getattr(conn, "sock", None) is not None:
                        try:
                            conn.sock.settimeout(timeout_s)
                        except OSError:
                            pass
                try:
                    conn.request("POST", path, body=body_bytes, headers=headers)
                    self._enable_nodelay(conn)
                    resp = conn.getresponse()
                    raw = resp.read()
                    status = resp.status
                    if resp.will_close:
                        self._close_rc_conn_unlocked()
                    return self._parse_json_response(status, raw, "/api/gw/rc")
                except TunnelError:
                    self._close_rc_conn_unlocked()
                    raise
                except (OSError, http.client.HTTPException) as exc:
                    last_exc = exc
                    self._close_rc_conn_unlocked()
                    if attempt == 0:
                        continue
            raise TunnelError(f"隧道 RC 控制请求失败: {last_exc}")

    def rc_close(self, udp_port: int, timeout_s: float = 1.5) -> None:
        self.close_rc_connection()
        try:
            self._request_json("POST", "/api/gw/rc/close", payload={"udp_port": int(udp_port)}, timeout_s=timeout_s)
        except Exception:
            pass

    def open_rc_ws(self, udp_port: int = 5005, timeout_s: float = 5.0) -> TunnelRcWebSocket:
        """直连并执行 RFC 6455 Upgrade 握手，打开 /api/gw/rc_ws 全双工通道。"""
        query: Dict[str, Any] = {"udp_port": int(udp_port)}
        if self.token:
            query["token"] = self.token
        path = self._full_path("/api/gw/rc_ws", query)

        default_port = 443 if self.scheme == "https" else 80
        host_fmt = f"[{self.host}]" if ":" in self.host else self.host
        host_hdr = host_fmt if self.port == default_port else f"{host_fmt}:{self.port}"

        sec_key = base64.b64encode(os.urandom(16)).decode("ascii")
        expected_accept = base64.b64encode(
            hashlib.sha1((sec_key + WS_GUID).encode("ascii")).digest()
        ).decode("ascii")

        raw_sock: Optional[socket.socket] = None
        sock: Optional[socket.socket] = None
        try:
            raw_sock = socket.create_connection((self.host, self.port), timeout=timeout_s)
            try:
                raw_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
            if self.scheme == "https":
                assert self._ssl_ctx is not None
                sock = self._ssl_ctx.wrap_socket(raw_sock, server_hostname=self.host)
                try:
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except OSError:
                    pass
            else:
                sock = raw_sock

            req_lines = [
                f"GET {path} HTTP/1.1",
                f"Host: {host_hdr}",
                "Upgrade: websocket",
                "Connection: Upgrade",
                f"Sec-WebSocket-Key: {sec_key}",
                "Sec-WebSocket-Version: 13",
            ]
            if self.token:
                req_lines.append(f"X-Gateway-Token: {self.token}")
            req_bytes = ("\r\n".join(req_lines) + "\r\n\r\n").encode("ascii")
            sock.sendall(req_bytes)

            buf = bytearray()
            marker = b"\r\n\r\n"
            while marker not in buf:
                chunk = sock.recv(4096)
                if not chunk:
                    raise TunnelError("WebSocket 握手对端提前关闭")
                buf.extend(chunk)
                if len(buf) > 16384:
                    raise TunnelError("WebSocket 握手响应头过大")

            hdr_end = buf.index(marker)
            hdr_bytes = bytes(buf[:hdr_end])
            leftover = bytes(buf[hdr_end + 4:])

            lines = hdr_bytes.decode("latin-1", errors="replace").split("\r\n")
            status_line = lines[0] if lines else ""
            parts = status_line.split(" ", 2)
            status_code = int(parts[1]) if len(parts) >= 2 and parts[1].isdigit() else 0
            headers: Dict[str, str] = {}
            for ln in lines[1:]:
                if ":" in ln:
                    k, v = ln.split(":", 1)
                    headers[k.strip().lower()] = v.strip()

            if status_code != 101:
                raise TunnelError(
                    f"WebSocket Upgrade 被拒绝 (HTTP {status_code}): {status_line}",
                    status_code=status_code,
                )
            if headers.get("upgrade", "").lower() != "websocket":
                raise TunnelError("WebSocket Upgrade 响应缺少 Upgrade: websocket", status_code=status_code)
            if headers.get("sec-websocket-accept", "") != expected_accept:
                raise TunnelError("WebSocket Sec-WebSocket-Accept 校验不匹配", status_code=status_code)

            ws = TunnelRcWebSocket(sock, initial_buf=leftover)
            sock = None
            raw_sock = None
            return ws
        except TunnelError:
            raise
        except OSError as exc:
            raise TunnelError(f"WebSocket 连接失败: {exc}") from exc
        finally:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
            elif raw_sock is not None:
                try:
                    raw_sock.close()
                except OSError:
                    pass

    # ---------- 4. MJPEG 视频流 (/api/gw/video) ----------
    def iter_video_frames(
        self,
        tcp_port: int = 5006,
        fps: Optional[int] = None,
        video_token: str = "",
        stop_event: Optional[threading.Event] = None,
        on_conn: Optional[Callable[[Optional[http.client.HTTPConnection]], None]] = None,
        read_timeout_s: float = 10.0,
    ) -> Iterator[bytes]:
        """连接 /api/gw/video 并逐帧产出完整 JPEG bytes。"""
        eff_fps = max(1, min(30, int(self.fps if fps is None else fps)))
        query: Dict[str, Any] = {
            "tcp_port": int(tcp_port),
            "fps": eff_fps,
        }
        if video_token is not None:
            query["video_token"] = video_token
            query["rc_token"] = video_token
        if self.token:
            query["token"] = self.token
        path = self._full_path("/api/gw/video", query)

        conn = self._new_conn(timeout_s=read_timeout_s)
        if on_conn is not None:
            on_conn(conn)
        try:
            headers = self._auth_headers({
                "Accept": "multipart/x-mixed-replace",
                "Cache-Control": "no-cache",
                "Connection": "close",
            })
            conn.request("GET", path, headers=headers)
            self._enable_nodelay(conn)
            resp = conn.getresponse()
            if resp.status != 200:
                raw = resp.read(512)
                self._parse_json_response(resp.status, raw, "/api/gw/video")

            boundary = _extract_boundary(resp.getheader("Content-Type", ""))
            marker = b"--" + boundary
            end_marker = marker + b"--"
            at_boundary = False

            while stop_event is None or not stop_event.is_set():
                # 1. 查找边界行
                if not at_boundary:
                    line = resp.readline()
                    if not line:
                        break
                    stripped = line.strip()
                    if stripped == end_marker:
                        break
                    if stripped != marker:
                        continue
                at_boundary = False

                # 2. 解析分片头
                content_length: Optional[int] = None
                while stop_event is None or not stop_event.is_set():
                    hline = resp.readline()
                    if not hline:
                        return
                    if hline in (b"\r\n", b"\n"):
                        break
                    hstr = hline.decode("latin-1", errors="ignore")
                    if ":" in hstr:
                        k, v = hstr.split(":", 1)
                        if k.strip().lower() == "content-length":
                            try:
                                content_length = int(v.strip())
                            except ValueError:
                                content_length = None

                # 3. 读取 JPEG 载荷
                if content_length is not None:
                    if content_length < 1 or content_length > VIDEO_MAX_FRAME_BYTES:
                        raise TunnelError(f"视频帧大小越界: {content_length}")
                    payload = _read_exact(resp, content_length)
                    yield payload
                else:
                    # 兜底：无 Content-Length 时按边界扫描，保留下一帧边界状态
                    buf = bytearray()
                    hit_end = False
                    while stop_event is None or not stop_event.is_set():
                        chunk_line = resp.readline()
                        if not chunk_line:
                            hit_end = True
                            break
                        s_line = chunk_line.strip()
                        if s_line in (marker, end_marker):
                            if buf.endswith(b"\r\n"):
                                del buf[-2:]
                            elif buf.endswith(b"\n"):
                                del buf[-1:]
                            if buf:
                                yield bytes(buf)
                            if s_line == end_marker:
                                hit_end = True
                            else:
                                at_boundary = True
                            break
                        buf.extend(chunk_line)
                        if len(buf) > VIDEO_MAX_FRAME_BYTES:
                            raise TunnelError("无 Content-Length 视频帧超限")
                    if hit_end:
                        break
        finally:
            if on_conn is not None:
                on_conn(None)
            try:
                conn.close()
            except OSError:
                pass

    # ---------- 5. /dev/shm 预览图单帧读取 ----------
    def fetch_shm_preview(
        self,
        shm_path: str = "/dev/shm/rc2026_preview.jpg",
        timeout_s: float = 3.0,
    ) -> Optional[bytes]:
        query: Dict[str, Any] = {"path": shm_path}
        if self.token:
            query["token"] = self.token
        path = self._full_path("/api/gw/shm_preview", query)
        conn = self._new_conn(timeout_s=timeout_s)
        try:
            conn.request("GET", path, headers=self._auth_headers({"Connection": "close"}))
            resp = conn.getresponse()
            raw = resp.read()
            if resp.status == 200 and raw:
                return raw
            if resp.status in (204, 404):
                return None
            self._parse_json_response(resp.status, raw, "/api/gw/shm_preview")
            return None
        except (OSError, http.client.HTTPException):
            return None
        finally:
            try:
                conn.close()
            except OSError:
                pass
