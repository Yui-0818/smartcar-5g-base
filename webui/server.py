# -*- coding: utf-8 -*-
"""5G 智能车开源基座 WebUI 后端（纯标准库 HTTP + SSE，可插拔扩展路由）。"""

from __future__ import annotations

import argparse
import collections
import json
import mimetypes
import queue
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Deque, Dict, List
from urllib.parse import urlparse

from . import find_repo_root
from .car_bridge import CarBridge
from .config_manager import ConfigManager
from .plugin_extensions import WebUIExtensionRegistry, create_default_registry
from .rc_proxy import RcProxy


class LogHub:
    """线程安全环形日志缓冲 + SSE 广播器。"""

    def __init__(self, maxlen: int = 400) -> None:
        self._buf: Deque[str] = collections.deque(maxlen=maxlen)
        self._subs: List[queue.Queue[str]] = []
        self._lock = threading.Lock()

    def emit(self, line: str) -> None:
        ts = time.strftime("%H:%M:%S")
        entry = f"[{ts}] {line}"
        with self._lock:
            self._buf.append(entry)
            dead: List[queue.Queue[str]] = []
            for q in self._subs:
                try:
                    q.put_nowait(entry)
                except queue.Full:
                    dead.append(q)
            for q in dead:
                self._subs.remove(q)

    def history(self) -> List[str]:
        with self._lock:
            return list(self._buf)

    def subscribe(self) -> queue.Queue[str]:
        q: queue.Queue[str] = queue.Queue(maxsize=200)
        with self._lock:
            self._subs.append(q)
        return q

    def unsubscribe(self, q: queue.Queue[str]) -> None:
        with self._lock:
            if q in self._subs:
                self._subs.remove(q)


class AppContext:
    def __init__(self, repo_root: Path) -> None:
        self.repo_root = repo_root
        self.static_dir = Path(__file__).resolve().parent / "static"
        self.logs = LogHub()
        self.config_mgr = ConfigManager(repo_root)
        self.extensions: WebUIExtensionRegistry = create_default_registry()
        self.bridge = CarBridge(repo_root, self.logs.emit)
        self.rc_proxy = RcProxy(repo_root)


def make_handler(ctx: AppContext):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_json(self, payload: Dict[str, Any], status: int = 200) -> None:
            raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _read_json(self) -> Dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0") or "0")
            if length <= 0:
                return {}
            raw = self.rfile.read(length).decode("utf-8", errors="replace")
            return json.loads(raw) if raw.strip() else {}

        def _serve_static(self, rel_path: str) -> None:
            clean = rel_path.lstrip("/") or "index.html"
            target = (ctx.static_dir / clean).resolve()
            if not str(target).startswith(str(ctx.static_dir.resolve())) or not target.is_file():
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            mime, _ = mimetypes.guess_type(str(target))
            data = target.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", f"{mime or 'application/octet-stream'}; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            path = parsed.path

            if path == "/api/status":
                self._send_json(
                    {
                        "ok": True,
                        "repo_root": str(ctx.repo_root),
                        "bridge": ctx.bridge.status_snapshot(),
                        "extensions": {
                            "params": ctx.extensions.list_params(),
                            "actions": ctx.extensions.list_actions(),
                        },
                    }
                )
                return

            if path == "/api/config":
                self._send_json(
                    {
                        "ok": True,
                        "configs": ctx.config_mgr.load_all(),
                        "schema": ctx.config_mgr.get_schema(),
                        "custom_params": ctx.extensions.list_params(),
                    }
                )
                return

            if path == "/api/logs/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                q = ctx.logs.subscribe()
                try:
                    for item in ctx.logs.history():
                        self.wfile.write(f"data: {json.dumps(item, ensure_ascii=False)}\n\n".encode("utf-8"))
                    self.wfile.flush()
                    while True:
                        try:
                            line = q.get(timeout=15.0)
                            self.wfile.write(f"data: {json.dumps(line, ensure_ascii=False)}\n\n".encode("utf-8"))
                            self.wfile.flush()
                        except queue.Empty:
                            self.wfile.write(b": keepalive\n\n")
                            self.wfile.flush()
                except OSError:
                    pass
                finally:
                    ctx.logs.unsubscribe(q)
                return

            if path == "/api/video.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    last_seq = 0
                    while True:
                        last_seq, jpg = ctx.rc_proxy.wait_next_jpeg(last_seq, timeout_s=0.5)
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                            + jpg
                            + b"\r\n"
                        )
                        self.wfile.flush()
                except (OSError, BrokenPipeError):
                    pass
                return

            self._serve_static(path)

        def do_POST(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            path = parsed.path
            try:
                body = self._read_json()
            except Exception as exc:
                self._send_json({"ok": False, "error": f"无效 JSON: {exc}"}, status=400)
                return

            if path == "/api/health":
                self._send_json(ctx.bridge.query_health())
                return

            if path == "/api/link_mode":
                ok, msg = ctx.bridge.set_link_mode(
                    str(body.get("mode", "ssh")),
                    str(body.get("tunnel_url", "")),
                    str(body.get("tunnel_token", "")),
                )
                self._send_json({"ok": ok, "message": msg}, status=200 if ok else 400)
                return

            if path == "/api/config":
                if ctx.bridge.active_task is not None:
                    self._send_json({"ok": False, "message": "任务运行期间锁定配置保存"}, status=409)
                    return
                ok, msg, errors = ctx.config_mgr.save_all(body.get("configs", {}))
                self._send_json(
                    {"ok": ok, "message": msg, "errors": errors},
                    status=200 if ok else 400,
                )
                return

            if path == "/api/task/runner":
                ok, msg = ctx.bridge.start_runner(
                    run_mode=str(body.get("mode", "vision")),
                    perception=str(body.get("perception", "")),
                    mission=str(body.get("mission", "")),
                    controller=str(body.get("controller", "")),
                )
                self._send_json({"ok": ok, "message": msg}, status=200 if ok else 409)
                return

            if path == "/api/task/pwm_probe":
                ok, msg = ctx.bridge.start_pwm_probe(
                    pwm_from=int(body.get("from", 10200)),
                    pwm_to=int(body.get("to", 11600)),
                    step=int(body.get("step", 100)),
                )
                self._send_json({"ok": ok, "message": msg}, status=200 if ok else 409)
                return

            if path == "/api/task/remote":
                ok, msg = ctx.bridge.start_remote_control()
                self._send_json({"ok": ok, "message": msg}, status=200 if ok else 409)
                return

            if path == "/api/task/estop":
                ok, msg = ctx.bridge.emergency_stop()
                self._send_json({"ok": ok, "message": msg})
                return

            if path == "/api/build":
                ok, out = ctx.bridge.build_remote()
                self._send_json({"ok": ok, "output": out}, status=200 if ok else 500)
                return

            if path.startswith("/api/extensions/"):
                action_id = path.split("/api/extensions/", 1)[1].strip("/")
                try:
                    res = ctx.extensions.invoke_action(action_id, body)
                    self._send_json(res)
                except KeyError as exc:
                    self._send_json({"ok": False, "error": str(exc)}, status=404)
                except Exception as exc:
                    self._send_json({"ok": False, "error": str(exc)}, status=500)
                return

            self._send_json({"ok": False, "error": f"未知接口: {path}"}, status=404)

    return Handler


def build_server(host: str = "127.0.0.1", port: int = 8080, repo_root: Path | None = None) -> ThreadingHTTPServer:
    root = repo_root or find_repo_root()
    ctx = AppContext(root)
    return ThreadingHTTPServer((host, port), make_handler(ctx))


def main() -> None:
    parser = argparse.ArgumentParser(description="5G 智能车开源基座 WebUI 控制台")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    server = build_server(args.host, args.port)
    print(f"[WebUI] listening on http://{args.host}:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
