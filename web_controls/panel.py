"""Thin operator-console frontend: static assets and an authenticated API proxy.

Robot clients, leases and agent workers live in web_controls.service, a separate
persistent process. Restarting or opening this frontend cannot acquire a lease.
"""

import argparse
import http.client
import json
import secrets
import subprocess
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parents[1]
ASSETS = Path(__file__).with_name("arm_panel")
STATIC_FILES = {
    "panel.css",
    "panel.js",
    "waypoints.js",
    "waypoints.css",
    "touch.js",
    "touch.css",
    "voice.js",
}


class Backend:
    def __init__(self, descriptor):
        self.descriptor = descriptor

    def connection(self):
        value = json.loads(self.descriptor.read_text())
        url = urlsplit(value["url"])
        if url.scheme != "http" or url.hostname != "127.0.0.1" or not url.port:
            raise ValueError("The control service must use a loopback address")
        return http.client.HTTPConnection(url.hostname, url.port, timeout=240), value[
            "token"
        ]

    def health(self):
        connection, token = self.connection()
        try:
            connection.request(
                "GET", "/health", headers={"X-Operator-Service-Token": token}
            )
            response = connection.getresponse()
            if response.status != 200:
                raise RuntimeError("Control service unavailable")
            return json.loads(response.read())
        finally:
            connection.close()


def ensure_backend(args, descriptor):
    backend = Backend(descriptor)
    try:
        health = backend.health()
        if health["target"] != args.target:
            raise RuntimeError(
                "Control service target differs from the requested frontend target"
            )
        return backend
    except (OSError, ValueError, http.client.HTTPException):
        if not args.wrist_control:
            return backend  # The thin frontend can still display an offline service.
    command = [
        sys.executable,
        "-m",
        "web_controls.service",
        "--target",
        args.target,
        "--port",
        str(args.service_port),
        "--descriptor",
        str(descriptor),
    ]
    for option in (
        "station",
        "media_server",
        "camera",
        "session",
        "survey",
        "voice_model",
    ):
        value = getattr(args, option, None)
        if value:
            command.extend(["--" + option.replace("_", "-"), str(value)])
    descriptor.parent.mkdir(parents=True, exist_ok=True)
    log_path = descriptor.with_suffix(".log")
    with log_path.open("ab") as log:
        process = subprocess.Popen(
            command,
            cwd=ROOT,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"Control service did not start. See {log_path}")
        try:
            health = backend.health()
            if health["target"] == args.target:
                return backend
        except (OSError, ValueError, RuntimeError, http.client.HTTPException):
            pass
        time.sleep(0.15)
    raise RuntimeError(f"Control service startup timed out. See {log_path}")


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, data, mime="application/json"):
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Permissions-Policy", "microphone=(self), camera=()")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; style-src 'self'; img-src 'self' blob:; media-src 'self' blob:; frame-ancestors 'none'",
        )
        self.end_headers()
        self.wfile.write(data)

    def error(self, status, message):
        self.reply(status, json.dumps({"error": message}).encode())

    def allowed(self):
        if any(
            urlsplit(origin).netloc == self.headers.get("Host")
            for origin in getattr(self.server, "allowed_origins", ())
        ):
            return True
        destination = self.connection.getsockname()
        if not isinstance(destination, tuple) or not destination:
            return False
        address = destination[0]
        return self.headers.get("Host") == f"{address}:{self.server.server_port}"

    def proxy(self, method, body=None):
        connection = None
        try:
            connection, token = self.server.backend.connection()
            headers = {
                "X-Operator-Service-Token": token,
                "X-Session": self.headers.get("X-Session", ""),
            }
            for name in ("Content-Type", "Range"):
                if self.headers.get(name):
                    headers[name] = self.headers[name]
            connection.request(method, self.path, body=body, headers=headers)
            response = connection.getresponse()
            self.send_response(response.status)
            for name in (
                "Content-Type",
                "Content-Length",
                "Content-Range",
                "Accept-Ranges",
                "X-Frame-Id",
            ):
                if response.getheader(name) is not None:
                    self.send_header(name, response.getheader(name))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            while block := response.read(128 * 1024):
                self.wfile.write(block)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except (OSError, ValueError, http.client.HTTPException):
            self.error(
                503,
                "Control service unavailable. Reconnect the backend; this page can remain open.",
            )
        finally:
            if connection:
                connection.close()

    def do_GET(self):
        if not self.allowed():
            return self.error(403, "Use this console's local or LAN IP address.")
        path = self.path.split("?", 1)[0]
        try:
            if path in ("/", "/panel"):
                page = (
                    (ASSETS / "index.html")
                    .read_text()
                    .replace("__TOKEN__", self.server.token)
                )
                return self.reply(200, page.encode(), "text/html; charset=utf-8")
            if path.removeprefix("/") in STATIC_FILES:
                name = path.removeprefix("/")
                return self.reply(
                    200,
                    (ASSETS / name).read_bytes(),
                    "text/css" if name.endswith(".css") else "text/javascript",
                )
            if path in {
                "/api/state",
                "/api/camera",
                "/api/orchestration",
                "/health",
            } or path.startswith("/media/"):
                return self.proxy("GET")
            self.error(404, "Not found")
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self):
        if (
            not self.allowed()
            or self.headers.get("Origin") != f"http://{self.headers.get('Host', '')}"
        ):
            return self.error(403, "Use this console to send an action")
        if not secrets.compare_digest(
            self.headers.get("X-Panel-Token", ""), self.server.token
        ):
            return self.error(403, "Reload the console")
        session = self.headers.get("X-Session", "")
        if not 16 <= len(session) <= 80:
            return self.error(400, "Missing operator session")
        try:
            size = int(self.headers.get("Content-Length", "0"))
            limit = {
                "/api/action": 65536,
                "/api/voice/transcribe": 2 * 1024 * 1024,
            }.get(self.path, 0)
            if not 0 < size <= limit:
                raise ValueError("Invalid request")
            body = self.rfile.read(size)
            if self.path == "/api/action" and not isinstance(json.loads(body), dict):
                raise ValueError("Expected an action object")
            return self.proxy("POST", body)
        except ValueError as exc:
            self.error(409, str(exc))

    def log_message(self, *_):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8788)
    parser.add_argument(
        "--target", choices=["hardware", "simulation"], default="hardware"
    )
    parser.add_argument(
        "--wrist-control",
        choices=["hardware", "simulation"],
        help="Compatibility startup: ensure the independent control service is running",
    )
    parser.add_argument("--service-port", type=int)
    parser.add_argument("--descriptor", type=Path)
    parser.add_argument("--station")
    parser.add_argument("--media-server")
    parser.add_argument("--camera")
    parser.add_argument("--session")
    parser.add_argument("--survey", type=Path)
    parser.add_argument(
        "--voice-model", help="Transcription model used by the independent service"
    )
    parser.add_argument(
        "--public-url", help="Additional exact console origin for LAN hostname access"
    )
    args = parser.parse_args()
    if args.wrist_control:
        args.target = args.wrist_control
    args.service_port = args.service_port or (
        8793 if args.target == "hardware" else 8794
    )
    descriptor = (
        args.descriptor or ROOT / "runs" / f"operator-service-{args.target}.json"
    )
    backend = ensure_backend(args, descriptor)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    server.backend, server.token = backend, secrets.token_urlsafe(32)
    server.allowed_origins = {f"http://127.0.0.1:{args.port}"}
    if args.public_url:
        public = urlsplit(args.public_url)
        if (
            public.scheme != "http"
            or public.port != args.port
            or public.username
            or public.password
            or public.path not in ("", "/")
            or public.query
            or public.fragment
        ):
            parser.error(
                "--public-url must be an exact HTTP console address matching --port"
            )
        server.allowed_origins.add(f"http://{public.netloc}")
    print(f"Operator console: http://{args.host}:{server.server_port}/", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        # The independently running service retains station clients and agent
        # state. Browser heartbeat expiry safely releases abandoned manual control.
        server.server_close()


if __name__ == "__main__":
    main()
