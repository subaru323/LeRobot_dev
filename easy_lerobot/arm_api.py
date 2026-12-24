"""Lets the React screen (frontend/) start and stop the mirror on the machine the arms are plugged into.

From easy_lerobot/:
    uv run python arm_api.py          # arms connected to this machine
    uv run python arm_api.py --demo   # no arms: fake ports, motors and mirror

It listens on this machine only (127.0.0.1:8600). To reach it from a phone, put HTTPS in front of it
inside the tailnet (`tailscale serve --bg 8600`); never publish it to the internet.

Every request needs the password in .streamlit/secrets.toml (app_password), the same one as the
Streamlit app. The mirror started here is tied to the screen that started it: when that screen stops
asking for the status with ?hold=1 (page left, phone locked, network gone), the mirror is stopped
after LEASE_S seconds.
"""

import argparse
import hmac
import json
import os
import signal
import sys
import threading
import time
import tomllib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from core import align, mirror, procs
from core.hardware import arm_ports, present_ports
from core.ui import test_mode

APP_DIR = Path(__file__).resolve().parent
SECRETS = APP_DIR / ".streamlit" / "secrets.toml"
EXAMPLE_PASSWORD = "change-me"  # shipped in secrets.toml.example
DEFAULT_ORIGINS = "https://easy-lerobot.vercel.app"
LEASE_S = 5.0
WATCH_S = 0.5
MAX_BODY = 1024


class Refused(Exception):
    """The request is understood but cannot be done now; the text is shown to the user."""


class Arm:
    """The mirror and the follower's torque, driven by one request at a time."""

    def __init__(self, test: bool):
        self.test = test
        self.lock = threading.Lock()  # held while the serial ports or the mirror process are being changed
        self.closed = threading.Event()
        self.ports = ("", "")
        self.connected = (False, False)
        self.torque: bool | None = None  # None: not read since the last change
        self.fake_torque = False
        self.stopping = False
        self.owner: str | None = None  # screen that started the running mirror
        self.lease_until = 0.0
        self.message = ""
        self.started_here = False

    # --- called by requests -------------------------------------------------
    def status(self, session: str, hold: bool) -> dict:
        if hold and session and session == self.owner:
            self.lease_until = time.monotonic() + LEASE_S
        running = procs.running("mirror")
        leader, follower = self.connected
        if self.stopping:
            state = "stopping"
        elif running:
            state = "running" if mirror.tracking() else "starting"
        elif self.started_here and procs.failed("mirror"):
            state = "error"
        elif not (leader and follower):
            state = "disconnected"
        else:
            state = "stopped"
        message = mirror.error_message(*self.ports) if state == "error" else self.message
        return {
            "leaderConnected": leader,
            "followerConnected": follower,
            "mirror": state,
            "mine": running and session == self.owner,
            "recordBusy": procs.running("record"),
            "torqueOn": running or bool(self.torque),
            "message": message,
            "test": self.test,
        }

    def start(self, session: str) -> None:
        if not session:
            raise Refused("画面を開き直してください。")
        with self._exclusive():
            self._require_idle()
            if not all(self.connected):
                raise Refused("リーダーとフォロワーの USB と電源をつないでください。")
            self.message = ""
            self.torque = None
            self.owner = session
            self.lease_until = time.monotonic() + LEASE_S
            self.started_here = True
            mirror.start(*self.ports, self.test)

    def stop(self, reason: str = "") -> None:
        """Stop the mirror whoever started it: anyone who sees it moving may stop it."""
        self.stopping = True
        try:
            with self.lock:
                self._stop_locked(reason)
        finally:
            self.stopping = False

    def set_torque(self, on: bool) -> None:
        with self._exclusive():
            self._require_idle()
            if not self.connected[1]:
                raise Refused("フォロワーの USB と電源をつないでください。")
            self.message = ""
            if self.test:
                self.fake_torque = self.torque = on
                return
            if on:
                # Every use of the follower's servos starts by moving it slowly to the leader pose (core/align.py).
                if not self.connected[0]:
                    raise Refused("リーダーの USB と電源をつないでください。")
                ok, message = align.align_follower(*self.ports)
                if not ok:
                    self.torque = None
                    raise Refused(message)
            result = mirror.follower_torque("on" if on else "off", self.ports[1])
            self._keep_torque(result)
            if not result["ok"]:
                raise Refused(f"トルクを切り替えられませんでした: {result['errors']}")

    # --- background ---------------------------------------------------------
    def watch(self) -> None:
        while not self.closed.wait(WATCH_S):
            try:
                self.check()
            except Exception as e:  # the watch must go on, or an abandoned mirror would never stop
                print(f"watch: {e!r}", file=sys.stderr, flush=True)

    def check(self) -> None:
        """Stop an abandoned mirror, and look at the arms while nothing uses them."""
        if self.owner is not None and time.monotonic() > self.lease_until:
            if procs.running("mirror"):
                self.stop("操作していた画面との通信が切れたため、ミラーを止めました。")
            else:
                self.owner = None
        if not self.lock.acquire(blocking=False):
            return
        try:
            busy = procs.running_name() is not None
            self.ports = arm_ports(allow_detect=not busy)
            present = present_ports()
            self.connected = (self.ports[0] in present, self.ports[1] in present)
            if busy:
                self.torque = None
            elif not self.connected[1]:
                self.torque = None
            elif self.torque is None:
                if self.test:
                    self.torque = self.fake_torque
                else:
                    self._keep_torque(mirror.follower_torque("status", self.ports[1]))
        finally:
            self.lock.release()

    def close(self) -> None:
        """Leave no mirror behind that was started from here: nobody could stop it any more."""
        self.closed.set()
        if self.owner is not None:
            self.stop()

    # --- helpers ------------------------------------------------------------
    def _exclusive(self):
        return _Exclusive(self.lock)

    def _require_idle(self) -> None:
        busy = procs.running_name()
        if busy == "mirror":
            raise Refused("ミラーはもう動いています。")
        if busy == "record":
            raise Refused("録画中です。録画を終えてから操作してください。")

    def _stop_locked(self, reason: str) -> None:
        if not procs.running("mirror"):
            return
        procs.stop("mirror", wait_s=5.0)  # mirror_leader cleans up as on Ctrl+C
        if procs.running("mirror"):
            raise Refused("ミラーを止められませんでした。アームの電源を切ってください。")
        self.owner = None
        self.torque = None
        self.fake_torque = True  # mirror_leader leaves the follower holding its pose
        self.message = reason

    def _keep_torque(self, result: dict) -> None:
        self.torque = bool(result["torque"]) and all(result["torque"].values())


class _Exclusive:
    """The lock, or Refused when another operation keeps it for long (aligning the follower)."""

    def __init__(self, lock: threading.Lock):
        self.lock = lock

    def __enter__(self):
        if not self.lock.acquire(timeout=3.0):
            raise Refused("ほかの操作をしています。終わってから、もう一度押してください。")

    def __exit__(self, *exc):
        self.lock.release()


def make_server(arm: Arm, password: str, origins: set[str], port: int) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        timeout = 10  # seconds a client may keep a connection without sending

        def do_OPTIONS(self):
            self._reply(204)

        def do_GET(self):
            url = urlsplit(self.path)
            if url.path != "/api/status":
                return self._reply(404, {"message": "not found"})
            if self._allowed():
                hold = parse_qs(url.query).get("hold") == ["1"]
                self._reply(200, arm.status(self._session(), hold))

        def do_POST(self):
            if not self._allowed():
                return
            try:
                if self.path == "/api/mirror/start":
                    arm.start(self._session())
                elif self.path == "/api/mirror/stop":
                    arm.stop()
                elif self.path == "/api/torque":
                    on = self._body().get("on")
                    if not isinstance(on, bool):
                        return self._reply(400, {"message": "bad request"})
                    arm.set_torque(on)
                else:
                    return self._reply(404, {"message": "not found"})
            except Refused as e:
                return self._reply(409, {"message": str(e)})
            except ValueError:
                return self._reply(400, {"message": "bad request"})
            self._reply(200, arm.status(self._session(), False))

        def _session(self) -> str:
            return self.headers.get("X-Session", "")[:64]

        def _body(self) -> dict:
            length = int(self.headers.get("Content-Length") or 0)
            if not 0 <= length <= MAX_BODY:
                raise ValueError("body too large")
            body = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("not an object")
            return body

        def _allowed(self) -> bool:
            origin = self.headers.get("Origin")
            if origin is not None and origin not in origins:
                self._reply(403, {"message": "この画面からは操作できません。"})
                return False
            given = self.headers.get("Authorization", "").removeprefix("Bearer ")
            # HTTP headers arrive as latin-1; the screen sends the password percent-encoded.
            if hmac.compare_digest(given.encode("latin-1", "replace"), _percent(password)):
                return True
            time.sleep(1.0)  # slows down guessing
            self._reply(401, {"message": "パスワードが違います。"})
            return False

        def _reply(self, code: int, body: dict | None = None) -> None:
            data = b"" if body is None else json.dumps(body, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            origin = self.headers.get("Origin")
            if origin in origins:
                self.send_header("Access-Control-Allow-Origin", origin)
                self.send_header("Access-Control-Allow-Headers", "Authorization, Content-Type, X-Session")
                self.send_header("Access-Control-Allow-Methods", "GET, POST")
                self.send_header("Access-Control-Allow-Private-Network", "true")
                self.send_header("Access-Control-Max-Age", "600")
            self.send_header("Vary", "Origin")
            self.send_header("Cache-Control", "no-store")
            if body is not None:
                self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, format, *args):
            if self.command != "GET" and self.command != "OPTIONS":  # the status is asked for every second
                super().log_message(format, *args)

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    return server


def _percent(text: str) -> bytes:
    """Same result as encodeURIComponent() in the browser."""
    from urllib.parse import quote

    return quote(text, safe="!~*'()").encode("ascii")


def read_password() -> str:
    try:
        password = str(tomllib.loads(SECRETS.read_text(encoding="utf-8"))["app_password"])
    except (FileNotFoundError, KeyError, tomllib.TOMLDecodeError):
        password = ""
    if not password.strip() or password == EXAMPLE_PASSWORD:
        sys.exit(f"{SECRETS} に app_password を書いてください（見本の値のままでは使えません）。")
    return password


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--demo", action="store_true", help="No arms: fake ports, motors and mirror")
    parser.add_argument("--port", type=int, default=8600)
    args = parser.parse_args()
    if args.demo:
        os.environ["EASY_LEROBOT_WEB_DEMO"] = "1"  # forces test mode (core/ui.py)
    origins = set(os.environ.get("EASY_LEROBOT_ORIGINS", DEFAULT_ORIGINS).split())

    arm = Arm(test=test_mode())
    server = make_server(arm, read_password(), origins, args.port)
    threading.Thread(target=arm.watch, daemon=True).start()

    def quit_(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, quit_)
    print(f"arm_api: http://127.0.0.1:{args.port}{'  (demo, no arms)' if arm.test else ''}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        arm.close()
        server.server_close()


if __name__ == "__main__":
    main()
