import http.client
import json
import sys
import threading
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import arm_api  # noqa: E402
from core import mirror, procs  # noqa: E402

ORIGIN = "https://screen.example"
PASSWORD = "ひみつ pass"


@pytest.fixture
def call(tmp_path, monkeypatch):
    """Ask a running API (fake arms) and get (status code, JSON body, headers)."""
    monkeypatch.setenv("EASY_LEROBOT_WEB_DEMO", "1")
    monkeypatch.setattr(procs, "STATE_DIR", tmp_path / "procs")
    monkeypatch.setattr(mirror, "MIRROR_LOG", tmp_path / "mirror.log")
    monkeypatch.setattr(arm_api, "LEASE_S", 2.0)
    arm = arm_api.Arm(test=True)
    arm.check()
    server = arm_api.make_server(arm, PASSWORD, {ORIGIN}, 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=arm.watch, daemon=True).start()

    def _call(method, path, body=None, session="a", password=PASSWORD, origin=ORIGIN):
        conn = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=10)
        token = arm_api._percent(password).decode()
        headers = {"Authorization": f"Bearer {token}", "X-Session": session, "Origin": origin}
        conn.request(method, path, json.dumps(body) if body is not None else None, headers)
        reply = conn.getresponse()
        data = reply.read()
        conn.close()
        return reply.status, json.loads(data) if data else None, reply.headers

    _call.arm = arm
    yield _call
    arm.close()
    server.shutdown()
    server.server_close()


def wait_state(call, wanted, hold=True, timeout_s=10.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        status = call("GET", f"/api/status{'?hold=1' if hold else ''}")[1]
        if status["mirror"] == wanted:
            return status
        time.sleep(0.1)
    raise AssertionError(f"never became {wanted}: {status}")


def test_mirror_starts_and_stops(call):
    assert wait_state(call, "stopped")["leaderConnected"]
    assert call("POST", "/api/mirror/start")[0] == 200
    assert wait_state(call, "running")["mine"]
    assert call("POST", "/api/mirror/start")[0] == 409  # already running
    assert call("POST", "/api/torque", {"on": False})[0] == 409  # would drop the moving arm
    code, status, _ = call("POST", "/api/mirror/stop")
    assert code == 200 and status["mirror"] == "stopped"
    assert not procs.running("mirror")


def test_mirror_can_be_stopped_right_after_the_start(call):
    call("POST", "/api/mirror/start")
    assert call("POST", "/api/mirror/stop")[1]["mirror"] == "stopped"
    assert not procs.running("mirror")


def test_mirror_keeps_running_while_its_screen_asks_and_stops_when_it_is_gone(call):
    call("POST", "/api/mirror/start")
    wait_state(call, "running")
    until = time.monotonic() + 3.0  # longer than the lease
    while time.monotonic() < until:
        assert call("GET", "/api/status?hold=1")[1]["mirror"] == "running"
        time.sleep(0.2)
    # Other screens, and the same person on another page, do not keep it running.
    deadline = time.monotonic() + 8.0
    while procs.running("mirror") and time.monotonic() < deadline:
        call("GET", "/api/status?hold=1", session="b")
        call("GET", "/api/status")
        time.sleep(0.2)
    status = call("GET", "/api/status")[1]
    assert status["mirror"] == "stopped"
    assert "通信が切れた" in status["message"]


def test_another_screen_can_stop_the_mirror(call):
    call("POST", "/api/mirror/start", session="a")
    assert not call("GET", "/api/status", session="b")[1]["mine"]
    assert call("POST", "/api/mirror/stop", session="b")[1]["mirror"] == "stopped"


def test_closing_the_api_stops_its_mirror(call):
    call("POST", "/api/mirror/start")
    call.arm.close()
    assert not procs.running("mirror")


def test_torque_switch(call):
    assert call("POST", "/api/torque", {"on": True})[1]["torqueOn"] is True
    assert call("POST", "/api/torque", {"on": False})[1]["torqueOn"] is False
    assert call("POST", "/api/torque", {"on": "yes"})[0] == 400


def test_wrong_password_or_unknown_site_cannot_operate(call):
    assert call("POST", "/api/mirror/start", password="wrong")[0] == 401
    assert call("POST", "/api/mirror/start", password="")[0] == 401
    code, _, headers = call("POST", "/api/mirror/start", origin="https://evil.example")
    assert code == 403 and headers["Access-Control-Allow-Origin"] is None
    assert not procs.running("mirror")
    code, _, headers = call("OPTIONS", "/api/status")
    assert code == 204 and headers["Access-Control-Allow-Origin"] == ORIGIN
