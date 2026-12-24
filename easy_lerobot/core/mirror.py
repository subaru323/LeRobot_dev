"""How the app runs the mirror, shared by the Streamlit page and arm_api.py."""

import json
import subprocess
import sys
from pathlib import Path

from core import align, logs, procs

APP_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = APP_DIR.parent
MIRROR_SCRIPT = REPO_DIR / "dev_scripts" / "mirror_leader.py"
FAKE_MIRROR = APP_DIR / "core" / "fake_mirror.py"
MIRROR_LOG = logs.path("mirror")  # kept across runs and restarts (core/logs.py)
MIRRORING_LINE = "mirroring, Ctrl+C to stop"  # printed once the follower starts to track the leader
# Same as the "Mirror L -> F" launch config: joint 5 (wrist_roll) moves through the 4095/0 seam, so it is
# range-mapped and driven in speed mode (see docs/LOG.md P-004). --monitor-hz 0 prints one goal line per
# second instead of a carriage-return live display, which would grow the log as a single endless line.
# The follower is always moved slowly to the leader pose first (core/align.py).
MIRROR_OPTIONS = [
    *align.ALIGN_FLAGS,
    *align.JOINT5_FLAGS,
    "--vel-max", "3000", "--vel-kp", "6",
    "--monitor-hz", "0",
]


def start(leader_port: str, follower_port: str, test: bool) -> None:
    procs.start(
        "mirror",
        [str(FAKE_MIRROR)] if test else
        [str(MIRROR_SCRIPT), "--leader-port", leader_port, "--follower-port", follower_port, *MIRROR_OPTIONS],
        cwd=REPO_DIR,
        log_path=MIRROR_LOG,
    )


def tracking() -> bool:
    """True once the current run has finished aligning and follows the leader."""
    try:
        return MIRRORING_LINE in MIRROR_LOG.read_text(encoding="utf-8", errors="replace")
    except FileNotFoundError:
        return False


def follower_torque(action: str, follower_port: str) -> dict:
    """Run core.follower_torque in a separate process and return its JSON result."""
    try:
        proc = subprocess.run(
            [sys.executable, "-m", "core.follower_torque", action, "--port", follower_port],
            cwd=APP_DIR,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=15,
        )
    except subprocess.TimeoutExpired:
        return {"ok": False, "torque": {}, "errors": {"timeout": "no answer within 15 s"}}
    try:
        return json.loads(proc.stdout)
    except json.JSONDecodeError:
        return {"ok": False, "torque": {}, "errors": {"process": (proc.stderr or proc.stdout).strip()[-500:]}}


def error_message(leader_port: str, follower_port: str) -> str:
    """Turn the last line mirror_leader printed into a message for the user."""
    try:
        lines = [line.strip() for line in MIRROR_LOG.read_text(encoding="utf-8").splitlines() if line.strip()]
    except FileNotFoundError:
        lines = []
    last = lines[-1] if lines else ""
    # Windows quotes the port ('COM19'); Linux pyserial writes "could not open port /dev/ttyACM0: ...".
    if any(f in last for f in (f"'{leader_port}'", f"open {leader_port}", f"port {leader_port}:")):
        return f"リーダー（{leader_port}）に接続できませんでした。"
    if any(f in last for f in (f"'{follower_port}'", f"open {follower_port}", f"port {follower_port}:")):
        return f"フォロワー（{follower_port}）に接続できませんでした。"
    if last.startswith("no response from"):
        return f"応答しないモーターがあります: {last.removeprefix('no response from').strip()}"
    if "poses differ too much" in last:
        return "リーダーとフォロワーの姿勢が違いすぎます。同じ姿勢にしてから開始してください。"
    return f"ミラーが止まりました: {last}"
