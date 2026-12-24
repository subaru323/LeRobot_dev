import streamlit as st

from core import align, mirror, procs
from core.hardware import arm_ports, present_ports
from core.help import help_button
from core.ui import test_mode, test_mode_badge

MOTOR_IDS = ["1", "2", "3", "4", "5", "6"]

test = test_mode()
LEADER_PORT, FOLLOWER_PORT = arm_ports()  # detected on the Pi; fixed COM ports on Windows


def follower_torque(action: str) -> dict:
    """Read or switch the follower's torque and return the JSON result of core.follower_torque."""
    if test:
        # Fake motors: remember the switch in the session instead of touching the bus.
        if action != "status":
            st.session_state["fake_torque"] = action == "on"
        on = st.session_state.get("fake_torque", False)
        return {"ok": True, "torque": {i: on for i in MOTOR_IDS}, "errors": {}}
    return mirror.follower_torque(action, FOLLOWER_PORT)


def refresh():
    result = follower_torque("status")
    st.session_state["torque_result"] = result
    st.session_state["torque_on"] = bool(result["torque"]) and all(result["torque"].values())


def on_toggle():
    if st.session_state["torque_on"] and not test:
        # Every use of the follower's servos starts by moving it slowly to the leader pose (core/align.py).
        with st.spinner("フォロワーをリーダーの姿勢にゆっくり合わせています…"):
            ok, message = align.align_follower(LEADER_PORT, FOLLOWER_PORT)
        if not ok:
            result = follower_torque("status")
            result["ok"] = False
            result.setdefault("errors", {})["align"] = message
            st.session_state["torque_result"] = result
            st.session_state["torque_on"] = bool(result["torque"]) and all(result["torque"].values())
            return
    result = follower_torque("on" if st.session_state["torque_on"] else "off")
    st.session_state["torque_result"] = result
    # Show what the motors actually report, not what the switch asked for.
    st.session_state["torque_on"] = bool(result["torque"]) and all(result["torque"].values())


def mirror_running() -> bool:
    return procs.running("mirror")


def start_mirror():
    st.session_state["mirror_started_here"] = True  # show this run's result, not an old one
    if test:
        st.session_state["fake_torque"] = True  # mirror_leader enables the follower's torque
    mirror.start(LEADER_PORT, FOLLOWER_PORT, test)


def stop_mirror():
    procs.stop("mirror", wait_s=5.0)  # mirror_leader cleans up as on Ctrl+C


def mirror_error_message() -> str:
    return mirror.error_message(LEADER_PORT, FOLLOWER_PORT)


def port_badge(role: str, port: str, present: bool):
    if present:
        st.badge(f"{role}  {port}", icon=":material/link:", color="green")
    else:
        st.badge(f"{role}  {port}  未接続", icon=":material/link_off:", color="gray")


# --- state -----------------------------------------------------------------
busy = procs.running_name()  # "mirror", "record" or None
running = busy is not None
ports = present_ports()
leader_ok = test or LEADER_PORT in ports
follower_ok = test or FOLLOWER_PORT in ports
if st.session_state.get("torque_result_test") != test:
    # Test mode was switched: the cached motor state belongs to the other mode.
    st.session_state.pop("torque_result", None)
    st.session_state["torque_result_test"] = test
if not running and follower_ok and "torque_result" not in st.session_state:
    refresh()  # the follower port is in use while mirroring or recording
if not follower_ok:
    st.session_state.pop("torque_result", None)
result = st.session_state.get("torque_result", {"ok": False, "torque": {}, "errors": {}})
torque_known = bool(result["torque"])

st.html(
    """
    <style>
    .block-container { padding-top: 3rem; padding-bottom: 1rem; max-width: 680px; }
    .st-key-mirror_start button, .st-key-mirror_stop button {
        height: 150px;
        border-radius: 24px;
        border: none;
        color: #fff;
        transition: filter .15s, transform .05s;
    }
    /* The stop button is the one that matters for safety: make it the biggest thing on screen. */
    .st-key-mirror_stop button { height: 250px; }
    /* !important: Streamlit's own hover / disabled backgrounds would win otherwise. */
    .st-key-mirror_start button, .st-key-mirror_start button:hover { background: #16a34a !important; }
    .st-key-mirror_stop button, .st-key-mirror_stop button:hover { background: #dc2626 !important; }
    .st-key-mirror_start button:hover, .st-key-mirror_stop button:hover { filter: brightness(1.08); color: #fff; }
    .st-key-mirror_start button:active, .st-key-mirror_stop button:active { transform: scale(.99); }
    .st-key-mirror_start button:disabled { background: #3f3f46 !important; color: #a1a1aa !important; }
    .st-key-mirror_start button p, .st-key-mirror_stop button p {
        font-size: 2rem;
        font-weight: 800;
        letter-spacing: .04em;
    }
    .st-key-mirror_stop button p { font-size: 2.8rem; }
    </style>
    """
)

# --- header ----------------------------------------------------------------
if st.button("戻る", icon=":material/arrow_back:", type="tertiary"):
    stop_mirror()  # never leave the arm mirroring on a page nobody is watching
    st.session_state["mirror_was_running"] = False
    st.session_state.pop("torque_result", None)
    st.switch_page("views/home.py")

with st.container(horizontal=True, vertical_alignment="center"):
    st.title("mirrorMODE")
    help_button("help_button_mirror")
with st.container(horizontal=True, gap="small"):
    test_mode_badge()
    port_badge("リーダー", LEADER_PORT, leader_ok)
    port_badge("フォロワー", FOLLOWER_PORT, follower_ok)


# --- mirror start / stop (main control) -------------------------------------
@st.fragment(run_every=1.0)
def mirror_control():
    now_running = mirror_running()
    if now_running != st.session_state.get("mirror_was_running", False):
        # The process started or ended since the last check: redraw the whole page
        # so the torque row follows.
        st.session_state["mirror_was_running"] = now_running
        if not now_running:
            st.session_state.pop("torque_result", None)
        st.rerun()

    if now_running:
        if st.button("■  停止", key="mirror_stop", width="stretch"):
            stop_mirror()
            st.session_state["mirror_was_running"] = False
            st.session_state.pop("torque_result", None)
            st.rerun()
        st.markdown(":green-badge[:material/sync: ミラー中]　リーダーを動かすとフォロワーが追従します")
        return

    recording = procs.running("record")
    ready = leader_ok and follower_ok and not recording
    if st.button("▶  ミラー開始", key="mirror_start", width="stretch", disabled=not ready):
        start_mirror()
        st.session_state["mirror_was_running"] = True
        st.rerun()
    if recording:
        st.caption("録画中はミラーを開始できません。")
    elif not ready:
        st.caption("リーダーとフォロワーの USB と電源をつなぐと開始できます。")
    elif st.session_state.get("mirror_started_here") and procs.failed("mirror"):
        st.markdown(f":red[:material/error: {mirror_error_message()}]")
    else:
        st.caption("停止してもフォロワーはその姿勢を保ちます。")


mirror_control()

# --- follower torque (secondary control) -----------------------------------
with st.container(border=True):
    label_col, toggle_col = st.columns([5, 1], vertical_alignment="center")
    with label_col:
        st.markdown("**フォロワーのトルク**")
        if running:
            st.caption(f"{'ミラー' if busy == 'mirror' else '録画'}中は切り替えできません")
        elif not follower_ok:
            st.caption("フォロワーが未接続です")
        elif "align" in result["errors"]:
            st.markdown(f":orange[{result['errors']['align']}]")
        elif result["errors"]:
            st.markdown(f":orange[応答しないモーター: {', '.join('F' + i for i in result['errors'])}]")
        else:
            st.caption("ON でリーダーの姿勢にゆっくり合わせてから保持 ・ OFF で脱力（腕が落ちます）")
    with toggle_col:
        with st.container(horizontal=True, horizontal_alignment="right", vertical_alignment="center", gap="small"):
            st.button("", icon=":material/refresh:", type="tertiary", help="状態を読み直す",
                      on_click=refresh, disabled=running or not follower_ok)
            st.toggle("ON", key="torque_on", on_change=on_toggle, label_visibility="collapsed",
                      disabled=running or not torque_known)
