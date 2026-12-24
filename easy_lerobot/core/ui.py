"""Small UI pieces shared by the pages."""

import os
import tempfile
from pathlib import Path

import streamlit as st

# Test mode is a developer switch kept in a flag file: it holds for every browser
# session and survives reloads, and Streamlit re-importing this module.
TEST_MODE_FLAG = Path(tempfile.gettempdir()) / "easy_lerobot" / "test_mode.flag"


def _loopback_only() -> bool:
    return st.get_option("server.address") == "127.0.0.1"


def local_run() -> bool:
    """Started by run_local.py on this PC: served to this PC only, so no password is asked."""
    return os.environ.get("EASY_LEROBOT_LOCAL") == "1" and _loopback_only()


def local_demo() -> bool:
    """run_local.py --demo: the local run without arms (test mode is forced on)."""
    return local_run() and os.environ.get("EASY_LEROBOT_LOCAL_DEMO") == "1"


def web_demo() -> bool:
    """demo/streamlit_app.py: the screens on a public host, without arms (test mode is forced on)."""
    return os.environ.get("EASY_LEROBOT_WEB_DEMO") == "1"


def test_mode() -> bool:
    """True while the UI runs without hardware (fake ports, motors and processes)."""
    return local_demo() or web_demo() or TEST_MODE_FLAG.is_file()


def set_test_mode(on: bool):
    if on:
        TEST_MODE_FLAG.parent.mkdir(parents=True, exist_ok=True)
        TEST_MODE_FLAG.touch()
    else:
        TEST_MODE_FLAG.unlink(missing_ok=True)


def test_mode_badge():
    if test_mode():
        st.badge("テストモード", icon=":material/science:", color="orange")


# Runs in the browser. Every second it asks the server's health endpoint whether it is
# still there; after two misses in a row (shutdown, reboot, Wi-Fi gone) it covers the
# whole page with a spinner so nobody presses buttons that can no longer reach the arms.
# When the server answers again the cover is removed; Streamlit reconnects by itself and,
# if the server was restarted, starts a fresh session (the password page).
_GUARD_JS = """
<script>
// The watcher is copied into the parent page and runs there, so it keeps going even
// when Streamlit re-creates this little iframe on a rerun.
const watcher = () => {
  const w = window, d = document;
  if (w.__easyLerobotGuard) return;  // one watcher per page, however often the app reruns
  w.__easyLerobotGuard = true;
  const css = d.createElement("style");
  css.textContent = `
    #el-offline { position: fixed; inset: 0; z-index: 2147483647; display: none;
      align-items: center; justify-content: center; flex-direction: column; gap: 18px;
      background: rgba(15, 17, 22, .86); color: #fff; font: 600 1.05rem/1.6 sans-serif;
      text-align: center; padding: 24px; }
    #el-offline.on { display: flex; }
    #el-offline .spin { width: 56px; height: 56px; border-radius: 50%;
      border: 6px solid rgba(255,255,255,.25); border-top-color: #fff;
      animation: el-spin .9s linear infinite; }
    #el-offline small { font-weight: 400; opacity: .8; }
    @keyframes el-spin { to { transform: rotate(360deg); } }`;
  d.head.appendChild(css);
  const cover = d.createElement("div");
  cover.id = "el-offline";
  cover.innerHTML = '<div class="spin"></div><div>アプリと接続が切れました</div>' +
    '<small>シャットダウン中・再起動中は操作できません。<br>戻ったら自動で再開します。</small>';
  d.body.appendChild(cover);
  let misses = 0;
  const check = async () => {
    let ok = false;
    try {
      const r = await w.fetch(new URL("_stcore/health", w.location.href.split("#")[0].replace(/[^/]*$/, "")),
                              { cache: "no-store", signal: AbortSignal.timeout(1500) });
      ok = r.ok;
    } catch (e) { ok = false; }
    misses = ok ? 0 : misses + 1;
    cover.classList.toggle("on", misses >= 2);
  };
  w.setInterval(check, 1000);
};
if (!window.parent.__easyLerobotGuard) {
  const tag = window.parent.document.createElement("script");
  tag.textContent = "(" + watcher.toString() + ")();";
  window.parent.document.head.appendChild(tag);
}
</script>
"""


def connection_guard():
    """Cover the page with a spinner while the server cannot be reached."""
    if hasattr(st, "iframe"):
        # Streamlit >= 1.5x: st.iframe replaces st.components.v1.html (deprecated, removed after 2026-06-01).
        # The script is our own constant, never user input.
        st.iframe(_GUARD_JS, height=1)
    else:
        import streamlit.components.v1 as components

        components.html(_GUARD_JS, height=0)
