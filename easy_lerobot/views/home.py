import streamlit as st

from core import startup
from core.help import help_button
from core.ui import local_demo, set_test_mode, test_mode, test_mode_badge, web_demo

MODES = [
    ("mirrorMODE", "views/mirror_mode.py", "リーダーの動きをフォロワーに映す"),
    ("LearnMODE", "views/learn_mode.py", "お手本を録画して学習させる"),
]

# Streamlit tags each keyed widget with a "st-key-<key>" class; use it to turn
# the mode buttons into large boxes.
st.html(
    """
    <style>
    .st-key-title_row { flex-wrap: nowrap; }
    @media (max-width: 640px) { .st-key-title_row h1 { font-size: 2.2rem; } }
    [class*="st-key-mode_"] button {
        height: 180px;
        border-radius: 16px;
        border-width: 2px;
    }
    [class*="st-key-mode_"] button p {
        font-size: 0.95rem;
        line-height: 1.8;
    }
    [class*="st-key-mode_"] button p strong {
        font-size: 1.6rem;
    }
    </style>
    """
)


def on_test_mode_change():
    set_test_mode(st.session_state["_test_mode_toggle"])


# One horizontal row rather than st.columns: columns stack vertically on phones and would
# push the settings gear under the title.
with st.container(horizontal=True, vertical_alignment="center", gap="small", key="title_row"):
    st.title("easy_lerobot")
    help_button()
    with st.popover("", icon=":material/settings:", help="設定"):
        st.toggle(
            "テストモード",
            key="_test_mode_toggle",
            value=test_mode(),
            disabled=local_demo() or web_demo(),
            on_change=on_test_mode_change,
            help="アームをつながずに画面の流れだけを確かめます。ポート・モーター・ミラー・録画はすべて偽物になります。",
        )
        st.caption("アームなしで画面の流れを確かめるためのモードです。")

test_mode_badge()
if web_demo():
    st.info("Web デモ：本物のアームにはつながっていません。ミラーと録画は模擬動作です。")
elif local_demo():
    st.info("ローカル体験モード：ラズパイ・アームなしで操作できます。ミラーと録画は模擬動作です。")
st.write("使うモードを選んでください。")

for col, (name, page, caption) in zip(st.columns(2), MODES):
    with col:
        if st.button(f"**{name}**  \n{caption}", key=f"mode_{name}", width="stretch"):
            st.session_state["mode"] = name
            st.switch_page(page)


@st.cache_resource
def startup_log() -> startup.StartupLog:
    """One log per server process: its start time is when the screen became reachable."""
    return startup.StartupLog()


@st.fragment(run_every=2)
def readiness():
    """Boot log after power-on; refreshes on its own so nobody has to reload the page."""
    if test_mode():
        st.success("準備完了 — テストモードでは基板・カメラ・校正ファイルは不要です。")
        return
    log = startup_log()
    checks = startup.run_checks()
    log.update(checks)
    with st.container(border=True):
        if startup.ready(checks):
            st.markdown(":green[:material/check_circle: **準備完了**]")
        else:
            st.markdown(":orange[:material/hourglass_top: **準備中**]　基板をつなぐと自動で進みます")
        rows = log.lines(checks)
        st.code("\n".join(f"{t:>8}  {mark}  {text}" for t, mark, text in rows), language=None, wrap_lines=True)


readiness()
