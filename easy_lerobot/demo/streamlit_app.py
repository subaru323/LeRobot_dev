"""Entry point of the web demo: the same screens as app.py, without arms.

For hosting on Streamlit Community Cloud (main file path: easy_lerobot/demo/streamlit_app.py).
It has its own folder because the host installs the dependency file it finds next to the
entry point: requirements.txt here, not the uv.lock of the app, which includes torch.

Test mode is always on here, so nothing can reach a motor, and no password is asked.
"""

import os
import runpy
import sys
from pathlib import Path

import streamlit as st

APP_DIR = Path(__file__).resolve().parents[1]

os.environ["EASY_LEROBOT_WEB_DEMO"] = "1"
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))


def _from_app_dir(func):
    """Streamlit looks for pages next to the entry point; look in the app's folder instead."""

    def wrapper(page, *args, **kwargs):
        return func(str(APP_DIR / page) if isinstance(page, str) else page, *args, **kwargs)

    wrapper.from_app_dir = True
    return wrapper


# This file runs again on every interaction, but the streamlit module stays: wrap only once.
if not hasattr(st.switch_page, "from_app_dir"):
    st.Page = _from_app_dir(st.Page)
    st.switch_page = _from_app_dir(st.switch_page)

runpy.run_path(str(APP_DIR / "app.py"), run_name="__main__")
