import sys
from pathlib import Path

import pytest
import streamlit as st
from streamlit.testing.v1 import AppTest

APP_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP_DIR))

from core import ui  # noqa: E402


@pytest.fixture(autouse=True)
def restore(monkeypatch, tmp_path):
    """Undo what the demo entry point changes for the whole process."""
    monkeypatch.setenv("EASY_LEROBOT_WEB_DEMO", "0")
    monkeypatch.setattr(st, "Page", st.Page)
    monkeypatch.setattr(st, "switch_page", st.switch_page)
    monkeypatch.setattr(ui, "TEST_MODE_FLAG", tmp_path / "test_mode.flag")


def test_the_demo_opens_without_a_password_and_cannot_leave_test_mode():
    app = AppTest.from_file(str(APP_DIR / "demo" / "streamlit_app.py"), default_timeout=20).run()
    assert not app.exception
    assert not app.text_input  # no password form
    assert app.toggle[0].value is True
    assert app.toggle[0].disabled


def test_the_real_app_stays_closed_without_the_password():
    app = AppTest.from_file(str(APP_DIR / "app.py"), default_timeout=20).run()
    assert not app.exception
    assert [b.label for b in app.button] in ([], ["入る"])  # no mode button
    assert not ui.test_mode()
