"""Runs the scripted GUI walkthrough (tests/gui_walkthrough.py) as part of pytest."""
import importlib.util
from pathlib import Path

import pytest


@pytest.mark.slow
def test_gui_walkthrough_all_steps_pass():
    p = Path(__file__).with_name("gui_walkthrough.py")
    spec = importlib.util.spec_from_file_location("gui_walkthrough", p)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert mod.main() == 0
