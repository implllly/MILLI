"""Measured keypad from the Innerscene CC0 handset. See prepare_household.py."""

from pathlib import Path

import numpy as np

KEYPAD = Path(__file__).with_name("remote_assets") / "keypad.npz"
with np.load(KEYPAD, allow_pickle=False) as parts:
    KEYS = parts["buttons_mm"]
REST = float(np.max(KEYS[:, 5] * 0.5 - KEYS[:, 2]))
