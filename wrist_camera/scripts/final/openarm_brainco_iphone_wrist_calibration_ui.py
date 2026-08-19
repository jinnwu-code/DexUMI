#!/usr/bin/env python3
"""Launch the Record3D iPhone-to-wrist calibration UI."""

from pathlib import Path
import runpy


runpy.run_path(
    str(Path(__file__).with_name("openarm_brainco_d405_handbase_calibration_ui.py")),
    run_name="__main__",
)
