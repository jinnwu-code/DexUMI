"""Runtime setup helpers shared by Jinn DexUMI scripts."""

from __future__ import annotations

import os
import tempfile
from pathlib import Path


def configure_matplotlib_cache() -> Path:
    """Give Matplotlib a writable per-project cache directory.

    Matplotlib writes a font cache when `pyplot` is imported. On this Windows
    setup, the default user cache location can be permission-locked, so scripts
    that plot should call this before importing `matplotlib.pyplot`.
    """

    existing = os.environ.get("MPLCONFIGDIR")
    if existing:
        path = Path(existing)
    else:
        path = Path(tempfile.gettempdir()) / "jinn_dexumi_matplotlib"
        os.environ["MPLCONFIGDIR"] = str(path)

    path.mkdir(parents=True, exist_ok=True)
    return path


def conda_install_hint(*packages: str) -> str:
    """Return a concise install hint using this project's environment."""

    package_text = ", ".join(packages)
    return (
        f"Missing packages: {package_text}. "
        "Update from the pinned project environment with: "
        "conda env update -f environment.yml"
    )
