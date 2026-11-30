"""Pytest fixture that locates or builds the Bazel-compiled telemetry_router binary."""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
BINARY_PATH = REPO_ROOT / "bazel-bin" / "src" / "telemetry_router"


@pytest.fixture(scope="session")
def telemetry_router_bin() -> Path:
    if not BINARY_PATH.exists():
        env = os.environ.copy()
        env["PATH"] = f"/opt/homebrew/bin:/usr/local/bin:{env.get('PATH', '')}"
        subprocess.run(
            ["bazel", "build", "//src:telemetry_router"],
            cwd=REPO_ROOT,
            env=env,
            check=True,
        )
    assert BINARY_PATH.exists(), f"Missing compiled binary at {BINARY_PATH}"
    return BINARY_PATH
