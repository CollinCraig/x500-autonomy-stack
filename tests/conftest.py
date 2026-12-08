"""Shared pytest fixtures."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return ROOT


@pytest.fixture()
def stack(tmp_path):
    """Full stack wired to the kinematic bench vehicle with a stepped clock."""
    from x500_companion.sim.session import SimStack

    sim_stack = SimStack(session_dir=tmp_path / "session")
    yield sim_stack
    sim_stack.orch.recorder.close()
