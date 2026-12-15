"""Shared fixtures: every scenario runs in its own emulator process, all of
them in parallel, once per test session."""

import os
import sys
from concurrent.futures import ThreadPoolExecutor

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import scenarios  # noqa: E402
import simcore  # noqa: E402


@pytest.fixture(scope="session")
def runs():
    try:
        simcore.check_files()
    except FileNotFoundError as e:
        pytest.skip(str(e))
    with ThreadPoolExecutor(max_workers=len(scenarios.SCENARIOS)) as pool:
        futures = {name: pool.submit(simcore.run_batch, cmds)
                   for name, cmds in scenarios.SCENARIOS.items()}
        return {name: f.result() for name, f in futures.items()}
