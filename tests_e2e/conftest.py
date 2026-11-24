import contextlib
import os
import signal
import subprocess
import time
import uuid
from pathlib import Path

import pytest


WS_ROOT = Path(os.environ.get("EASY_SM_WS_ROOT", Path(__file__).resolve().parent.parent))
TESTS_E2E_DIR = Path(__file__).resolve().parent
BUILD_DIR = TESTS_E2E_DIR / ".build"
RESULTS_DIR = TESTS_E2E_DIR / ".results"


def ros_stripped_env(extra_env=None):
    """Return an environment dictionary stripped of all ROS/ament/colcon variables."""
    env = os.environ.copy()
    for key in list(env.keys()):
        if key.startswith("ROS_") or key.startswith("AMENT_") or key.startswith("COLCON_"):
            env.pop(key, None)
    # Remove /opt/ros segments from PATH/LD_LIBRARY_PATH/CMAKE_PREFIX_PATH/PYTHONPATH
    for var in ("PATH", "LD_LIBRARY_PATH", "CMAKE_PREFIX_PATH", "PYTHONPATH"):
        if var in env:
            parts = [p for p in env[var].split(":") if "/opt/ros/" not in p and str(WS_ROOT / "install") not in p]
            env[var] = ":".join(parts)
    if extra_env:
        env.update(extra_env)
    return env


def run_cmd(cmd, cwd=None, env=None, timeout=120):
    """Run a subprocess synchronously and capture stdout/stderr/returncode."""
    return subprocess.run(
        cmd,
        cwd=str(cwd or WS_ROOT),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=timeout,
    )


def wait_for_condition(predicate, timeout_sec=5.0, interval_sec=0.05, desc="condition"):
    """Poll predicate until true or raise TimeoutError."""
    deadline = time.monotonic() + timeout_sec
    last_exc = None
    while time.monotonic() < deadline:
        try:
            if predicate():
                return True
        except Exception as exc:  # noqa: BLE001
            last_exc = exc
        time.sleep(interval_sec)
    if last_exc is not None:
        raise TimeoutError(f"Timed out waiting for {desc}: {last_exc}") from last_exc
    raise TimeoutError(f"Timed out waiting for {desc} within {timeout_sec}s")


@contextlib.contextmanager
def managed_process(cmd, cwd=None, env=None):
    """Launch a subprocess in its own process group and terminate cleanly on exit."""
    proc = subprocess.Popen(
        cmd,
        cwd=str(cwd or WS_ROOT),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        start_new_session=True,
    )
    try:
        yield proc
    finally:
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                proc.wait(timeout=2.0)
            except ProcessLookupError:
                pass


@pytest.fixture
def unique_ns():
    """Generate a collision-free ROS 2 namespace for isolated node tests."""
    return f"/e2e_{uuid.uuid4().hex[:8]}"
