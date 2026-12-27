"""Exercise the actual C11 entry point without depending on cross-process RPC."""

import os
from pathlib import Path
import select
import signal
import subprocess
import time

import pytest


pytestmark = pytest.mark.skipif(
    'TARGET_TRANSFORM_EXECUTABLE' not in os.environ, reason='Build C11 first')


@pytest.mark.parametrize('publish', ['true', 'false'])
def test_executable_mount_ownership(publish):
    """Start with the real YAML, select one authority, and shut down cleanly."""
    config = Path(__file__).resolve().parents[1] / 'config' / 'target_transform.yaml'
    process = subprocess.Popen([
        os.environ['TARGET_TRANSFORM_EXECUTABLE'], '--ros-args', '--params-file', str(config),
        '-p', 'publish_mount_tf:=' + publish], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        start_new_session=True)
    output = b''
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and b'C11 ready:' not in output:
            assert process.poll() is None
            ready, _, _ = select.select([process.stdout], [], [], 0.1)
            if ready:
                output += os.read(process.stdout.fileno(), 4096)
        assert b'C11 ready:' in output
        assert (b'provisional geometry' in output) == (publish == 'true')
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            remaining, _ = process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            remaining, _ = process.communicate()
        print((output + remaining).decode(errors='replace'))
    assert process.returncode == 0


def test_bad_camera_mount_exits_with_failure():
    """Reject malformed geometry instead of starting with an implicit identity."""
    result = subprocess.run([
        os.environ['TARGET_TRANSFORM_EXECUTABLE'], '--ros-args',
        '-p', 'camera_mount_xyz:=[1.0, 2.0]'],
        capture_output=True, text=True, timeout=5)
    assert result.returncode == 1
    assert 'must contain three finite values' in result.stderr
