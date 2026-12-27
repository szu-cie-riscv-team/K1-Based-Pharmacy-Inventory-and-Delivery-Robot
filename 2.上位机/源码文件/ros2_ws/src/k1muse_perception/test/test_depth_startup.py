"""Protect deterministic Lifecycle startup of the actual C10 executable."""

import os
import select
import signal
import subprocess
import time

import pytest


pytestmark = pytest.mark.skipif(
    'DEPTH_FUSION_EXECUTABLE' not in os.environ, reason='Build the C10 executable first')


@pytest.mark.parametrize('algorithm', ['center_mean', 'yolo_weighted'])
def test_executable_starts_active(algorithm):
    """Check the entry point reaches its Active assertion before spinning."""
    name = 'c10_startup_' + algorithm + '_' + str(os.getpid())
    process = subprocess.Popen([
        os.environ['DEPTH_FUSION_EXECUTABLE'], '--ros-args', '-r', '__node:=' + name,
        '-p', 'algorithm:=' + algorithm], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        start_new_session=True)
    output = b''
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and b'C10 Active' not in output:
            assert process.poll() is None
            ready, _, _ = select.select([process.stdout], [], [], 0.1)
            if ready:
                output += os.read(process.stdout.fileno(), 4096)
        assert b'C10 Active' in output
        assert ('algorithm=' + algorithm).encode() in output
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


def test_executable_rejects_bad_configuration():
    """Exit with failure instead of silently remaining Unconfigured."""
    result = subprocess.run([
        os.environ['DEPTH_FUSION_EXECUTABLE'], '--ros-args', '-p', 'algorithm:=unknown'],
        capture_output=True, text=True, timeout=5)
    assert result.returncode == 1
    assert 'C10 startup failed' in result.stderr
