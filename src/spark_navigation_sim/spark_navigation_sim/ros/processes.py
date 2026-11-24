"""Process group cleanup for runtime-owned ROS tools."""

import os
import signal
import subprocess


def stop(process):
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        process.wait()
        return

    try:
        process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        pass
    # A launcher can exit before all of its children have stopped.
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait()
