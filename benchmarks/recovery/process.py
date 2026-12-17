"""Manage and log a child process and its process group."""

from collections import deque
from contextlib import contextmanager, suppress
import os
import signal
import subprocess
import sys


@contextmanager
def start(command, log, cwd, *, launch_owner=False):
    with log.open("w") as output:
        process = subprocess.Popen(
            command, cwd=cwd, stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
        )
    try:
        yield process
    except RuntimeError:
        with log.open(errors="replace") as output:
            print("".join(deque(output, maxlen=65)), file=sys.stderr, end="")
        raise
    finally:
        stop_process(process, launch_owner=launch_owner)


def stop_process(process, *, launch_owner=False):
    if process.poll() is None:
        with suppress(ProcessLookupError):
            # ros2 launch already forwards SIGINT to each managed process.
            # Signalling the group here would interrupt those children twice.
            if launch_owner:
                process.send_signal(signal.SIGINT)
            else:
                os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            with suppress(ProcessLookupError):
                os.killpg(process.pid, signal.SIGKILL)
            process.wait()
