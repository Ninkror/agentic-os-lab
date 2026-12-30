"""Bounded worker transport: cancellation signals the ROS worker before killing."""
import subprocess
import time
from agentic.limits import value as limit


def parent_death_signal(expected_parent):
    """Linux: a dead Kernel must not leave a live worker refreshing velocity."""
    import ctypes
    import os
    import signal
    libc=ctypes.CDLL(None,use_errno=True)
    if libc.prctl(1,signal.SIGTERM,0,0,0)!=0:
        raise OSError(ctypes.get_errno(),'Cannot configure parent-death signal')
    # Close the race where the parent exited before prctl was installed.
    return os.getppid()==expected_parent


def communicate(args, *, env, input, timeout, cancel_event):
    with subprocess.Popen(args, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, text=True) as process:
        deadline = time.monotonic() + timeout
        sent = False
        terminating = None
        while True:
            now = time.monotonic()
            if terminating is None and (cancel_event.is_set() or now >= deadline):
                process.terminate()  # SIGTERM: worker sends zero in finally.
                terminating = now
            if terminating is not None and now - terminating > limit('runtime.cleanup_seconds'):
                process.kill()  # Controller watchdog remains responsible if worker is gone.
            try:
                stdout, stderr = process.communicate(input=input if not sent else None, timeout=.05)
                return subprocess.CompletedProcess(args, process.returncode, stdout, stderr)
            except subprocess.TimeoutExpired:
                sent = True
