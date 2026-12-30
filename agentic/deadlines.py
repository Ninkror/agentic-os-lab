"""Cancellation-preserving deadlines, including Python 3.10 notification races."""
import asyncio

async def bounded(awaitable,timeout):
    # asyncio.wait_for on Python 3.10 can consume caller cancellation when its
    # child finishes at the same moment. A swallowed stop can leave a request
    # queued forever or allow it to dispatch after cancellation.
    job=asyncio.ensure_future(awaitable)
    try:
        done,_=await asyncio.wait({job},timeout=timeout)
        if done:return job.result()
        job.cancel()
        await asyncio.gather(job,return_exceptions=True)
        raise asyncio.TimeoutError
    except asyncio.CancelledError:
        job.cancel()
        # Drain the child before the caller can release resources. In particular,
        # a cancelled Condition.wait must reacquire its lock before its parent exits.
        await asyncio.gather(job,return_exceptions=True)
        raise

# One execution deadline flows through adapter and child-process waits.
from contextlib import contextmanager
from contextvars import ContextVar
import time
_deadline=ContextVar('agentic_deadline',default=None)

@contextmanager
def execution_deadline(seconds=None, *, absolute=None):
    parent=_deadline.get()
    end=absolute if absolute is not None else (time.monotonic()+seconds if seconds is not None else None)
    if parent is not None:end=min(parent,end) if end is not None else parent
    token=_deadline.set(end)
    try:yield end
    finally:_deadline.reset(token)

def remaining(seconds=None):
    end=_deadline.get()
    if end is None:return seconds
    available=max(0.,end-time.monotonic())
    return min(seconds,available) if seconds is not None else available
