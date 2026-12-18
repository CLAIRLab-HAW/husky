"""Waiting for the futures of ``*_async`` calls on one executor worker, without ROS."""

import threading


def wait_for_future(future, timeout_s):
    """Whether ``future`` is done within ``timeout_s``: at once when it already is, never longer than ``timeout_s``.

    A ``timeout_s`` of zero or less only looks.  The other workers of the MultiThreadedExecutor complete the future, so
    this thread may block on an event instead of spinning.
    """
    if future.done() or timeout_s <= 0:
        return future.done()
    done = threading.Event()
    future.add_done_callback(lambda _future: done.set())
    return done.wait(timeout_s) and future.done()
