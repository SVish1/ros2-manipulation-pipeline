"""Waiting for rclpy futures from inside an action server's execute callback."""
import time

DONE = 'done'
TIMED_OUT = 'timed_out'
ABORTED = 'aborted'


def wait_for_future(future, timeout_sec, should_abort=None, poll_sec=0.01,
                    clock=time.monotonic, sleep=time.sleep):
    """
    Block until the future is done, the timeout passes or should_abort() is true.

    Returns DONE, TIMED_OUT or ABORTED. I can't use spin_until_future_complete()
    here: the execute callback already runs inside the node's executor, so that
    would spin the node a second time, which is the deadlock described in the
    README. The skill server runs on a MultiThreadedExecutor instead, and another
    thread delivers the response while this one waits.
    """
    deadline = clock() + timeout_sec
    while not future.done():
        if should_abort is not None and should_abort():
            return ABORTED
        if clock() >= deadline:
            return TIMED_OUT
        sleep(poll_sec)
    return DONE
