from manipulation_pipeline.waiting import ABORTED, DONE, TIMED_OUT, wait_for_future


class FakeFuture:
    """Becomes done after a given number of done() checks (None = never)."""

    def __init__(self, done_after=None):
        self.done_after = done_after
        self.checks = 0

    def done(self):
        self.checks += 1
        return self.done_after is not None and self.checks > self.done_after


class FakeClock:
    """Moves forward by one 'poll' each time sleep is called."""

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def _wait(future, timeout, should_abort=None):
    clock = FakeClock()
    return wait_for_future(future, timeout, should_abort, poll_sec=0.1,
                           clock=clock, sleep=clock.sleep)


def test_returns_done_immediately_for_finished_future():
    assert _wait(FakeFuture(done_after=0), 1.0) == DONE


def test_returns_done_once_future_finishes():
    assert _wait(FakeFuture(done_after=3), 1.0) == DONE


def test_times_out_when_future_never_finishes():
    assert _wait(FakeFuture(), 1.0) == TIMED_OUT


def test_abort_is_checked_while_waiting():
    calls = []

    def should_abort():
        calls.append(1)
        return len(calls) >= 2

    assert _wait(FakeFuture(), 10.0, should_abort) == ABORTED
    assert len(calls) == 2


def test_finished_future_wins_over_abort():
    assert _wait(FakeFuture(done_after=0), 1.0, should_abort=lambda: True) == DONE
