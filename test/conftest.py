"""Scensim issue 237: a test of how fast code runs in seconds is marked `perf`; `just test` leaves
it out (-m "not perf") and `just perf` runs it, on an idle host."""


def pytest_configure(config):
    config.addinivalue_line("markers", "perf: a wall-clock speed check; `just perf` runs it, on an "
                                       "idle host (scensim issue 237)")
