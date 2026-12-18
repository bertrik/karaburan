"""Keep lint workers safe after ROS libraries have started background threads."""

import multiprocessing


def pytest_sessionstart(session):
    """Avoid forking the multithreaded pytest process on Python 3.12."""
    multiprocessing.set_start_method('spawn', force=True)
