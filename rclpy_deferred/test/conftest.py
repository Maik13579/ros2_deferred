# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
from contextlib import contextmanager
from threading import Thread
from time import monotonic

import pytest
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node


@pytest.fixture
def ros():
    context = Context()
    context.init(args=[])
    node = Node('test_deferred', context=context, enable_rosout=False,
                start_parameter_services=False)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        yield node, executor, context
    finally:
        executor.shutdown(timeout_sec=5.0)
        node.destroy_node()
        context.try_shutdown()


def spin_until(executor, predicate, timeout=5.0):
    deadline = monotonic() + timeout
    while not predicate() and monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
    assert predicate(), 'executor did not make progress before deadline'


@contextmanager
def spinning(executor):
    errors = []

    def run():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
        except BaseException as error:
            errors.append(error)

    thread = Thread(target=run, daemon=True)
    thread.start()
    try:
        yield
    finally:
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        assert not thread.is_alive(), 'executor did not stop'
        assert not errors, errors


@pytest.fixture(autouse=True)
def bounded_test_timeout():
    """Bound even a queue-mutex regression without adding a watchdog thread."""
    import signal

    def timeout(signum, frame):
        raise TimeoutError('deferred test exceeded 15 seconds')

    previous = signal.signal(signal.SIGALRM, timeout)
    signal.setitimer(signal.ITIMER_REAL, 15.0)
    try:
        yield
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0.0)
        signal.signal(signal.SIGALRM, previous)
