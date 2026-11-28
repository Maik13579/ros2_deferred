# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Result preservation through the predefined callback API."""
from inspect import getcoroutinestate

from conftest import spin_until
import pytest

from rclpy_deferred import (
    DeferredCallback, OverflowPolicy as Policy, QueueOptions, TaskCancelled, TaskRejected,
)


def test_callback_preserves_keyword_arguments_and_result_identity(ros):
    node, executor, _ = ros
    result = {'id': 0, 'name': ''}

    def process(identifier: int, *, name: str) -> dict:
        result.update(id=identifier, name=name)
        return result

    with DeferredCallback(node, process) as callback:
        future = callback.submit(42, name='example')
        assert future.accepted
        spin_until(executor, future.done)
    assert future.result(timeout=0) is result
    assert result == {'id': 42, 'name': 'example'}


def test_callback_results_and_exceptions_follow_submission_mode(ros):
    node, executor, _ = ros
    calls, errors = [], []

    def calculate(value: int) -> int:
        calls.append(value)
        if value < 0:
            raise ValueError('bound failure')
        return value * 2

    with DeferredCallback(node, calculate, error_handler=errors.append) as callback:
        assert callback.post(1) is True
        assert callback.post(-1) is True
        success = callback.submit(21)
        failure = callback.submit(-1)
        spin_until(executor, failure.done)
        assert success.result(timeout=0) == 42
        with pytest.raises(ValueError, match='bound failure'):
            failure.result(timeout=0)
    assert calls == [1, -1, 21, -1]
    assert len(errors) == 1 and isinstance(errors[0], ValueError)


@pytest.mark.parametrize('policy,capacity', [
    (Policy.KeepAll, 0), (Policy.DropOldest, 1),
    (Policy.DropNewest, 1), (Policy.KeepLatest, 1),
])
def test_callback_result_futures_settle_on_overflow_clear_and_close(ros, policy, capacity):
    node, executor, _ = ros
    callback = DeferredCallback(node, lambda value: value, options=QueueOptions(policy, capacity))
    try:
        first, second = callback.submit(1), callback.submit(2)
        assert second.accepted is (policy is not Policy.DropNewest)
        spin_until(executor, lambda: first.done() and second.done())
        if policy in (Policy.DropOldest, Policy.KeepLatest):
            with pytest.raises(TaskCancelled):
                first.result(timeout=0)
        else:
            assert first.result(timeout=0) == 1
        if policy is Policy.DropNewest:
            with pytest.raises(TaskRejected):
                second.result(timeout=0)
        else:
            assert second.result(timeout=0) == 2
        cleared = callback.submit(3)
        assert callback.clear() == 1
        with pytest.raises(TaskCancelled):
            cleared.result(timeout=0)
        closed = callback.submit(4)
        callback.close()
        with pytest.raises(TaskCancelled):
            closed.result(timeout=0)
        rejected = callback.submit(5)
        assert not rejected.accepted
        with pytest.raises(TaskRejected):
            rejected.result(timeout=0)
    finally:
        callback.close()


def test_callback_returning_coroutine_still_fails_and_closes_it(ros):
    node, executor, _ = ros

    async def coroutine():
        return 42

    awaitable = coroutine()
    with DeferredCallback(node, lambda: awaitable) as callback:
        future = callback.submit()
        spin_until(executor, future.done)
        with pytest.raises(TypeError, match='synchronously'):
            future.result(timeout=0)
    assert getcoroutinestate(awaitable) == 'CORO_CLOSED'
