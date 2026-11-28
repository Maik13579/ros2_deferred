# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
from concurrent.futures import CancelledError
import gc
import weakref

from conftest import spin_until
import pytest
from rclpy.executors import SingleThreadedExecutor

from rclpy_deferred import (
    DeferredCallback, DeferredExecutor, OverflowPolicy as Policy, QueueOptions,
    TaskCancelled, TaskRejected,
)


def test_zero_single_multiple_and_keyword_arguments(ros):
    node, executor, _ = ros
    observed = []
    zero = DeferredCallback(node, lambda: observed.append('zero'))
    one = DeferredCallback(node, lambda value: observed.append(value))

    def process(identifier: int, name: str, *, enabled: bool) -> None:
        observed.append((identifier, name, enabled))

    multiple = DeferredCallback(node, process)
    assert zero.post()
    assert one.post(7)
    assert multiple.post(42, 'example', enabled=True)
    spin_until(executor, lambda: len(observed) == 3)
    assert observed == ['zero', 7, (42, 'example', True)]
    completion = multiple.submit(43, name='next', enabled=False)
    spin_until(executor, completion.done)
    assert completion.result(timeout=0) is None
    assert observed[-1] == (43, 'next', False)
    for item in (zero, one, multiple):
        item.close()


def test_arguments_remain_references_until_execution(ros):
    node, executor, _ = ros
    observed = []
    values = [1]
    callback = DeferredCallback(node, lambda value: observed.append(value))
    callback.post(values)
    values.append(2)
    spin_until(executor, lambda: bool(observed))
    assert observed[0] is values
    assert observed[0] == [1, 2]
    callback.close()


def test_burst_fifo_and_one_invocation_per_execution(ros):
    node, executor, _ = ros
    order = []
    callback = DeferredCallback(node, order.append)
    for value in range(200):
        assert callback.post(value)
    assert callback.pending() == 200
    spin_until(executor, lambda: len(order) > 0)
    assert len(order) == 1
    spin_until(executor, lambda: len(order) == 200)
    assert order == list(range(200))
    assert callback.pending() == 0
    callback.close()


def test_future_result_exception_and_posted_error_handler(ros):
    node, executor, _ = ros
    errors = []
    tasks = DeferredExecutor(node, error_handler=errors.append)

    def fail():
        raise ValueError('failure')

    result = tasks.submit(lambda value, *, factor: value * factor, 21, factor=2)
    error = tasks.submit(fail)
    assert tasks.post(fail)
    spin_until(executor, lambda: tasks.pending() == 0)
    assert result.accepted and result.result(timeout=0) == 42
    with pytest.raises(ValueError, match='failure'):
        error.result(timeout=0)
    assert len(errors) == 1 and isinstance(errors[0], ValueError)
    tasks.close()


def test_default_logging_and_error_handler_failure_are_contained(ros):
    node, executor, _ = ros

    def fail(*args):
        raise RuntimeError('expected error')

    for handler in (None, fail):
        tasks = DeferredExecutor(node, error_handler=handler)
        tasks.post(fail)
        finished = tasks.submit(lambda: 42)
        spin_until(executor, finished.done)
        assert finished.result(timeout=0) == 42
        tasks.close()


@pytest.mark.parametrize('policy,capacity', [
    (Policy.KeepAll, 1), (Policy.KeepLatest, 0), (Policy.KeepLatest, 2),
    (Policy.DropOldest, 0), (Policy.DropNewest, 0), (Policy.KeepAll, -1),
    (Policy.KeepAll, 1.5), (Policy.KeepAll, True), ('unknown', 0),
])
def test_capacity_validation(policy, capacity):
    with pytest.raises(ValueError):
        QueueOptions(policy, capacity)


@pytest.mark.parametrize('policy,capacity,expected', [
    (Policy.KeepAll, 0, [1, 2, 3]), (Policy.DropOldest, 2, [2, 3]),
    (Policy.DropNewest, 2, [1, 2]), (Policy.KeepLatest, 1, [3]),
])
def test_overflow_acceptance_order_and_future_completion(ros, policy, capacity, expected):
    node, executor, _ = ros
    observed = []
    tasks = DeferredExecutor(node, options=QueueOptions(policy, capacity))
    futures = [tasks.submit(lambda v: observed.append(v) or v, i) for i in (1, 2, 3)]
    assert [f.accepted for f in futures] == [True, True, policy is not Policy.DropNewest]
    assert tasks.pending() == len(expected)
    for i, future in enumerate(futures, 1):
        if i not in expected:
            assert future.done()
            with pytest.raises(TaskRejected if not future.accepted else TaskCancelled):
                future.result(timeout=0)
    spin_until(executor, lambda: all(f.done() for f in futures))
    assert observed == expected
    assert [futures[i - 1].result(timeout=0) for i in expected] == expected
    tasks.close()


@pytest.mark.parametrize('policy,capacity', [
    (Policy.KeepAll, 0), (Policy.DropOldest, 1),
    (Policy.DropNewest, 1), (Policy.KeepLatest, 1),
])
def test_post_acceptance_for_each_policy(ros, policy, capacity):
    node, _, _ = ros
    tasks = DeferredExecutor(node, options=QueueOptions(policy, capacity))
    assert tasks.post(lambda: None)
    assert tasks.post(lambda: None) == (policy is not Policy.DropNewest)
    tasks.close()


def test_clear_close_and_rejection_settle_futures(ros):
    node, executor, _ = ros
    tasks = DeferredExecutor(node)
    first = tasks.submit(lambda: 1)
    assert tasks.clear() == 1
    with pytest.raises(TaskCancelled):
        first.result(timeout=0)
    second = tasks.submit(lambda: 2)
    spin_until(executor, second.done)
    assert second.result(timeout=0) == 2
    pending = tasks.submit(lambda: 3)
    tasks.close()
    tasks.close()
    assert tasks.pending() == 0
    with pytest.raises(TaskCancelled):
        pending.result(timeout=0)
    assert not tasks.post(lambda: None)
    rejected = tasks.submit(lambda: 4)
    assert not rejected.accepted
    with pytest.raises(TaskRejected):
        rejected.result(timeout=0)
    assert list(node.guards) == []


def test_explicit_future_cancellation_prevents_execution(ros):
    node, executor, _ = ros
    tasks = DeferredExecutor(node)
    called = []
    cancelled = tasks.submit(lambda: called.append(True))
    assert cancelled.cancel()
    done = tasks.submit(lambda: 42)
    spin_until(executor, done.done)
    assert not called and done.result(timeout=0) == 42
    with pytest.raises(CancelledError):
        cancelled.result(timeout=0)
    tasks.close()


def test_recursive_submission_and_submission_from_ros_callback(ros):
    node, executor, _ = ros
    tasks = DeferredExecutor(node)
    count = [0]

    def recurse():
        count[0] += 1
        if count[0] < 100:
            assert tasks.post(recurse)

    def source():
        guard.triggered = True
        assert tasks.post(recurse)

    guard = node.create_guard_condition(source)
    guard.trigger()
    spin_until(executor, lambda: count[0] == 100)
    node.destroy_guard_condition(guard)
    tasks.close()


def test_future_done_callback_and_payload_finalizer_can_reenter(ros):
    node, _, _ = ros
    tasks = DeferredExecutor(node)
    completed = []
    future = tasks.submit(lambda: 1)
    future.add_done_callback(lambda _: completed.append(tasks.pending()))
    assert tasks.clear() == 1
    assert completed == [0]

    class Payload:
        def __del__(self):
            completed.append(tasks.pending())

    value = Payload()
    tasks.post(lambda payload: None, value)
    del value
    tasks.clear()
    assert completed == [0, 0]
    tasks.close()


def test_finalization_context_shutdown_and_node_cleanup(ros):
    node, _, context = ros
    tasks = DeferredExecutor(node)
    future = tasks.submit(lambda: 1)
    ref = weakref.ref(tasks._scheduler)
    del tasks
    gc.collect()
    assert ref() is None
    assert list(node.guards) == []
    with pytest.raises(TaskCancelled):
        future.result(timeout=0)
    tasks = DeferredExecutor(node)
    cancelled = tasks.submit(lambda: 2)
    context.shutdown()
    with pytest.raises(TaskCancelled):
        cancelled.result(timeout=0)
    assert not tasks.post(lambda: None)
    tasks.close()


def test_destroy_node_before_close_is_safe(ros):
    node, _, _ = ros
    tasks = DeferredExecutor(node)
    future = tasks.submit(lambda: 1)
    node.destroy_node()
    tasks.close()
    with pytest.raises(TaskCancelled):
        future.result(timeout=0)


def test_wait_set_reconstruction_and_executor_replacement(ros):
    node, executor, context = ros
    tasks = DeferredExecutor(node)
    first = tasks.submit(lambda: 1)
    spin_until(executor, first.done)
    executor.remove_node(node)
    other = SingleThreadedExecutor(context=context)
    other.add_node(node)
    try:
        futures = [tasks.submit(lambda i: i, i) for i in range(100)]
        dynamic = DeferredExecutor(node)
        last = dynamic.submit(lambda: 42)
        spin_until(other, lambda: all(f.done() for f in futures) and last.done())
        assert [f.result(timeout=0) for f in futures] == list(range(100))
        assert last.result(timeout=0) == 42
        dynamic.close()
    finally:
        tasks.close()
        other.shutdown(timeout_sec=5.0)


def test_context_manager_and_synchronous_callable_validation(ros):
    node, executor, _ = ros

    async def coroutine():
        return 1

    with DeferredExecutor(node) as tasks:
        with pytest.raises(TypeError):
            tasks.post(coroutine)
        with pytest.raises(TypeError):
            tasks.submit(coroutine)
        dynamic = tasks.submit(lambda: coroutine())
        spin_until(executor, dynamic.done)
        with pytest.raises(TypeError):
            dynamic.result(timeout=0)
    with pytest.raises(TypeError):
        DeferredCallback(node, coroutine)
    with DeferredCallback(node, lambda: 7) as callback:
        future = callback.submit()
        spin_until(executor, future.done)
        assert future.result(timeout=0) is None


def test_shutdown_future_done_callback_can_submit_without_context_lock_deadlock(ros):
    node, _, context = ros
    tasks = DeferredExecutor(node)
    future = tasks.submit(lambda: 1)
    accepted = []
    future.add_done_callback(lambda _: accepted.append(tasks.post(lambda: None)))
    context.shutdown()
    assert accepted == [False]
    with pytest.raises(TaskCancelled):
        future.result(timeout=0)
    tasks.close()
