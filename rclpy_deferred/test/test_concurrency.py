# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier, Event, Lock, Thread

from conftest import spinning
import pytest
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor

from rclpy_deferred import DeferredExecutor, TaskCancelled, TaskRejected


@pytest.mark.parametrize('multi', [False, True])
def test_external_concurrent_producers_and_idle_wakeups(ros, multi):
    node, original, context = ros
    original.remove_node(node)
    executor = (MultiThreadedExecutor(num_threads=4, context=context) if multi
                else SingleThreadedExecutor(context=context))
    executor.add_node(node)
    tasks = DeferredExecutor(node)
    observed = []
    barrier = Barrier(5)

    def produce(producer):
        barrier.wait(timeout=5)
        for i in range(250):
            assert tasks.post(observed.append, producer * 250 + i)

    with spinning(executor):
        with ThreadPoolExecutor(max_workers=4) as producers:
            results = [producers.submit(produce, i) for i in range(4)]
            barrier.wait(timeout=5)
            for result in results:
                result.result(timeout=5)
        done = tasks.submit(lambda: None)
        done.result(timeout=5)
        assert len(observed) == 1000 and set(observed) == set(range(1000))
        # Each completion empties the queue before the next submission. This
        # exercises empty/nonempty transitions and wakeups from an idle executor.
        for i in range(100):
            assert tasks.submit(lambda value: value, i).result(timeout=5) == i
    tasks.close()


def test_reentrant_invocations_overlap(ros):
    node, original, context = ros
    original.remove_node(node)
    executor = MultiThreadedExecutor(num_threads=4, context=context)
    executor.add_node(node)
    tasks = DeferredExecutor(node, ReentrantCallbackGroup())
    entered, release = Event(), Event()

    def first():
        entered.set()
        return release.wait(timeout=3)

    with spinning(executor):
        running = tasks.submit(first)
        assert entered.wait(timeout=5)
        second = tasks.submit(release.set)
        assert running.result(timeout=5), 'second invocation must overlap the first'
        second.result(timeout=5)
    tasks.close()


def test_mutual_exclusion_includes_other_ros_callbacks(ros):
    node, original, context = ros
    original.remove_node(node)
    executor = MultiThreadedExecutor(num_threads=4, context=context)
    executor.add_node(node)
    group = MutuallyExclusiveCallbackGroup()
    tasks = DeferredExecutor(node, group)
    active = Lock()
    violations, completed = [], []

    def work():
        acquired = active.acquire(blocking=False)
        if not acquired:
            violations.append(True)
        try:
            completed.append(True)
        finally:
            if acquired:
                active.release()

    timer = node.create_timer(0.001, work, callback_group=group)
    for _ in range(500):
        assert tasks.post(work)
    with spinning(executor):
        tasks.submit(lambda: None).result(timeout=5)
    assert not violations and len(completed) >= 500
    node.destroy_timer(timer)
    tasks.close()


def test_close_and_owner_destruction_while_running(ros):
    node, executor, _ = ros
    entered, release = Event(), Event()
    tasks = DeferredExecutor(node)

    def work():
        entered.set()
        return release.wait(timeout=3)

    with spinning(executor):
        running = tasks.submit(work)
        assert entered.wait(timeout=5)
        pending = tasks.submit(lambda: 7)
        assert tasks.pending() == 1
        tasks.close()
        assert not tasks.post(lambda: None)
        with pytest.raises(TaskCancelled):
            pending.result(timeout=0)
        del tasks
        release.set()
        assert running.result(timeout=5)


def test_concurrent_clear_close_submission_settle_every_future(ros):
    node, _, _ = ros
    tasks = DeferredExecutor(node)
    barrier = Barrier(4)
    futures, errors = [], []

    def produce():
        barrier.wait(timeout=5)
        for i in range(1000):
            futures.append(tasks.submit(lambda value: value, i))

    def clear():
        barrier.wait(timeout=5)
        for _ in range(100):
            tasks.clear()

    def close():
        barrier.wait(timeout=5)
        tasks.close()

    def run(function):
        try:
            function()
        except BaseException as error:
            errors.append(error)

    threads = [Thread(target=run, args=(function,)) for function in (produce, clear, close)]
    for thread in threads:
        thread.start()
    barrier.wait(timeout=5)
    for thread in threads:
        thread.join(timeout=5)
        assert not thread.is_alive()
    assert not errors
    assert len(futures) == 1000
    for future in futures:
        assert future.done()
        with pytest.raises(TaskCancelled if future.accepted else TaskRejected):
            future.result(timeout=0)


def test_shutdown_racing_submission_and_running_callback(ros):
    node, executor, context = ros
    tasks = DeferredExecutor(node)
    entered, release = Event(), Event()
    submitted = []

    def run():
        entered.set()
        return release.wait(timeout=3)

    with spinning(executor):
        running = tasks.submit(run)
        assert entered.wait(timeout=5)
        pending = tasks.submit(lambda: 1)
        producer = Thread(target=lambda: submitted.extend(
            tasks.submit(lambda: 1) for _ in range(100)))
        producer.start()
        context.shutdown()
        producer.join(timeout=5)
        assert not producer.is_alive()
        assert pending.done()
        assert all(future.done() for future in submitted)
        release.set()
        assert running.result(timeout=5)
    tasks.close()
