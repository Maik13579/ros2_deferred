#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Focused example of callbacks, external producers, futures and queue policies."""
from threading import Thread
from time import monotonic

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from rclpy_deferred import DeferredCallback, DeferredExecutor, OverflowPolicy, QueueOptions


def main(args=None):
    rclpy.init(args=args)
    node = Node('deferred_example')
    group = MutuallyExclusiveCallbackGroup()
    # Predefined callbacks: post/submit provide arguments, not a new callable.
    basic = DeferredCallback(node, lambda: node.get_logger().info('Deferred callback'), group)

    def process(identifier: int, *, name: str) -> None:
        node.get_logger().info(f'{identifier}: {name}')

    typed = DeferredCallback(node, process, group)
    # General task queue: each call supplies a callable. The existing ROS
    # executor executes the work; this object starts no executor or threads.
    tasks = DeferredExecutor(node, group)
    latest = DeferredExecutor(node, group, QueueOptions(OverflowPolicy.KeepLatest, 1))
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        basic.post()
        typed.post(42, name='example')
        # Represents an existing application producer, not a library worker.
        producer = Thread(target=lambda: tasks.post(node.get_logger().info, 'External producer'))
        producer.start()
        producer.join()
        latest.post(lambda: None)
        latest.post(lambda: None)
        # Unlike DeferredCallback.submit (completion only), this future contains
        # the lambda's returned integer. It becomes ready when ROS runs the task.
        result = tasks.submit(lambda value: value * 2, 21)
        deadline = monotonic() + 5.0
        while monotonic() < deadline and any(
                item.pending() for item in (basic, typed, tasks, latest)):
            executor.spin_once(timeout_sec=0.05)
        # Execution is complete here, so reading the result cannot block.
        node.get_logger().info(f'Result: {result.result(timeout=0)}')
    finally:
        for item in (basic, typed, tasks, latest):
            item.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
