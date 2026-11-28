#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Return a typed application object from a deferred task through its future."""
from dataclasses import dataclass
from time import monotonic

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from rclpy_deferred import DeferredExecutor


@dataclass(frozen=True)
class Summary:
    """Normal Python values can be returned without ROS message conversion."""

    count: int
    mean: float


def summarize(values: list[float]) -> Summary:
    return Summary(len(values), sum(values) / len(values) if values else 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = Node('deferred_result_example')
    tasks = DeferredExecutor(node)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        # Pass a callable and its arguments. ROS executes summarize later and
        # stores its returned Summary object in the future without serialization.
        future = tasks.submit(summarize, [2.0, 4.0, 6.0])
        deadline = monotonic() + 5.0
        while not future.done() and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        # done() means the task finished. result() returns its value or raises
        # the task exception. Never wait for unfinished work in a ROS callback.
        result: Summary = future.result(timeout=0)
        node.get_logger().info(f'Count: {result.count}, mean: {result.mean}')
    finally:
        tasks.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
