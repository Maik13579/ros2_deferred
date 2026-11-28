#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Member-owned deferred callbacks and tasks in a ROS node class."""
from time import monotonic

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from rclpy_deferred import DeferredCallback, DeferredExecutor


class ProcessingNode(Node):
    """Callbacks share a group so updates to processed are serialized."""

    def __init__(self):
        super().__init__('deferred_class_example')
        self.processed = 0
        self.group = MutuallyExclusiveCallbackGroup()
        # Bind process once. Later post/submit calls supply only its arguments.
        self.deferred_callback = DeferredCallback(self, self.process, self.group)
        # Accept a different callable on each post/submit. This creates a queue
        # attached to this node, not a ROS executor or additional worker threads.
        self.deferred_tasks = DeferredExecutor(self, self.group)

    def process(self, identifier: int, *, name: str) -> None:
        self.processed = identifier
        self.get_logger().info(f'{identifier}: {name}')

    def close(self) -> None:
        self.deferred_callback.close()
        self.deferred_tasks.close()


def main(args=None):
    rclpy.init(args=args)
    node = ProcessingNode()
    # This is the actual ROS executor that runs both deferred queues.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        # Calls the predefined node.process(42, name=...). This future reports
        # completion only; DeferredCallback.submit discards callback return values.
        completed = node.deferred_callback.submit(42, name='class example')
        deadline = monotonic() + 5.0
        while not completed.done() and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        completed.result(timeout=0)  # None on success; raises if process failed.
        # Choose the callable for this task. DeferredExecutor.submit preserves
        # its return value: this future contains the integer node.processed.
        result = node.deferred_tasks.submit(lambda: node.processed)
        while not result.done() and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        node.get_logger().info(f'Processed id: {result.result(timeout=0)}')
    finally:
        node.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
