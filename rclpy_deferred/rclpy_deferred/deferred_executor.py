# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Arbitrary synchronous tasks dispatched through an existing ROS executor."""
from typing import Callable, Optional, ParamSpec, TypeVar

from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node

from ._scheduler import _Invocation, _Scheduler, ErrorHandler, validate_callable
from .queue import QueueOptions, SubmissionFuture

P = ParamSpec('P')
R = TypeVar('R')


class DeferredExecutor:
    """Schedule tasks on the node's executor, using its configured callback group.

    No executor or worker is created. Arguments and callables are retained by
    reference. Close before destroying the node. Running callbacks finish after
    close; queue operations do not wait for them. Supports use as a context manager.
    """

    def __init__(self, node: Node, callback_group: Optional[CallbackGroup] = None,
                 options: QueueOptions = QueueOptions(),
                 error_handler: Optional[ErrorHandler] = None) -> None:
        self._scheduler = _Scheduler(node, callback_group, options, error_handler)

    def post(self, callback: Callable[P, object], /,
             *args: P.args, **kwargs: P.kwargs) -> bool:
        """Schedule one invocation; return whether it was accepted."""
        validate_callable(callback)
        return self._scheduler.enqueue(_Invocation(callback, args, kwargs))

    def submit(self, callback: Callable[P, R], /,
               *args: P.args, **kwargs: P.kwargs) -> SubmissionFuture[R]:
        """Return a future carrying acceptance, result, or rejection/cancellation."""
        validate_callable(callback)
        future: SubmissionFuture[R] = SubmissionFuture()
        self._scheduler.enqueue(_Invocation(callback, args, kwargs, future))
        return future

    def pending(self) -> int:
        """Return queued invocations, excluding currently executing work."""
        return self._scheduler.pending()

    def clear(self) -> int:
        """Cancel queued invocations and return their count; permit further work."""
        return self._scheduler.clear()

    def close(self) -> None:
        """Idempotently cancel pending work, reject submissions and deregister."""
        self._scheduler.close()

    def __enter__(self) -> 'DeferredExecutor':
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
