# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Reusable callback with ParamSpec-preserved positional and keyword arguments."""
from typing import Callable, Generic, Optional, ParamSpec, TypeVar

from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node

from ._scheduler import ErrorHandler, validate_callable
from .deferred_executor import DeferredExecutor
from .queue import QueueOptions, SubmissionFuture

P = ParamSpec('P')
R = TypeVar('R')


class DeferredCallback(Generic[P, R]):
    """Schedule a predefined synchronous callback with reference-owned arguments.

    Mutations before execution are visible; callers must synchronize shared data.
    ParamSpec preserves the supplied callback signature for post and submit.
    submit preserves the callback's return type and result; post discards it.
    """

    def __init__(self, node: Node, callback: Callable[P, R],
                 callback_group: Optional[CallbackGroup] = None,
                 options: QueueOptions = QueueOptions(),
                 error_handler: Optional[ErrorHandler] = None) -> None:
        validate_callable(callback)
        self._callback = callback
        self._executor = DeferredExecutor(node, callback_group, options, error_handler)

    def post(self, *args: P.args, **kwargs: P.kwargs) -> bool:
        """Retain argument references until execution or cancellation."""
        return self._executor.post(self._callback, *args, **kwargs)

    def submit(self, *args: P.args, **kwargs: P.kwargs) -> SubmissionFuture[R]:
        """Return a future containing the predefined callback's result or exception."""
        return self._executor.submit(self._callback, *args, **kwargs)

    def pending(self) -> int:
        """Return pending invocation count."""
        return self._executor.pending()

    def clear(self) -> int:
        """Cancel pending invocations; allow future submissions."""
        return self._executor.clear()

    def close(self) -> None:
        """Cancel pending invocations and deregister without waiting for running work."""
        self._executor.close()

    def __enter__(self) -> 'DeferredCallback[P, R]':
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
