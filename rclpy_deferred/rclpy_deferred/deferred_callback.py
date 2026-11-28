# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Reusable callback with ParamSpec-preserved positional and keyword arguments."""
from typing import Callable, Generic, Optional, ParamSpec

from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node

from ._scheduler import ErrorHandler, validate_callable
from .deferred_executor import DeferredExecutor
from .queue import QueueOptions, SubmissionFuture

P = ParamSpec('P')


class DeferredCallback(Generic[P]):
    """Schedule a predefined synchronous callback with reference-owned arguments.

    Mutations before execution are visible; callers must synchronize shared data.
    ParamSpec preserves the supplied callback signature for post and submit.
    The callback's return value is discarded, including for submit (a None result).
    """

    def __init__(self, node: Node, callback: Callable[P, object],
                 callback_group: Optional[CallbackGroup] = None,
                 options: QueueOptions = QueueOptions(),
                 error_handler: Optional[ErrorHandler] = None) -> None:
        validate_callable(callback)
        self._callback = callback
        self._executor = DeferredExecutor(node, callback_group, options, error_handler)

    def post(self, *args: P.args, **kwargs: P.kwargs) -> bool:
        """Retain argument references until execution or cancellation."""
        return self._executor.post(self._callback, *args, **kwargs)

    def submit(self, *args: P.args, **kwargs: P.kwargs) -> SubmissionFuture[None]:
        """Return completion of the predefined callback; discard its result."""
        callback = self._callback

        def invoke() -> None:
            result = callback(*args, **kwargs)
            # The executor validates dynamic awaitables; preserve them for that check.
            from inspect import isawaitable
            if isawaitable(result):
                if hasattr(result, 'close'):
                    result.close()
                raise TypeError('deferred callbacks must return synchronously')

        return self._executor.submit(invoke)

    def pending(self) -> int:
        """Return pending invocation count."""
        return self._executor.pending()

    def clear(self) -> int:
        """Cancel pending invocations; allow future submissions."""
        return self._executor.clear()

    def close(self) -> None:
        """Cancel pending invocations and deregister without waiting for running work."""
        self._executor.close()

    def __enter__(self) -> 'DeferredCallback[P]':
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
