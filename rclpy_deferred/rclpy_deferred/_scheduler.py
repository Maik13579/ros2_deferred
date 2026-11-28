# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Guard-driven scheduling; no user work or future completion under queue locks."""
from collections import deque
from concurrent.futures import InvalidStateError
import inspect
from threading import Lock
from typing import Any, Callable, Optional
import weakref

from rclpy.callback_groups import CallbackGroup
from rclpy.exceptions import InvalidHandle
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .queue import OverflowPolicy, QueueOptions, TaskCancelled, TaskRejected

ErrorHandler = Callable[[BaseException], None]


def validate_callable(callback: Callable[..., Any]) -> None:
    """Only synchronous callables are supported by this guard callback API."""
    if not callable(callback) or inspect.iscoroutinefunction(callback):
        raise TypeError('a synchronous callable is required')


class _Invocation:
    def __init__(self, callback, args, kwargs, future=None):
        self.callback = callback
        self.args = args
        self.kwargs = kwargs
        self.future = future

    def cancel(self, rejected=False):
        if self.future is not None:
            error = TaskRejected('deferred task rejected') if rejected else TaskCancelled(
                'deferred task cancelled')
            try:
                self.future.set_exception(error)
            except InvalidStateError:
                # The caller may have cancelled its concurrent.futures.Future.
                pass

    def run(self):
        if self.future is not None and not self.future.set_running_or_notify_cancel():
            return
        try:
            result = self.callback(*self.args, **self.kwargs)
            if inspect.isawaitable(result):
                if inspect.iscoroutine(result):
                    result.close()
                raise TypeError('deferred callbacks must return synchronously')
        except BaseException as error:
            if self.future is None:
                raise
            self.future.set_exception(error)
        else:
            if self.future is not None:
                self.future.set_result(result)


class _Scheduler:
    def __init__(self, node: Node, callback_group: Optional[CallbackGroup],
                 options: QueueOptions, error_handler: Optional[ErrorHandler]):
        if not isinstance(options, QueueOptions):
            raise TypeError('options must be QueueOptions')
        self._lock = Lock()
        self._queue = deque()
        self._closed = False
        self._options = options
        self._error_handler = error_handler
        self._node = weakref.ref(node)
        self._context = node.context
        self._logger = node.get_logger()
        self._guard = None
        weak = weakref.ref(self)

        def dispatch():
            owner = weak()
            if owner is not None:
                owner._execute_one()

        self._guard = node.create_guard_condition(dispatch, callback_group=callback_group)
        # rclpy stores bound shutdown methods as WeakMethod, avoiding a context cycle.
        self._context.on_shutdown(self.close)

    def enqueue(self, invocation: _Invocation) -> bool:
        # The registered shutdown callback closes this queue. Do not call
        # Context.ok here: rclpy holds its context lock while cancellation done
        # callbacks may recursively submit work from shutdown.
        discarded = None
        cancelled = deque()
        accepted = False
        with self._lock:
            if not self._closed:
                full = self._options.capacity > 0 and len(self._queue) >= self._options.capacity
                if not (full and self._options.policy is OverflowPolicy.DropNewest):
                    self._queue.append(invocation)
                    if full:
                        discarded = self._queue.popleft()
                    accepted = True
                    if invocation.future is not None:
                        invocation.future._accepted = True
                    if not self._notify_locked():
                        cancelled, self._queue = self._queue, cancelled
        if not accepted:
            invocation.cancel(rejected=True)
        if discarded is not None:
            discarded.cancel()
        for item in cancelled:
            item.cancel()
        if cancelled:
            self._logger.error('Deferred guard became unavailable; closing scheduler')
            self.close()
        return accepted

    def _notify_locked(self) -> bool:
        try:
            self._guard.trigger()
            return True
        except (InvalidHandle, RuntimeError, ExternalShutdownException):
            self._closed = True
            return False

    def pending(self) -> int:
        with self._lock:
            return len(self._queue)

    def clear(self) -> int:
        with self._lock:
            cancelled, self._queue = self._queue, deque()
        for item in cancelled:
            item.cancel()
        return len(cancelled)

    def close(self) -> None:
        with self._lock:
            self._closed = True
            cancelled, self._queue = self._queue, deque()
            guard, self._guard = self._guard, None
        for item in cancelled:
            item.cancel()
        if guard is not None:
            node = self._node()
            try:
                if node is None or not node.destroy_guard_condition(guard):
                    guard.destroy()
            except (InvalidHandle, RuntimeError):
                # Node/context destruction can already have finalized the handle.
                pass

    def _execute_one(self) -> None:
        cancelled = deque()
        with self._lock:
            if self._closed or not self._queue:
                return
            invocation = self._queue.popleft()
            # Rearm before user code so reentrant groups may execute concurrently.
            if self._queue and not self._notify_locked():
                cancelled, self._queue = self._queue, cancelled
        for item in cancelled:
            item.cancel()
        if cancelled:
            self._logger.error('Deferred guard became unavailable; closing scheduler')
            self.close()
        try:
            invocation.run()
        except BaseException as error:
            try:
                if self._error_handler is not None:
                    self._error_handler(error)
                else:
                    self._logger.error(f'Posted task failed: {error!r}')
            except BaseException as handler_error:
                self._logger.error(f'Deferred error handler failed: {handler_error!r}')

    def __del__(self):
        if hasattr(self, '_guard'):
            self.close()
