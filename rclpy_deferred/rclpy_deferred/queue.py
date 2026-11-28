# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Queue configuration and observable task outcomes shared by the public APIs."""
from concurrent.futures import Future
from dataclasses import dataclass
from enum import Enum
from typing import Generic, TypeVar

R = TypeVar('R')


class OverflowPolicy(Enum):
    """Policy for pending work; currently executing tasks are excluded."""

    KeepAll = 'keep_all'
    DropOldest = 'drop_oldest'
    DropNewest = 'drop_newest'
    KeepLatest = 'keep_latest'


@dataclass(frozen=True)
class QueueOptions:
    """KeepAll requires 0, KeepLatest 1, bounded policies a positive capacity."""

    policy: OverflowPolicy = OverflowPolicy.KeepAll
    capacity: int = 0

    def __post_init__(self) -> None:
        if not isinstance(self.policy, OverflowPolicy):
            raise ValueError('policy must be an OverflowPolicy')
        if type(self.capacity) is not int or self.capacity < 0:
            raise ValueError('capacity must be a nonnegative integer')
        if self.policy is OverflowPolicy.KeepAll:
            valid = self.capacity == 0
        elif self.policy is OverflowPolicy.KeepLatest:
            valid = self.capacity == 1
        else:
            valid = self.capacity > 0
        if not valid:
            raise ValueError('invalid deferred queue policy/capacity combination')


class TaskRejected(RuntimeError):
    """The invocation was never accepted (closure or DropNewest overflow)."""


class TaskCancelled(RuntimeError):
    """Accepted work was removed before execution."""


class SubmissionFuture(Future[R], Generic[R]):
    """concurrent.futures.Future with immediate queue acceptance information.

    result(timeout) blocks. Completion callbacks run inline on the thread settling
    the future, outside ROS callback-group guarantees. Explicit Future.cancel()
    uses the standard CancelledError; queue cancellation uses TaskCancelled.
    """

    def __init__(self) -> None:
        super().__init__()
        self._accepted = False

    @property
    def accepted(self) -> bool:
        """Whether the invocation entered the queue (even if subsequently evicted)."""
        return self._accepted
