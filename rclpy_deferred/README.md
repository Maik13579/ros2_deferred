# rclpy_deferred

Schedule synchronous Python callbacks and arbitrary tasks on an existing ROS 2
node's executor. Supported distributions are Jazzy and Lyrical, using standard
wait-set-based executors. No extra executor, worker threads, polling timer, ROS
communication interface or task serialization is introduced.

## Which API to use

Use `DeferredCallback` when the same function handles each invocation: processing
frames, applying updates or handling events from an external producer. Bind the
function once; later submissions supply only its arguments.

Use `DeferredExecutor` for varied tasks. Each submission supplies the function
to run. Both APIs preserve return values through `submit()`.

| Operation | `DeferredCallback(node, process)` | `DeferredExecutor(node)` |
|---|---|---|
| Function selection | `process` is bound at construction | Choose a callable on every submission |
| Fire and forget | `callback.post(*args, **kwargs)` | `tasks.post(function, *args, **kwargs)` |
| Future | `callback.submit(...)` preserves the callback's return value | `tasks.submit(function, ...)` preserves the function's return value |

Given an existing ROS node named `node`:

```python
from rclpy_deferred import DeferredCallback, DeferredExecutor

def process(identifier: int, *, name: str) -> str:
    return f'{name}: {identifier}'

def calculate(value: int) -> int:
    return value * 2

callback = DeferredCallback(node, process)
description = callback.submit(42, name='example')  # Schedules process(...).

tasks = DeferredExecutor(node)
answer = tasks.submit(calculate, 21)  # Schedules calculate(21).

# After the application's ROS executor has executed both invocations:
description.result()  # 'example: 42': the predefined callback's return value.
answer.result()       # 42: the task's return value.
```

Both use the same scheduling machinery and callback-group rules.
`DeferredExecutor` is a task queue attached to a node, not the ROS event loop.
The application still creates and spins its `SingleThreadedExecutor` or
`MultiThreadedExecutor`. The utility creates no executor or worker threads.

## DeferredCallback

`DeferredCallback` stores a predefined callback. `ParamSpec` preserves its
positional and keyword parameter types; a return type variable preserves its
result type as `SubmissionFuture[R]` for static analysis and IDE completion.
The package includes a `py.typed` marker. Runtime argument validation follows
normal Python invocation rules.

```python
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy_deferred import DeferredCallback

group = MutuallyExclusiveCallbackGroup()

def process(identifier: int, *, name: str) -> str:
    return f'{name}: {identifier}'

callback = DeferredCallback(node=node, callback=process, callback_group=group)
accepted = callback.post(42, name='example')
result = callback.submit(43, name='next')  # SubmissionFuture[str]
```

Zero arguments and any number of positional and keyword arguments are supported.
`post()` returns acceptance and discards the callback's result. `submit()` returns
a future containing its result or exception. A callback returning `None` provides
completion only. Returned objects are retained by reference, without implicit
copying, and remain available through the future after the instance is closed.

## DeferredExecutor

`DeferredExecutor(node, callback_group=None, options=QueueOptions(),
error_handler=None)` schedules arbitrary synchronous callables and arguments.
A missing group selects the node's default callback group.

```python
from rclpy_deferred import DeferredExecutor

tasks = DeferredExecutor(node, callback_group=group)
accepted = tasks.post(update_map)
future = tasks.submit(lambda value, *, factor: value * factor, 21, factor=2)
# After execution: future.result() == 42; acceptance is future.accepted.
```

Both APIs support context managers. Explicitly close them before destroying the
node. Keep the instance alive while it accepts work.

```python
with DeferredExecutor(node, callback_group=group) as tasks:
    accepted = tasks.post(update_map)
    # The application spins its existing executor during the instance's lifetime.
```

Callbacks must be regular Python functions (`def`) or callable objects.
`async def` coroutine functions and callbacks returning awaitables are unsupported.
`post()` and `submit()` queue work without waiting for it to finish; the ROS
executor later calls the function and runs it until it returns. Coroutine
functions are rejected at submission; dynamically returned awaitables fail during
execution. Submitted failures reach their futures; posted failures follow the
error policy below.

## Queue configuration and common methods

`QueueOptions(policy=OverflowPolicy.KeepAll, capacity=0)` uses the same validation
and overflow rules as the C++ package. Invalid combinations, unknown policies,
negative capacities and non-integer capacities raise `ValueError`. Booleans are
not capacities.

| Policy | Required capacity | Full queue behavior |
|---|---|---|
| `KeepAll` | `0` | Unbounded retention |
| `DropOldest` | Positive | Cancel oldest pending invocation; accept incoming work |
| `DropNewest` | Positive | Reject incoming work |
| `KeepLatest` | `1` | Cancel previous pending invocation; retain incoming work |

```python
from rclpy_deferred import OverflowPolicy, QueueOptions

latest = DeferredExecutor(
    node, callback_group=group,
    options=QueueOptions(OverflowPolicy.KeepLatest, capacity=1))
```

| Method | Result and semantics |
|---|---|
| `post(...)` | `bool`: whether the invocation entered the queue |
| `submit(...)` | `SubmissionFuture[R]` containing the callback or task result |
| `pending()` | Number of queued invocations, excluding extracted/running work |
| `clear()` | Cancel queued work and return its count; continue accepting work |
| `close()` | Cancel pending work, reject submissions and deregister |

Acceptance is historical; accepted work may subsequently be evicted or cancelled.
FIFO means queue extraction order within one instance. Reentrant callbacks may
finish in a different order. Relative execution order between different instances
or other ROS callbacks is unspecified. Running work does not consume capacity.

## Argument references

The queue retains the callable and argument objects by reference. It does not
implicitly copy their contents. Mutating an argument before execution changes
what the callback observes. The positional tuple and keyword mapping are created
by the Python call, but their contained objects retain identity.

```python
values = [1]
callback = DeferredCallback(node, lambda data: print(data))
callback.post(values)
values.append(2)  # The callback sees [1, 2] if it executes after this mutation.
```

References are released after execution or cancellation, subject to references
held by the application, futures or exception tracebacks. Synchronize shared data
when producers and callbacks can run concurrently. Bound methods retain their
owning objects. A node storing a deferred callback bound to itself forms an
application reference cycle: use explicit `close()` as part of node teardown.

## Futures and exception handling

`SubmissionFuture[R]` extends `concurrent.futures.Future[R]` with a read-only
`accepted` property. It supports `result(timeout)`, `exception(timeout)`,
`done()`, `cancel()` and `add_done_callback()`.

- Exceptions from submitted callables are stored in the future.
- Rejected work completes immediately with `TaskRejected`.
- Overflow eviction, clearing, closure, destruction and context shutdown complete
  pending work with `TaskCancelled`.
- Explicit `future.cancel()` follows standard `concurrent.futures` semantics:
  `CancelledError` is raised by `result()`, and the callable is skipped if it has
  not begun running. Its queue slot remains until extraction or queue cleanup.
- Posted exceptions are contained and logged through the node logger. An optional
  `error_handler(exception)` replaces default logging; handler exceptions are
  contained and logged. Reentrant groups can invoke handlers concurrently.

If a guard trigger fails, the queue closes and accepted pending work is cancelled,
including the invocation that caused the failure. Memory allocation failures can raise during submission.

Completion callbacks execute inline on the thread settling or cancelling a
future, including producer, cleanup and shutdown threads. They run outside the
queue lock and are not subject to the ROS callback group. They may submit work
recursively, but should remain short and avoid waiting for executor progress.

These futures are `concurrent.futures.Future` objects and are not directly
awaitable. Spin the existing executor and observe `done()`, or use
`result(timeout)` from an appropriate external thread.
Blocking `result()` inside a ROS callback can deadlock a single-threaded executor
or a shared mutually exclusive group. Extra executor threads alone do not solve
callback-group deadlocks.

## Callback groups, thread safety and lifecycle

`Node.create_guard_condition()` registers each scheduler with its callback group.
Mutually exclusive groups serialize deferred callbacks with other callbacks in
that group. Reentrant groups allow overlapping invocations under a
`MultiThreadedExecutor`; Python's GIL still limits CPU-bound Python parallelism.

Queue operations and lifecycle state are protected by a mutex. User callbacks,
error handlers, future completion and payload finalizers run outside that mutex.
Calls may briefly contend on internal locks; submission does not wait for
callbacks to finish. Guard notifications merge, so the queue tracks pending work
and retriggers the guard before user code when more work remains. Each guard
callback extracts one invocation. rclpy handles notification preservation during
wait-set reconstruction and callback-group exclusion.

`close()` is idempotent and nonblocking with respect to running user callbacks.
Extraction marks the start of an invocation; extracted callbacks may start or
finish after closure. Their callable and arguments remain alive. Closing inside
a callback and recursive submission are supported. Context shutdown closes
pending work without interrupting currently executing user code.

Stop producers, close instances and finish running callbacks before destroying
the node or callback-owned state. Closing is safe after node destruction, but
node destruction itself does not cancel its deferred queue. Removing a node from
an executor or stopping spinning leaves work pending until spinning resumes or
closure cancels it. Weak dispatch, weak shutdown registration and weak node
references avoid library-created ownership cycles. Garbage collection performs
best-effort cleanup; explicit closure provides predictable resource release.

## Executor compatibility and limitations

`SingleThreadedExecutor` and `MultiThreadedExecutor` are supported. Queued work can
survive node removal and reassociation with another standard executor after
spinning stops. Concurrent spinning of a node in multiple executors is unsupported.

**Event executor:** unsupported because the upstream Python event executor
rejects guard conditions. Use `SingleThreadedExecutor` or `MultiThreadedExecutor`.
Custom coroutine execution models are outside the supported executor set.

Compared with `rclpy.Executor.create_task()`, this API registers a node entity and
honors a configured callback group. It also supplies overflow policies, pending
counts, clearing, explicit closure and terminal rejection/cancellation outcomes.
`create_task()` accepts coroutine work and schedules executor tasks directly;
this library schedules synchronous work through a guard condition instead.

Slow callbacks delay executor work. KeepAll is unbounded. There are mutexes and
allocations, and no deterministic scheduling or hard real-time guarantee.

## Executable examples

The separate `ros2_deferred_examples` package contains:

- `deferred_python`: typed and zero-argument callbacks, keyword arguments,
  external-thread submission, callback groups, futures and KeepLatest.
- `class_node_python`: a `Node` subclass storing `DeferredCallback(self,
  self.process, ...)` and a `DeferredExecutor` as members, returning results from
  both APIs with explicit cleanup.
- `result_python`: a task returning a typed `Summary` dataclass through
  `future.result()`.

Apache-2.0. Copyright 2026 Maik Knof.
