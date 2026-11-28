# rclcpp_deferred

C++17 utilities for scheduling synchronous callbacks on an existing ROS 2 node's
executor. Include `<rclcpp_deferred/rclcpp_deferred.hpp>`. The exported CMake target
is `rclcpp_deferred::rclcpp_deferred`. Supported ROS 2 distributions are Jazzy and
Lyrical, using standard wait-set-based or supported event-based executors.

## Which API to use

Use `DeferredCallback<R(Args...)>` when one function handles a recurring kind of
work: processing frames, applying updates or handling events from an external
producer. Bind that function once; each submission supplies its arguments.

Use `DeferredExecutor` when each task may call a different function. Supply the
callable with each submission. Both APIs preserve return values through `submit()`.

| Operation | `DeferredCallback<R(Args...)>` | `DeferredExecutor` |
|---|---|---|
| Function selection | Once, during construction | On every submission |
| Fire and forget | `callback->post(args...)` | `tasks->post(function, args...)` |
| Future | `callback->submit(args...)`: callback's return value | `tasks->submit(function, args...)`: callable's return value |

Both use the same queue and callback-group integration. `DeferredExecutor` is a
task submission interface, not a ROS executor: the application's
`rclcpp::executors::SingleThreadedExecutor`, `MultiThreadedExecutor` or supported
event executor runs the work. Neither utility starts worker threads.

## DeferredCallback

`DeferredCallback<R(Args...)>` stores a predefined callable and accepts any number of
typed arguments, including none. Factory functions register the internal waitable
with the node and selected callback group. Node references, pointers and
`shared_ptr`s are accepted; passing `this` works in a composable node constructor
without `shared_from_this()`.

```cpp
auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
auto callback = rclcpp_deferred::create_deferred_callback(
  node,
  [](int id, const std::string & name) { return name + ": " + std::to_string(id); },
  group);

bool accepted = callback->post(42, "example");
auto result = callback->submit(43, "next");  // Submission<std::string>
// After executor execution: result.get() == "next: 43".
```

`Args...` must be decayed value types. `post(Values&&...)` and `submit(Values&&...)`
construct owned `Args...` using perfect forwarding. Argument count and callable
compatibility are checked at compile time. The factory infers argument types and
`R` from ordinary functions and lambdas, including `void` and move-only results.
Argument types are decayed for owned storage: a `const std::string &` parameter
produces an owned `std::string` argument. `submit()` returns
`Submission<R>` containing the result or exception. `post()` discards the result
and returns acceptance. The predefined callable may itself be move-only.

Explicit declarations use the complete function signature:

```cpp
std::shared_ptr<rclcpp_deferred::DeferredCallback<std::string(int, std::string)>> callback;
std::shared_ptr<rclcpp_deferred::DeferredCallback<void()>> notification;
```

Generic lambdas and overloaded function objects have no unique argument list.
Supply explicit owned argument types to select an invocation:

```cpp
auto twice = rclcpp_deferred::create_deferred_callback<int>(
  node, [](auto value) { return value * 2; });
auto result = twice->submit(21);  // Submission<int>
```

A generic or overloaded callable invocable without arguments also supports the
zero-argument factory form. Bind member functions to an instance through a lambda
before using deduction. C++ member variables require a declared type; the factory
return type can be inferred with `auto` for local variables.

## DeferredExecutor

`DeferredExecutor` submits arbitrary callables to the same scheduling primitive.
It creates neither a ROS executor nor threads. Construction and factory arguments
are `(node, callback_group = nullptr, options = {}, error_handler = {})`.
An advanced constructor accepts node base and waitables interfaces explicitly.

```cpp
auto tasks = rclcpp_deferred::create_deferred_executor(node, group);
bool accepted = tasks->post([] { update_map(); });
auto answer = tasks->submit([](int value) { return value * 2; }, 21);
auto owned_result = tasks->submit(
  [data = std::make_unique<LargeObject>()]() mutable { return std::move(data); });
```

Callable and argument values are decayed and owned, then invoked once with moved
values. Move-only arguments, move-only results and move-only callables are
supported. Callables invocable only as lvalues and non-owning references can be
passed explicitly using `std::ref`; their lifetimes remain the caller's
responsibility.

## Queue configuration and common methods

`QueueOptions{policy, capacity}` has identical rules in both language packages.
The default is `{OverflowPolicy::KeepAll, 0}`. Invalid combinations throw
`std::invalid_argument` at construction.

| Policy | Required capacity | Full queue behavior |
|---|---|---|
| `KeepAll` | `0` | Unbounded retention |
| `DropOldest` | Positive | Cancel oldest pending invocation; accept incoming work |
| `DropNewest` | Positive | Reject incoming work |
| `KeepLatest` | `1` | Cancel previous pending invocation; retain incoming work |

```cpp
auto latest = rclcpp_deferred::create_deferred_executor(
  node, group, {rclcpp_deferred::OverflowPolicy::KeepLatest, 1});
```

| Method | Result and semantics |
|---|---|
| `post(...)` | `bool`: whether this invocation was accepted |
| `submit(...)` | `Submission<R>` containing the callback or task result |
| `pending()` | Queue size, excluding extracted/running invocations |
| `clear()` | Cancel queued invocations; return their count; keep accepting work |
| `close()` | Cancel queued invocations, reject further work and deregister |

Acceptance is historical: accepted work can later be evicted or cancelled. FIFO
refers to extraction order within one instance. Reentrant execution may complete
in a different order. Relative ordering between different instances or other ROS
entities is unspecified. Capacity counts only queued work.

## Ownership and moves

Queued callables and arguments live until execution, eviction, clearing or
closure. Values are copied from lvalues or moved from rvalues. Callback references
to stored arguments are valid only for that invocation unless the callback moves
or copies them into longer-lived storage. Passing a pointer does not extend the
pointed object's lifetime.

```cpp
auto consume = rclcpp_deferred::create_deferred_callback(
  node, [](std::unique_ptr<LargeObject> object) { process(std::move(object)); }, group);
auto object = std::make_unique<LargeObject>();
consume->post(std::move(object));  // Transfers ownership without copying contents.
```

Submitting a moved value may consume it even when the queue rejects the task;
acceptance is decided after constructing its owned invocation. Keep the returned
owner alive for as long as submissions are needed. Capturing a `shared_ptr` to an
owner in its own queued work creates an application ownership cycle; close or
clear it explicitly or capture a `weak_ptr` instead.

## Futures and exceptions

`Submission<R>` contains public `bool accepted` and `std::future<R> future`, plus
`get()`, `wait()`, `wait_for()` and `valid()` convenience methods. It is move-only.
Use `.future` for APIs requiring an actual `std::future`. For both classes,
`R = void` provides completion only. `get()` transfers move-only results to the
caller. Reference results borrow their referent; its lifetime remains the caller's
responsibility. Do not return references to invocation-owned arguments.

- Callable exceptions from `submit()` are stored in the future.
- Rejected submissions complete immediately with `TaskRejected`.
- Eviction, `clear()`, `close()`, destruction and context shutdown complete pending
  submissions with `TaskCancelled`.
- Posted exceptions are contained and logged. An optional
  `ErrorHandler(std::exception_ptr)` replaces default logging; exceptions from the
  handler are also contained and logged. Reentrant groups may call handlers
  concurrently.

Notification failure closes the queue and cancels pending work, including the
accepted invocation that caused the failure. Allocation or argument-construction failures can throw
from submission before acceptance.

`get()` and `wait()` block. Waiting for unfinished work from a callback can
prevent that work from running, especially in a single-threaded executor or a
shared mutually exclusive group. Prefer returning from the initiating callback
and handling completion later. Extra executor threads alone do not solve
callback-group deadlocks. An instance never waits for its callbacks to finish.

## Callback groups and lifecycle

A null group uses the node's default group. Explicit groups must belong to the
node. Mutually exclusive groups serialize deferred work with other callbacks in
that group. Reentrant groups permit concurrent invocations with a multithreaded
executor; the application must protect shared callback state.

Queue operations are thread-safe and permit recursive submission. Invocations,
error handlers, future completion and payload destruction occur outside the
queue mutex. Calls may briefly contend on internal mutexes; submission never
waits for callback completion. Do not destroy the public owner concurrently with
a method call on it; retain a `shared_ptr` for each submitting thread.

`close()` is idempotent. Extraction in the executor marks the start of an
invocation. A callback extracted before `close()` may start or finish afterward;
its callable and payload remain alive independently of the public owner. Closing
inside a callback is supported. Destruction closes the instance. Context shutdown
closes pending work through a weak shutdown callback; it does not interrupt user
code already executing.

Stop producers, close instances and let running callbacks finish before
destroying the node or application state captured by callbacks. Closing remains
safe if the node has already been destroyed, but node destruction itself is not a
queue cancellation event. Removing a node from an executor or stopping spinning
leaves its queue pending until spinning resumes or the instance is closed.

## Executor integration and limitations

Each instance registers an internal `rclcpp::Waitable` backed by a
`rclcpp::GuardCondition`. The queue is authoritative because guard notifications
can merge. Pending work is rearmed on extraction and wait-set reconstruction;
reconstruction avoids repeated triggers while a mutually exclusive group is busy.
User work runs only in `execute()`, one queued invocation per call. Selection via
`take_data()` leaves work queued, allowing cancellation before execution without
stranding a future.

`SingleThreadedExecutor` and `MultiThreadedExecutor` are supported. Nodes and
callback groups may be removed and later associated with another wait-set-based
executor after spinning has stopped. A waitable cannot belong to multiple wait
sets concurrently.

`rclcpp::experimental::executors::EventsExecutor` is supported with its default
shared-thread timer configuration. Its callbacks run serially. Enabling separate
timer execution can bypass callback-group exclusion in that upstream executor;
use the default configuration when deferred work shares state with timers.
Where available, `rclcpp::executors::EventsCBGExecutor` uses the same listener
integration and provides callback-group-aware multithreading. Some released
versions, including Jazzy rclcpp 28.1.23, can delay newly ready reentrant work
until an already running callback in the group finishes. This upstream executor
limitation also affects native ROS callbacks. Use `MultiThreadedExecutor` when
that overlap is required, or an rclcpp build containing the
[upstream reentrant wakeup fix](https://github.com/ros2/rclcpp/pull/3431).

Event executors register `set_on_ready_callback()` and consume entity 0 through
`take_data_by_entity_id()`. Notifications coalesce to one outstanding event,
then execution rearms queued work before invoking user code. The listener is
serialized with unregistration and never called with the queue mutex held.
Pending work is announced when a listener is registered, including after moving
from a wait-set-based executor. Stop spinning and remove the node before moving
it to another executor.

Custom executors must honor ROS callback-group selection and call the waitable's
`execute()` even when `take_data()` returns null.

Callbacks run to completion and can delay other executor work. KeepAll is
unbounded. The implementation uses mutexes and dynamic allocation; it provides
no lock-free, deterministic scheduling or hard real-time guarantees.

## Executable examples

The separate `ros2_deferred_examples` package contains:

- `deferred_cpp`: typed/zero-argument callbacks, an external producer, futures,
  callback groups, KeepLatest and ownership transfer of a million-element vector.
- `class_node_cpp`: a node subclass with member-owned scheduling created using
  `this` in its constructor, returning values from both bound callbacks and tasks.
  The same pattern applies to components.
- `result_cpp`: an event-executor task returning a `Summary` struct through its
  future, with `unique_ptr` input ownership.

Apache-2.0. Copyright 2026 Maik Knof.
