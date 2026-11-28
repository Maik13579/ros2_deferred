# ros2_deferred

Schedule deferred callbacks and arbitrary tasks directly on an existing ROS 2
executor. The library targets ROS 2 Jazzy and Lyrical and provides independent
C++ and Python packages with matching queue and lifecycle semantics.

Applications often need to hand work from an external producer or a ROS callback
to an executor-managed callback group. ros2_deferred provides that handoff without
adding worker threads, polling timers, topics, services, serialization or DDS
communication. The application supplies the node and spins its executor.

- [rclcpp_deferred](rclcpp_deferred/README.md): typed callbacks, move-only tasks,
  owned arguments and futures, using `rclcpp::Waitable` and `rclcpp::GuardCondition`.
- [rclpy_deferred](rclpy_deferred/README.md): signature-preserving callbacks,
  positional/keyword arguments and futures, using `Node.create_guard_condition()`.
- [ros2_deferred_examples](ros2_deferred_examples): standalone and class-based ROS
  node examples in both languages. Examples are separate from the library packages.

`DeferredCallback` repeatedly schedules one predefined function. `DeferredExecutor`
accepts a callable per task. Both preserve return values through `submit()` and
rely on the application's ROS executor to run the work.

Each instance owns a thread-safe queue and a guard condition. Guard conditions
wake the executor; the queue retains invocations even when notifications merge.
One invocation is extracted per execution. Standard wait-set-based single-threaded
and multithreaded executors and both callback group types are supported.
C++ also supports event-based executors through coalesced waitable notifications.
Python requires a wait-set-based executor.

```cpp
#include <rclcpp_deferred/rclcpp_deferred.hpp>

// node is a ROS node reference, pointer or shared_ptr.
auto callback = rclcpp_deferred::create_deferred_callback(
  node, [](int id, const std::string & name) { return name + ": " + std::to_string(id); });
bool accepted = callback->post(42, "example");  // Discards the callback's result.
auto description = callback->submit(42, "example");  // Submission<std::string>.

auto tasks = rclcpp_deferred::create_deferred_executor(node);
auto future = tasks->submit([] { return 42; });
// After execution: description.get() == "example: 42"; future.get() == 42.
```

```python
from rclpy_deferred import DeferredCallback, DeferredExecutor

def describe(identifier: int, *, name: str) -> str:
    return f'{name}: {identifier}'

callback = DeferredCallback(node, describe)
accepted = callback.post(42, name='example')  # Discards the callback's result.
description = callback.submit(42, name='example')  # SubmissionFuture[str].
tasks = DeferredExecutor(node)
future = tasks.submit(lambda: 42)
# After execution: description.result() == 'example: 42'; future.result() == 42.
# Immediate acceptance: description.accepted and future.accepted.
```

Queues default to unbounded `KeepAll`. `DropOldest`, `DropNewest` and `KeepLatest`
provide bounded alternatives. Rejected and cancelled tasks always settle their
futures. Close instances before destroying their node. Running work finishes;
queued work is cancelled. Blocking on an unfinished future inside a ROS callback
can deadlock its executor or callback group.

Licensed under the [Apache License, Version 2.0](LICENSE). Copyright 2026 Maik Knof.
