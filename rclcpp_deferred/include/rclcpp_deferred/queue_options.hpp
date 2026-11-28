// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef RCLCPP_DEFERRED__QUEUE_OPTIONS_HPP_
#define RCLCPP_DEFERRED__QUEUE_OPTIONS_HPP_

#include <cstddef>
#include <stdexcept>

namespace rclcpp_deferred
{
/// Overflow applies only to pending work; running invocations are excluded.
enum class OverflowPolicy {KeepAll, DropOldest, DropNewest, KeepLatest};

/// KeepAll requires capacity 0, KeepLatest 1, bounded policies a positive value.
struct QueueOptions
{
  OverflowPolicy policy{OverflowPolicy::KeepAll};
  std::size_t capacity{0};
  void validate() const;
};

/// An invocation was never accepted (closed queue or DropNewest overflow).
class TaskRejected : public std::runtime_error
{
public:
  TaskRejected() : std::runtime_error("deferred task rejected") {}
};

/// An accepted invocation was removed before execution.
class TaskCancelled : public std::runtime_error
{
public:
  TaskCancelled() : std::runtime_error("deferred task cancelled") {}
};
}  // namespace rclcpp_deferred
#endif  // RCLCPP_DEFERRED__QUEUE_OPTIONS_HPP_
