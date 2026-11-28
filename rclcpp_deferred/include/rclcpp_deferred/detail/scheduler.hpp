// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef RCLCPP_DEFERRED__DETAIL__SCHEDULER_HPP_
#define RCLCPP_DEFERRED__DETAIL__SCHEDULER_HPP_

#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/timer.hpp>

#include <rclcpp/context.hpp>
#include <rclcpp/guard_condition.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/waitable.hpp>

#include "rclcpp_deferred/detail/task.hpp"

namespace rclcpp_deferred
{
/// Called on the executor thread for posted exceptions; must be thread-safe.
using ErrorHandler = std::function<void(std::exception_ptr)>;

namespace detail
{
/// Internal wait-set integration shared by both public abstractions.
class Scheduler final : public rclcpp::Waitable
{
public:
  Scheduler(
    rclcpp::Context::SharedPtr context, rclcpp::CallbackGroup::SharedPtr group,
    QueueOptions options, ErrorHandler handler);
  ~Scheduler() override;
  void watch_shutdown(const std::shared_ptr<Scheduler> & self);
  bool enqueue(std::unique_ptr<Task> task);
  std::size_t pending() const;
  std::size_t clear();
  void close();
  std::size_t get_number_of_ready_guard_conditions() override;
  void add_to_wait_set(rcl_wait_set_t & wait_set) override;
  bool is_ready(const rcl_wait_set_t & wait_set) override;
  std::shared_ptr<void> take_data() override;
  std::shared_ptr<void> take_data_by_entity_id(std::size_t id) override;
  // Required by the Lyrical Waitable interface; there are no internal timers.
  std::vector<std::shared_ptr<rclcpp::TimerBase>> get_timers() const;
  void execute(const std::shared_ptr<void> & data) override;
  void set_on_ready_callback(std::function<void(std::size_t, int)>) override;
  void clear_on_ready_callback() override;

private:
  // Signal the current executor outside the queue lock; failure closes pending work.
  void wake() noexcept;
  void report(std::exception_ptr exception) noexcept;
  rclcpp::Context::SharedPtr context_;
  rclcpp::GuardCondition guard_;
  std::weak_ptr<rclcpp::CallbackGroup> group_;
  QueueOptions options_;
  ErrorHandler handler_;
  mutable std::mutex mutex_;
  std::deque<std::unique_ptr<Task>> queue_;
  bool closed_{false};
  // Lock order when nested: event_mutex_ then mutex_. Listener clearing waits
  // for in-flight notification, preventing use of a destroyed executor callback.
  std::recursive_mutex event_mutex_;
  std::function<void(std::size_t, int)> on_ready_;
  bool event_pending_{false};
  rclcpp::OnShutdownCallbackHandle shutdown_handle_;
};
}  // namespace detail
}  // namespace rclcpp_deferred
#endif  // RCLCPP_DEFERRED__DETAIL__SCHEDULER_HPP_
