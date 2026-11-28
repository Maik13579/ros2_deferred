// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "rclcpp_deferred/detail/scheduler.hpp"

#include <stdexcept>
#include <utility>
#include <rclcpp/exceptions.hpp>
#include <rclcpp/logging.hpp>

namespace rclcpp_deferred
{
void QueueOptions::validate() const
{
  switch (policy) {
    case OverflowPolicy::KeepAll:
      if (capacity == 0) {return;}
      break;
    case OverflowPolicy::KeepLatest:
      if (capacity == 1) {return;}
      break;
    case OverflowPolicy::DropOldest:
    case OverflowPolicy::DropNewest:
      if (capacity > 0) {return;}
      break;
  }
  throw std::invalid_argument("invalid deferred queue policy/capacity combination");
}

namespace detail
{
Scheduler::Scheduler(
  rclcpp::Context::SharedPtr context, rclcpp::CallbackGroup::SharedPtr group,
  QueueOptions options, ErrorHandler handler)
: context_(std::move(context)), guard_(context_), group_(group),
  options_(options), handler_(std::move(handler))
{
  options_.validate();
}

Scheduler::~Scheduler()
{
  close();
  context_->remove_on_shutdown_callback(shutdown_handle_);
}

void Scheduler::watch_shutdown(const std::shared_ptr<Scheduler> & self)
{
  shutdown_handle_ = context_->add_on_shutdown_callback(
    [weak = std::weak_ptr<Scheduler>(self)]() {
      if (auto scheduler = weak.lock()) {scheduler->close();}
    });
  if (!context_->is_valid()) {close();}
}

void Scheduler::wake() noexcept
{
  std::exception_ptr error;
  {
    // Serialize listener invocation with unregistration. The queue mutex is
    // always released before invoking a listener or triggering a guard.
    std::lock_guard<std::recursive_mutex> event_lock(event_mutex_);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_ || queue_.empty()) {return;}
    }
    try {
      if (on_ready_) {
        // At most one outstanding event, regardless of the number of posts.
        if (!event_pending_) {
          event_pending_ = true;
          on_ready_(1, 0);
        }
      } else {
        guard_.trigger();
      }
    } catch (...) {
      error = std::current_exception();
    }
  }
  if (error) {
    close();
    try {
      std::rethrow_exception(error);
    } catch (const std::exception & failure) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp_deferred"), "Deferred wakeup failed: %s", failure.what());
    } catch (...) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp_deferred"), "Deferred wakeup failed");
    }
  }
}

bool Scheduler::enqueue(std::unique_ptr<Task> task)
{
  std::unique_ptr<Task> discarded;
  bool accepted = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!closed_ && context_->is_valid()) {
      const bool full = options_.capacity != 0 && queue_.size() >= options_.capacity;
      if (!(full && options_.policy == OverflowPolicy::DropNewest)) {
        // Allocate before eviction, preserving pending work if allocation fails.
        queue_.push_back(std::move(task));
        if (full) {
          discarded = std::move(queue_.front());
          queue_.pop_front();
        }
        accepted = true;
      }
    }
  }
  if (task) {task->cancel(true);}
  if (discarded) {discarded->cancel(false);}
  if (accepted) {wake();}
  return accepted;
}

std::size_t Scheduler::pending() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return queue_.size();
}

std::size_t Scheduler::clear()
{
  std::deque<std::unique_ptr<Task>> cancelled;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cancelled.swap(queue_);
  }
  for (auto & item : cancelled) {item->cancel(false);}
  return cancelled.size();
}

void Scheduler::close()
{
  std::deque<std::unique_ptr<Task>> cancelled;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
    cancelled.swap(queue_);
  }
  {
    std::lock_guard<std::recursive_mutex> event_lock(event_mutex_);
    on_ready_ = nullptr;
    event_pending_ = false;
  }
  for (auto & item : cancelled) {item->cancel(false);}
}

std::size_t Scheduler::get_number_of_ready_guard_conditions() {return 1;}

void Scheduler::add_to_wait_set(rcl_wait_set_t & wait_set)
{
  const auto ret = rcl_wait_set_add_guard_condition(
    &wait_set, &guard_.get_rcl_guard_condition(), nullptr);
  if (ret != RCL_RET_OK) {rclcpp::exceptions::throw_from_rcl_error(ret);}
  auto group = group_.lock();
  // A busy mutually exclusive group is woken by the executor when released.
  // Repeated triggers during reconstruction would otherwise make workers spin.
  if (group && group->can_be_taken_from().load()) {wake();}
}

bool Scheduler::is_ready(const rcl_wait_set_t &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !queue_.empty();
}

std::shared_ptr<void> Scheduler::take_data()
{
  // Selection leaves work queued so cancellation cannot strand a claimed task.
  return nullptr;
}

std::shared_ptr<void> Scheduler::take_data_by_entity_id(std::size_t id)
{
  if (id != 0) {throw std::invalid_argument("unknown deferred waitable entity");}
  return take_data();
}

std::vector<std::shared_ptr<rclcpp::TimerBase>> Scheduler::get_timers() const {return {};}

void Scheduler::execute(const std::shared_ptr<void> &)
{
  std::unique_ptr<Task> task;
  {
    std::lock_guard<std::recursive_mutex> event_lock(event_mutex_);
    event_pending_ = false;
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_ || queue_.empty()) {return;}
    task = std::move(queue_.front());
    queue_.pop_front();
  }
  // Before user work, expose the next invocation to reentrant executor workers.
  wake();
  try {task->run();} catch (...) {report(std::current_exception());}
}

void Scheduler::report(std::exception_ptr exception) noexcept
{
  try {
    if (handler_) {handler_(exception); return;}
    std::rethrow_exception(exception);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp_deferred"), "Posted task failed: %s", error.what());
  } catch (...) {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp_deferred"), "Posted task failed with nonstandard exception");
  }
}

void Scheduler::set_on_ready_callback(std::function<void(std::size_t, int)> callback)
{
  if (!callback) {throw std::invalid_argument("ready callback must not be empty");}
  std::lock_guard<std::recursive_mutex> event_lock(event_mutex_);
  on_ready_ = std::move(callback);
  event_pending_ = false;
  wake();  // Delivers readiness for work queued before listener registration.
}

void Scheduler::clear_on_ready_callback()
{
  std::lock_guard<std::recursive_mutex> event_lock(event_mutex_);
  on_ready_ = nullptr;
  event_pending_ = false;
}
}  // namespace detail
}  // namespace rclcpp_deferred
