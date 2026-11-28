// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef RCLCPP_DEFERRED__DETAIL__TASK_HPP_
#define RCLCPP_DEFERRED__DETAIL__TASK_HPP_

#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <tuple>
#include <type_traits>
#include <utility>

#include "rclcpp_deferred/queue_options.hpp"

namespace rclcpp_deferred::detail
{
/// Move-only callable erasure; cancellation and destruction occur outside queue locks.
class Task
{
public:
  virtual ~Task() = default;
  virtual void run() = 0;
  virtual void cancel(bool rejected) noexcept = 0;
};

/// Own decayed values; std::ref is the explicit opt-in to borrowed arguments.
template<class F, class... Args>
auto bind_once(F && function, Args && ... args)
{
  return [function = std::decay_t<F>(std::forward<F>(function)),
           arguments = std::tuple<std::decay_t<Args>...>(std::forward<Args>(args)...)]()
         mutable -> decltype(auto) {
           return std::apply(
             [&function](auto && ... values) -> decltype(auto) {
               return std::invoke(std::move(function), std::forward<decltype(values)>(values)...);
             }, std::move(arguments));
         };
}

template<class F>
class PostedTask final : public Task
{
public:
  explicit PostedTask(F function) : function_(std::move(function)) {}
  void run() override {function_();}
  void cancel(bool) noexcept override {}
private:
  F function_;
};

template<class F, class R>
class SubmittedTask final : public Task
{
public:
  explicit SubmittedTask(F function) : function_(std::move(function)) {}
  // Also settles the future if an executor or owner abandons the task.
  ~SubmittedTask() override {cancel(false);}
  std::future<R> get_future() {return promise_.get_future();}
  void run() override
  {
    try {
      if constexpr (std::is_void_v<R>) {
        function_();
        promise_.set_value();
      } else {
        promise_.set_value(function_());
      }
    } catch (...) {
      promise_.set_exception(std::current_exception());
    }
    settled_ = true;
  }
  void cancel(bool rejected) noexcept override
  {
    if (!settled_) {
      try {
        promise_.set_exception(
          rejected ? std::make_exception_ptr(TaskRejected()) :
          std::make_exception_ptr(TaskCancelled()));
      } catch (...) {
        // A promise destructor still guarantees a terminal broken-promise state.
      }
      settled_ = true;
    }
  }
private:
  F function_;
  std::promise<R> promise_;
  bool settled_{false};
};
}  // namespace rclcpp_deferred::detail
#endif  // RCLCPP_DEFERRED__DETAIL__TASK_HPP_
