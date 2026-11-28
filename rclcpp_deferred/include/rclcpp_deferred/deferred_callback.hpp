// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef RCLCPP_DEFERRED__DEFERRED_CALLBACK_HPP_
#define RCLCPP_DEFERRED__DEFERRED_CALLBACK_HPP_

#include <functional>
#include <memory>
#include <tuple>
#include <type_traits>
#include <utility>
#include "rclcpp_deferred/deferred_executor.hpp"

namespace rclcpp_deferred
{
/// Reusable typed callback. Argument types are owned values, never implicit references.
template<class... Args>
class DeferredCallback
{
  static_assert((std::is_same_v<Args, std::decay_t<Args>> && ...),
    "DeferredCallback argument types must be decayed value types; use std::ref explicitly");
public:
  /// Callback may be move-only; its state must support the selected group's concurrency.
  template<class NodeT, class F>
  DeferredCallback(
    NodeT && node, F && callback, rclcpp::CallbackGroup::SharedPtr group = nullptr,
    QueueOptions options = {}, ErrorHandler handler = {})
  : executor_(std::forward<NodeT>(node), std::move(group), options, std::move(handler))
  {
    static_assert(std::is_invocable_v<std::decay_t<F> &, Args...>, "incompatible callback signature");
    auto function = std::make_shared<std::decay_t<F>>(std::forward<F>(callback));
    callback_ = std::make_shared<std::function<void(Args...)>>(
      [function = std::move(function)](Args... args) {
        std::invoke(*function, std::move(args)...);
      });
  }

  /// Construct owned Args from forwarded values, then move them into the callback.
  template<class... Values>
  bool post(Values && ... values)
  {return executor_.post(invocation(std::forward<Values>(values)...));}

  /// Schedule the predefined callback and observe completion (a void result).
  template<class... Values>
  Submission<void> submit(Values && ... values)
  {return executor_.submit(invocation(std::forward<Values>(values)...));}

  /// Return pending invocations, excluding extracted/running work.
  std::size_t pending() const {return executor_.pending();}
  /// Cancel pending invocations and return their count; allow further submissions.
  std::size_t clear() {return executor_.clear();}
  /// Cancel pending work and deregister without waiting for running callbacks.
  void close() {executor_.close();}

private:
  template<class... Values>
  auto invocation(Values && ... values)
  {
    static_assert(sizeof...(Values) == sizeof...(Args), "wrong argument count");
    return [callback = callback_, args = std::tuple<Args...>(std::forward<Values>(values)...)]()
           mutable {std::apply(*callback, std::move(args));};
  }
  DeferredExecutor executor_;
  std::shared_ptr<std::function<void(Args...)>> callback_;
};

/// Create a typed callback and register it with a node, including during construction.
template<class... Args, class NodeT, class F>
auto create_deferred_callback(
  NodeT && node, F && callback, rclcpp::CallbackGroup::SharedPtr group = nullptr,
  QueueOptions options = {}, ErrorHandler handler = {})
{
  return std::make_shared<DeferredCallback<Args...>>(
    std::forward<NodeT>(node), std::forward<F>(callback), std::move(group), options, std::move(handler));
}
}  // namespace rclcpp_deferred
#endif  // RCLCPP_DEFERRED__DEFERRED_CALLBACK_HPP_
