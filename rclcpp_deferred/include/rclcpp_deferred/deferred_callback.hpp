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
#include "rclcpp_deferred/detail/callback_signature.hpp"

namespace rclcpp_deferred
{
/// Reusable callback described by its complete R(Args...) function signature.
template<class Signature>
class DeferredCallback;

/// Own typed arguments and preserve the predefined callback's result in submit().
template<class R, class... Args>
class DeferredCallback<R(Args...)>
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
    static_assert(std::is_invocable_r_v<R, std::decay_t<F> &, Args...>,
      "incompatible callback signature");
    auto function = std::make_shared<std::decay_t<F>>(std::forward<F>(callback));
    callback_ = std::make_shared<std::function<R(Args...)>>(
      [function = std::move(function)](Args... args) -> R {
        if constexpr (std::is_void_v<R>) {
          std::invoke(*function, std::move(args)...);
        } else {
          return std::invoke(*function, std::move(args)...);
        }
      });
  }

  /// Construct owned Args from forwarded values; discard the callback's result.
  template<class... Values>
  bool post(Values && ... values)
  {return executor_.post(invocation(std::forward<Values>(values)...));}

  /// Return a future containing the callback's result or exception, including void.
  template<class... Values>
  Submission<R> submit(Values && ... values)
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
           mutable -> R {return std::apply(*callback, std::move(args));};
  }
  DeferredExecutor executor_;
  std::shared_ptr<std::function<R(Args...)>> callback_;
};

/// Infer the signature and register a callback, including during node construction.
/** Optional explicit Args select an invocation of a generic or overloaded callable. */
template<class... Args, class NodeT, class F>
auto create_deferred_callback(
  NodeT && node, F && callback, rclcpp::CallbackGroup::SharedPtr group = nullptr,
  QueueOptions options = {}, ErrorHandler handler = {})
{
  using Signature = typename detail::CallbackSignatureFor<std::decay_t<F>, Args...>::type;
  return std::make_shared<DeferredCallback<Signature>>(
    std::forward<NodeT>(node), std::forward<F>(callback), std::move(group), options, std::move(handler));
}
}  // namespace rclcpp_deferred
#endif  // RCLCPP_DEFERRED__DEFERRED_CALLBACK_HPP_
