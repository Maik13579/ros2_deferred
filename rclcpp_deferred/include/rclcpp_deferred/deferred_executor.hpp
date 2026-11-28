// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef RCLCPP_DEFERRED__DEFERRED_EXECUTOR_HPP_
#define RCLCPP_DEFERRED__DEFERRED_EXECUTOR_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <utility>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/node_interfaces/get_node_base_interface.hpp>
#include <rclcpp/node_interfaces/get_node_waitables_interface.hpp>

#include "rclcpp_deferred/detail/scheduler.hpp"

namespace rclcpp_deferred
{
/// Future plus immediate acceptance information. get/wait/valid mirror std::future.
template<class R>
struct Submission
{
  bool accepted;
  std::future<R> future;
  decltype(auto) get() {return future.get();}
  void wait() const {future.wait();}
  bool valid() const noexcept {return future.valid();}
  template<class Rep, class Period>
  std::future_status wait_for(const std::chrono::duration<Rep, Period> & timeout) const
  {return future.wait_for(timeout);}
};

/// Schedules synchronous callables on an existing node's executor and callback group.
/** No executor or worker is created. Keep the node alive until close(). Methods
 * are thread-safe while this owner is alive. Destruction closes pending work;
 * already extracted callbacks finish without accessing this facade.
 */
class DeferredExecutor
{
public:
  DeferredExecutor(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
    rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr waitables,
    rclcpp::CallbackGroup::SharedPtr group = nullptr,
    QueueOptions options = {}, ErrorHandler handler = {});

  /// Accepts a node reference, pointer or shared_ptr, including a component's this.
  template<class NodeT>
  explicit DeferredExecutor(
    NodeT && node, rclcpp::CallbackGroup::SharedPtr group = nullptr,
    QueueOptions options = {}, ErrorHandler handler = {})
  : DeferredExecutor(
      rclcpp::node_interfaces::get_node_base_interface(node),
      rclcpp::node_interfaces::get_node_waitables_interface(node),
      std::move(group), options, std::move(handler)) {}

  ~DeferredExecutor();
  DeferredExecutor(const DeferredExecutor &) = delete;
  DeferredExecutor & operator=(const DeferredExecutor &) = delete;

  /// Own decayed callable/arguments; return false for closure or DropNewest overflow.
  template<class F, class... Args>
  bool post(F && function, Args && ... args)
  {
    auto bound = detail::bind_once(std::forward<F>(function), std::forward<Args>(args)...);
    return scheduler_->enqueue(
      std::make_unique<detail::PostedTask<decltype(bound)>>(std::move(bound)));
  }

  /// Rejections and cancellations complete the returned future with a typed exception.
  template<class F, class... Args>
  auto submit(F && function, Args && ... args)
  {
    auto bound = detail::bind_once(std::forward<F>(function), std::forward<Args>(args)...);
    using Result = std::invoke_result_t<decltype(bound) &>;
    auto task = std::make_unique<detail::SubmittedTask<decltype(bound), Result>>(std::move(bound));
    auto future = task->get_future();
    const bool accepted = scheduler_->enqueue(std::move(task));
    return Submission<Result>{accepted, std::move(future)};
  }

  /// Number of queued invocations, excluding running work.
  std::size_t pending() const;
  /// Cancel queued work and return its count. Subsequent submissions remain allowed.
  std::size_t clear();
  /// Cancel pending work, reject submissions and deregister. Does not join running work.
  void close();

private:
  std::shared_ptr<detail::Scheduler> scheduler_;
  std::weak_ptr<rclcpp::node_interfaces::NodeBaseInterface> base_;
  std::weak_ptr<rclcpp::node_interfaces::NodeWaitablesInterface> waitables_;
  rclcpp::CallbackGroup::SharedPtr group_;
  std::mutex registration_mutex_;
  bool registered_{false};
};

/// Create and automatically register a deferred task interface with a node.
template<class NodeT>
auto create_deferred_executor(
  NodeT && node, rclcpp::CallbackGroup::SharedPtr group = nullptr,
  QueueOptions options = {}, ErrorHandler handler = {})
{
  return std::make_shared<DeferredExecutor>(
    std::forward<NodeT>(node), std::move(group), options, std::move(handler));
}
}  // namespace rclcpp_deferred
#endif  // RCLCPP_DEFERRED__DEFERRED_EXECUTOR_HPP_
