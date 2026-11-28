// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "rclcpp_deferred/deferred_executor.hpp"

#include <stdexcept>
#include <rclcpp/logging.hpp>

namespace rclcpp_deferred
{
DeferredExecutor::DeferredExecutor(
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
  rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr waitables,
  rclcpp::CallbackGroup::SharedPtr group, QueueOptions options, ErrorHandler handler)
: base_(base), waitables_(waitables), group_(std::move(group))
{
  if (!base || !waitables) {throw std::invalid_argument("node interfaces must not be null");}
  if (!group_) {group_ = base->get_default_callback_group();}
  scheduler_ = std::make_shared<detail::Scheduler>(base->get_context(), group_, options, std::move(handler));
  scheduler_->watch_shutdown(scheduler_);
  try {
    waitables->add_waitable(scheduler_, group_);
    registered_ = true;
  } catch (...) {
    waitables->remove_waitable(scheduler_, group_);
    throw;
  }
}

DeferredExecutor::~DeferredExecutor() {close();}
std::size_t DeferredExecutor::pending() const {return scheduler_->pending();}
std::size_t DeferredExecutor::clear() {return scheduler_->clear();}

void DeferredExecutor::close()
{
  scheduler_->close();
  std::lock_guard<std::mutex> lock(registration_mutex_);
  if (!registered_) {return;}
  registered_ = false;
  // NodeWaitables holds a raw NodeBase pointer: retain the base during removal.
  auto base = base_.lock();
  auto waitables = waitables_.lock();
  if (base && waitables) {
    waitables->remove_waitable(scheduler_, group_);
    try {
      base->trigger_notify_guard_condition();
      group_->trigger_notify_guard_condition();
    } catch (const std::exception & error) {
      if (base->get_context()->is_valid()) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp_deferred"), "Deregistration notification: %s", error.what());
      }
    }
  }
}
}  // namespace rclcpp_deferred
