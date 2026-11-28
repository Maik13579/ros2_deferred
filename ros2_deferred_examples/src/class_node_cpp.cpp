// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include <chrono>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include "rclcpp_deferred/rclcpp_deferred.hpp"

/// Member-owned scheduling is safe in a node constructor; shared_from_this is unnecessary.
class ProcessingNode : public rclcpp::Node
{
public:
  explicit ProcessingNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("deferred_class_example", options)
  {
    group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    // Bind process once; later submissions provide only its typed arguments.
    callback_ = rclcpp_deferred::create_deferred_callback(
      this, [this](int id, const std::string & name) {return process(id, name);}, group_);
    // This is a task queue on this node, not a separate ROS executor or thread.
    tasks_ = rclcpp_deferred::create_deferred_executor(this, group_);
  }

  // Schedule the predefined process callback; its future contains the returned id.
  auto schedule() {return callback_->submit(42, "class example");}
  // Choose a callable for this task; its int return value is stored in the future.
  auto calculate() {return tasks_->submit([this]() {return processed_;});}
  void close() {callback_->close(); tasks_->close();}

private:
  int process(int id, const std::string & name)
  {
    processed_ = id;
    RCLCPP_INFO(get_logger(), "%d: %s", id, name.c_str());
    return processed_;
  }
  int processed_{0};
  rclcpp::CallbackGroup::SharedPtr group_;
  std::shared_ptr<rclcpp_deferred::DeferredCallback<int(int, std::string)>> callback_;
  std::shared_ptr<rclcpp_deferred::DeferredExecutor> tasks_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ProcessingNode>();
  // The application supplies the actual ROS executor for both queues.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto processed = node->schedule();
  // Finish process before reading its state through the other deferred queue.
  const auto processed_status =
    executor.spin_until_future_complete(processed.future, std::chrono::seconds(5));
  auto result = node->calculate();
  const auto status = executor.spin_until_future_complete(result.future, std::chrono::seconds(5));
  const bool complete = status == rclcpp::FutureReturnCode::SUCCESS &&
    processed_status == rclcpp::FutureReturnCode::SUCCESS;
  // Both futures preserve int results. One callable is bound in the constructor;
  // the other is supplied when calculate() submits its task.
  if (complete) {
    RCLCPP_INFO(node->get_logger(), "Callback result: %d", processed.get());
    RCLCPP_INFO(node->get_logger(), "Stored id: %d", result.get());
  }
  node->close();
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return complete ? 0 : 1;
}
