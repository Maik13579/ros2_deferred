// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include <chrono>
#include <memory>
#include <numeric>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/experimental/executors/events_executor/events_executor.hpp>
#include "rclcpp_deferred/rclcpp_deferred.hpp"

struct Summary
{
  std::size_t count;
  double mean;
};

Summary summarize(std::unique_ptr<std::vector<double>> values)
{
  const double total = std::accumulate(values->begin(), values->end(), 0.0);
  return {values->size(), values->empty() ? 0.0 : total / values->size()};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("deferred_result_example");
  auto tasks = rclcpp_deferred::create_deferred_executor(node);
  // The future contains summarize's returned Summary, not just completion.
  // The unique_ptr transfers the input vector into the task without copying it.
  auto future = tasks->submit(summarize,
    std::make_unique<std::vector<double>>(std::initializer_list<double>{2.0, 4.0, 6.0}));
  // An existing EventsExecutor runs the task and stores its Summary return value.
  rclcpp::experimental::executors::EventsExecutor executor;
  executor.add_node(node);
  const auto status = executor.spin_until_future_complete(future.future, std::chrono::seconds(5));
  const bool complete = status == rclcpp::FutureReturnCode::SUCCESS;
  if (complete) {
    // After execution, get() returns the callable's value or rethrows its exception.
    const Summary result = future.get();
    RCLCPP_INFO(node->get_logger(), "Count: %zu, mean: %.1f", result.count, result.mean);
  }
  tasks->close();
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return complete ? 0 : 1;
}
