// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include "rclcpp_deferred/rclcpp_deferred.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("deferred_example");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  // A DeferredCallback binds a function once; post() supplies its arguments.
  auto basic = rclcpp_deferred::create_deferred_callback<>(
    node, [node]() {RCLCPP_INFO(node->get_logger(), "Deferred callback");}, group);
  auto typed = rclcpp_deferred::create_deferred_callback<int, std::string>(
    node, [node](int id, const std::string & name) {
      RCLCPP_INFO(node->get_logger(), "%d: %s", id, name.c_str());
    }, group);
  auto owned = rclcpp_deferred::create_deferred_callback<std::unique_ptr<std::vector<double>>>(
    node, [node](std::unique_ptr<std::vector<double>> values) {
      RCLCPP_INFO(node->get_logger(), "Received %zu owned values", values->size());
    }, group);
  // DeferredExecutor accepts a different callable for each task. It attaches
  // a queue to this node and uses the ROS executor created below.
  auto tasks = rclcpp_deferred::create_deferred_executor(node, group);
  auto latest = rclcpp_deferred::create_deferred_executor(
    node, group, {rclcpp_deferred::OverflowPolicy::KeepLatest, 1});
  basic->post();
  typed->post(42, "example");
  // Ownership transfers; the million-element vector's contents are never copied.
  owned->post(std::make_unique<std::vector<double>>(1000000, 1.0));
  // This application thread represents an existing external producer; the library
  // itself never starts threads. Join it before tearing down captured objects.
  std::thread producer([tasks, latest]() {
    tasks->post([]() {});
    latest->post([]() {});
    latest->post([]() {});
  });
  producer.join();
  // submit preserves this callable's int result; post would discard it.
  auto result = tasks->submit([](int value) {return value * 2;}, 21);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline &&
    (basic->pending() || typed->pending() || owned->pending() || tasks->pending() || latest->pending()))
  {
    executor.spin_once(std::chrono::milliseconds(50));
  }
  // Read the future only after the executor has finished the task.
  const bool complete = result.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  if (complete) {RCLCPP_INFO(node->get_logger(), "Result: %d", result.get());}
  basic->close(); typed->close(); owned->close(); tasks->close(); latest->close();
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return complete ? 0 : 1;
}
