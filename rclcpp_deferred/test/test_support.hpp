// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef RCLCPP_DEFERRED__TEST_SUPPORT_HPP_
#define RCLCPP_DEFERRED__TEST_SUPPORT_HPP_
#include <chrono>
#include <memory>
#include <thread>
#include <utility>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include "rclcpp_deferred/rclcpp_deferred.hpp"

using namespace std::chrono_literals;
namespace rd = rclcpp_deferred;

class DeferredTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    set_up(std::make_shared<rclcpp::Context>());
  }
  /// Allow executor-specific fixtures to choose the context before creating entities.
  void set_up(rclcpp::Context::SharedPtr test_context)
  {
    context = std::move(test_context);
    context->init(0, nullptr);
    auto options = rclcpp::NodeOptions().context(context);
    options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
    node = std::make_shared<rclcpp::Node>("test_deferred", options);
    executor_options.context = context;
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor->add_node(node);
  }
  void TearDown() override
  {
    executor.reset();
    node.reset();
    if (context) {context->shutdown("test done");}
  }
  template<class Predicate>
  bool spin_until(Predicate predicate)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!predicate() && std::chrono::steady_clock::now() < deadline) {executor->spin_once(20ms);}
    return predicate();
  }
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr node;
  rclcpp::ExecutorOptions executor_options;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
};

/// Always stop spinning, including when an assertion fails.
class SpinThread
{
public:
  explicit SpinThread(rclcpp::Executor & executor)
  : executor_(executor), thread_([this]() {executor_.spin();}) {}
  ~SpinThread() {executor_.cancel(); thread_.join();}
private:
  rclcpp::Executor & executor_;
  std::thread thread_;
};
#endif  // RCLCPP_DEFERRED__TEST_SUPPORT_HPP_
