// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "test_support.hpp"
#include <string>
#include <vector>

TEST_F(DeferredTest, TypedArgumentsAndMoveOnlyOwnership)
{
  int calls = 0;
  auto zero = rd::create_deferred_callback<>(node, [&calls]() {++calls;});
  auto one = rd::create_deferred_callback<int>(node, [&calls](int value) {calls += value;});
  std::string observed;
  auto many = rd::create_deferred_callback<int, std::string>(
    node, [&observed](int id, const std::string & name) {observed = std::to_string(id) + name;});
  const int * address = nullptr;
  auto owned = rd::create_deferred_callback<std::unique_ptr<int>>(
    node, [&address](std::unique_ptr<int> value) {address = value.get();});
  auto value = std::make_unique<int>(42);
  auto original = value.get();
  EXPECT_TRUE(zero->post());
  EXPECT_TRUE(one->post(2));
  EXPECT_TRUE(many->post(42, "example"));
  EXPECT_TRUE(owned->post(std::move(value)));
  EXPECT_EQ(value, nullptr);
  ASSERT_TRUE(spin_until([&]() {return address != nullptr && calls == 3 && !observed.empty();}));
  EXPECT_EQ(address, original);
  EXPECT_EQ(observed, "42example");
  auto completion = zero->submit();
  ASSERT_TRUE(spin_until([&]() {return completion.wait_for(0s) == std::future_status::ready;}));
  EXPECT_NO_THROW(completion.get());
}

TEST_F(DeferredTest, BurstFifoAndOneInvocationPerExecution)
{
  std::vector<int> order;
  auto callback = rd::create_deferred_callback<int>(node, [&](int value) {order.push_back(value);});
  for (int i = 0; i < 200; ++i) {ASSERT_TRUE(callback->post(i));}
  ASSERT_EQ(callback->pending(), 200u);
  // Ignore collection notifications, but each spin_once executes at most one task.
  ASSERT_TRUE(spin_until([&]() {return !order.empty();}));
  EXPECT_EQ(order.size(), 1u);
  ASSERT_TRUE(spin_until([&]() {return order.size() == 200;}));
  for (int i = 0; i < 200; ++i) {EXPECT_EQ(order[i], i);}
  EXPECT_EQ(callback->pending(), 0u);
}

TEST_F(DeferredTest, FutureResultsExceptionsAndMoveOnlyCallables)
{
  auto tasks = rd::create_deferred_executor(node);
  auto value = tasks->submit([owned = std::make_unique<int>(21)]() {return *owned * 2;});
  auto argument = tasks->submit([](std::unique_ptr<int> p) {return p;}, std::make_unique<int>(7));
  auto error = tasks->submit([]() -> int {throw std::logic_error("failure");});
  auto nothing = tasks->submit([]() {});
  int borrowed = 0;
  ASSERT_TRUE(tasks->post([](int & i) {++i;}, std::ref(borrowed)));
  ASSERT_TRUE(spin_until([&]() {return tasks->pending() == 0;}));
  EXPECT_TRUE(value.accepted);
  EXPECT_EQ(value.get(), 42);
  EXPECT_EQ(*argument.get(), 7);
  EXPECT_THROW(error.get(), std::logic_error);
  EXPECT_NO_THROW(nothing.get());
  EXPECT_EQ(borrowed, 1);
}

TEST_F(DeferredTest, PostedErrorsAreContainedAndRecursiveSubmissionWorks)
{
  int errors = 0;
  auto tasks = rd::create_deferred_executor(node, nullptr, {}, [&](std::exception_ptr error) {
    ++errors;
    EXPECT_THROW(std::rethrow_exception(error), std::runtime_error);
  });
  EXPECT_TRUE(tasks->post([]() {throw std::runtime_error("posted");}));
  int count = 0;
  std::function<void()> recursive;
  recursive = [&]() {if (++count < 100) {EXPECT_TRUE(tasks->post(recursive));}};
  ASSERT_TRUE(tasks->post(recursive));
  ASSERT_TRUE(spin_until([&]() {return count == 100;}));
  EXPECT_EQ(errors, 1);
  tasks->close();
  EXPECT_FALSE(tasks->post([]() {}));
  auto rejected = tasks->submit([]() {return 1;});
  EXPECT_FALSE(rejected.accepted);
  EXPECT_EQ(rejected.wait_for(0s), std::future_status::ready);
  EXPECT_THROW(rejected.get(), rd::TaskRejected);
}

TEST_F(DeferredTest, CapacityValidation)
{
  using P = rd::OverflowPolicy;
  for (auto options : {rd::QueueOptions{P::KeepAll, 1}, {P::KeepLatest, 0},
      {P::KeepLatest, 2}, {P::DropOldest, 0}, {P::DropNewest, 0},
      {static_cast<P>(99), 0}})
  {
    EXPECT_THROW(rd::create_deferred_executor(node, nullptr, options), std::invalid_argument);
  }
}

TEST_F(DeferredTest, EveryOverflowPolicySettlesFutures)
{
  using P = rd::OverflowPolicy;
  for (auto options : {rd::QueueOptions{P::KeepAll, 0}, {P::DropOldest, 2},
      {P::DropNewest, 2}, {P::KeepLatest, 1}})
  {
    auto tasks = rd::create_deferred_executor(node, nullptr, options);
    auto a = tasks->submit([]() {return 1;});
    auto b = tasks->submit([]() {return 2;});
    auto c = tasks->submit([]() {return 3;});
    EXPECT_EQ(c.accepted, options.policy != P::DropNewest);
    if (options.policy == P::DropOldest || options.policy == P::KeepLatest) {
      EXPECT_EQ(a.wait_for(0s), std::future_status::ready);
      EXPECT_THROW(a.get(), rd::TaskCancelled);
    }
    if (options.policy == P::KeepLatest) {EXPECT_THROW(b.get(), rd::TaskCancelled);}
    if (options.policy == P::DropNewest) {EXPECT_THROW(c.get(), rd::TaskRejected);}
    ASSERT_TRUE(spin_until([&]() {return tasks->pending() == 0;}));
    if (a.valid()) {EXPECT_EQ(a.get(), 1);}
    if (b.valid()) {EXPECT_EQ(b.get(), 2);}
    if (c.valid()) {EXPECT_EQ(c.get(), 3);}
  }
}

TEST_F(DeferredTest, ClearCloseDestructionAndShutdownCancelPending)
{
  auto tasks = rd::create_deferred_executor(node);
  auto first = tasks->submit([]() {});
  EXPECT_EQ(tasks->clear(), 1u);
  EXPECT_THROW(first.get(), rd::TaskCancelled);
  auto second = tasks->submit([]() {});
  tasks->close();
  tasks->close();
  EXPECT_THROW(second.get(), rd::TaskCancelled);
  auto temporary = rd::create_deferred_executor(node);
  auto destroyed = temporary->submit([]() {});
  temporary.reset();
  EXPECT_EQ(destroyed.wait_for(0s), std::future_status::ready);
  EXPECT_THROW(destroyed.get(), rd::TaskCancelled);
  auto shutdown = rd::create_deferred_executor(node);
  auto cancelled = shutdown->submit([]() {});
  context->shutdown("explicit shutdown");
  EXPECT_THROW(cancelled.get(), rd::TaskCancelled);
  EXPECT_FALSE(shutdown->post([]() {}));
}

TEST_F(DeferredTest, SubmissionFromRosTimer)
{
  auto tasks = rd::create_deferred_executor(node);
  bool done = false;
  rclcpp::TimerBase::SharedPtr timer;
  timer = node->create_wall_timer(1ms, [&]() {
    timer->cancel();
    EXPECT_TRUE(tasks->post([&]() {done = true;}));
  });
  ASSERT_TRUE(spin_until([&]() {return done;}));
}

TEST_F(DeferredTest, WaitSetReconstructionAndExecutorReplacement)
{
  auto tasks = rd::create_deferred_executor(node);
  auto first = tasks->submit([]() {return 1;});
  ASSERT_TRUE(spin_until([&]() {return first.wait_for(0s) == std::future_status::ready;}));
  EXPECT_EQ(first.get(), 1);
  executor->remove_node(node);
  executor.reset();
  for (int i = 0; i < 30; ++i) {ASSERT_TRUE(tasks->post([]() {}));}
  executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
  executor->add_node(node);
  auto dynamic = rd::create_deferred_executor(node);
  auto last = dynamic->submit([]() {return 42;});
  ASSERT_TRUE(spin_until([&]() {return tasks->pending() == 0 && dynamic->pending() == 0;}));
  EXPECT_EQ(last.get(), 42);
}

TEST_F(DeferredTest, ComponentStyleConstructionAndNodeBeforeOwnerDestruction)
{
  struct Component : rclcpp::Node
  {
    explicit Component(const rclcpp::NodeOptions & options) : Node("component", options)
    {callback = rd::create_deferred_callback<>(this, []() {});}
    std::shared_ptr<rd::DeferredCallback<void()>> callback;
  };
  auto component = std::make_shared<Component>(rclcpp::NodeOptions().context(context));
  auto callback = component->callback;
  auto future = callback->submit();
  component.reset();
  callback->close();
  EXPECT_THROW(future.get(), rd::TaskCancelled);
}
