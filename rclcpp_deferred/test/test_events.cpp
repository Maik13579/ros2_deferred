// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "test_support.hpp"
#include <atomic>
#include <optional>
#include <vector>
#include <rclcpp/contexts/default_context.hpp>
#include <rclcpp/experimental/executors/events_executor/events_executor.hpp>
#if __has_include(<rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp>)
#include <rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp>
#define DEFERRED_HAS_EVENTS_CBG
#endif

class EventTest : public DeferredTest, public ::testing::WithParamInterface<bool>
{
protected:
  void SetUp() override
  {
    // Some EventsCBGExecutor versions default-construct their Executor base,
    // which uses the global context even when options specify another one.
    // Initialize and share that context for every event-executor variant.
    set_up(rclcpp::contexts::get_global_default_context());
    executor->remove_node(node);
#ifdef DEFERRED_HAS_EVENTS_CBG
    if (GetParam()) {
      events = std::make_unique<rclcpp::executors::EventsCBGExecutor>(executor_options, 4);
    } else
#endif
    {
      // Both APIs default to the initialized global context, SimpleEventsQueue
      // and shared-thread timers, despite their different argument ordering.
      events = std::make_unique<rclcpp::experimental::executors::EventsExecutor>();
    }
    events->add_node(node);
  }
  void TearDown() override
  {
    // GTest still calls TearDown if constructing the executor in SetUp throws.
    if (events) {
      events->remove_node(node);
      events.reset();
    }
    DeferredTest::TearDown();
  }
  template<class Predicate>
  bool spin_events(Predicate predicate)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!predicate() && std::chrono::steady_clock::now() < deadline) {events->spin_once(20ms);}
    return predicate();
  }
#ifdef DEFERRED_HAS_EVENTS_CBG
  /// Probe the executor using only native ROS timers, independently of this library.
  std::optional<bool> native_reentrant_overlap()
  {
    auto options = rclcpp::NodeOptions().context(context);
    options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
    auto probe_node = std::make_shared<rclcpp::Node>("native_reentrant_probe", options);
    auto group = probe_node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::executors::EventsCBGExecutor probe_executor(executor_options, 4);
    probe_executor.add_node(probe_node);
    std::promise<void> entered, release, second_ran, second_requested;
    auto started = entered.get_future();
    auto gate = release.get_future().share();
    auto second_done = second_ran.get_future();
    auto second_was_requested = second_requested.get_future();
    std::promise<std::optional<bool>> result;
    auto first_done = result.get_future();
    rclcpp::TimerBase::SharedPtr first, second;
    first = probe_node->create_wall_timer(1ms, [&]() {
      first->cancel();
      entered.set_value();
      // Start the overlap deadline only after the second timer was armed.
      if (second_was_requested.wait_for(5s) == std::future_status::ready) {
        result.set_value(gate.wait_for(1s) == std::future_status::ready);
      } else {
        result.set_value(std::nullopt);
      }
    }, group, false);
    second = probe_node->create_wall_timer(1ms, [&]() {
      second->cancel();
      release.set_value();
      second_ran.set_value();
    }, group, false);
    std::optional<bool> overlaps;
    {
      SpinThread spinning(probe_executor);
      first->reset();
      if (started.wait_for(5s) == std::future_status::ready) {
        second->reset();
        second_requested.set_value();
        if (first_done.wait_for(5s) == std::future_status::ready &&
          second_done.wait_for(5s) == std::future_status::ready)
        {
          overlaps = first_done.get();
        }
      }
    }
    // Join the probe workers before destroying callback captures or timer handles.
    first->cancel();
    second->cancel();
    probe_executor.remove_node(probe_node);
    return overlaps;
  }
#endif
  std::unique_ptr<rclcpp::Executor> events;
};

TEST_P(EventTest, CleanupWithoutEventExecutorIsSafe)
{
  events->remove_node(node);
  events.reset();
  // Exercise the null-executor state left by a failed SetUp; TearDown must
  // still release the node, the original executor and the shared context.
}

TEST_P(EventTest, BurstFifoTypedMoveOnlyArgumentsAndFutureResults)
{
  events->remove_node(node);
  std::vector<int> order;
  auto callback = rd::create_deferred_callback<int>(node, [&](int value) {order.push_back(value);});
  for (int i = 0; i < 200; ++i) {ASSERT_TRUE(callback->post(i));}
  auto tasks = rd::create_deferred_executor(node);
  auto result = tasks->submit([value = std::make_unique<int>(42)]() {return *value;});
  auto argument = tasks->submit([](std::unique_ptr<int> p) {return p;}, std::make_unique<int>(7));
  auto bound = rd::create_deferred_callback<std::unique_ptr<int>>(
    node, [](std::unique_ptr<int> value) {return value;});
  auto bound_result = bound->submit(std::make_unique<int>(21));
  events->add_node(node);  // Deliver work queued before listener registration.
  ASSERT_TRUE(spin_events([&]() {
    return order.size() == 200 && result.wait_for(0s) == std::future_status::ready &&
           argument.wait_for(0s) == std::future_status::ready &&
           bound_result.wait_for(0s) == std::future_status::ready;
  }));
  for (int i = 0; i < 200; ++i) {EXPECT_EQ(order[i], i);}
  EXPECT_EQ(result.get(), 42);
  EXPECT_EQ(*argument.get(), 7);
  EXPECT_EQ(*bound_result.get(), 21);
}

TEST_P(EventTest, OverflowClearCloseAndExceptionFutures)
{
  for (auto policy : {rd::OverflowPolicy::DropOldest, rd::OverflowPolicy::DropNewest,
      rd::OverflowPolicy::KeepLatest})
  {
    auto tasks = rd::create_deferred_executor(node, nullptr, {policy, 1});
    auto first = tasks->submit([]() {return 1;});
    auto second = tasks->submit([]() {return 2;});
    ASSERT_TRUE(spin_events([&]() {
      return first.wait_for(0s) == std::future_status::ready &&
             second.wait_for(0s) == std::future_status::ready;
    }));
    if (policy == rd::OverflowPolicy::DropNewest) {
      EXPECT_EQ(first.get(), 1);
      EXPECT_THROW(second.get(), rd::TaskRejected);
    } else {
      EXPECT_THROW(first.get(), rd::TaskCancelled);
      EXPECT_EQ(second.get(), 2);
    }
    auto cleared = tasks->submit([]() {});
    EXPECT_EQ(tasks->clear(), 1u);
    EXPECT_THROW(cleared.get(), rd::TaskCancelled);
    auto error = tasks->submit([]() {throw std::logic_error("error");});
    ASSERT_TRUE(spin_events([&]() {return error.wait_for(0s) == std::future_status::ready;}));
    EXPECT_THROW(error.get(), std::logic_error);
    auto closed = tasks->submit([]() {});
    tasks->close();
    EXPECT_THROW(closed.get(), rd::TaskCancelled);
    EXPECT_FALSE(tasks->post([]() {}));
  }
}

TEST_P(EventTest, ExternalSubmissionRecursionAndSwitchBackToWaitSets)
{
  auto tasks = rd::create_deferred_executor(node);
  std::atomic<int> count{0};
  std::promise<void> completed;
  auto done = completed.get_future();
  std::function<void()> recursive;
  recursive = [&]() {
    if (++count < 100) {tasks->post(recursive);}
    else {completed.set_value();}
  };
  {
    SpinThread spinning(*events);
    std::thread producer([&]() {tasks->post(recursive);});
    producer.join();
    EXPECT_EQ(done.wait_for(5s), std::future_status::ready);
  }
  events->remove_node(node);
  executor->add_node(node);
  auto last = tasks->submit([]() {return 42;});
  ASSERT_TRUE(spin_until([&]() {return last.wait_for(0s) == std::future_status::ready;}));
  EXPECT_EQ(last.get(), 42);
  executor->remove_node(node);
  events->add_node(node);
}

TEST_P(EventTest, CloseDuringExecutionCancelsPendingAndPreservesRunningResult)
{
  auto tasks = rd::create_deferred_executor(node);
  std::promise<void> entered;
  auto started = entered.get_future();
  std::promise<void> release;
  auto gate = release.get_future().share();
  auto running = tasks->submit([&]() {entered.set_value(); return gate.wait_for(3s);});
  auto pending = tasks->submit([]() {});
  {
    SpinThread spinning(*events);
    ASSERT_EQ(started.wait_for(5s), std::future_status::ready);
    tasks->close();
    EXPECT_THROW(pending.get(), rd::TaskCancelled);
    tasks.reset();
    release.set_value();
    ASSERT_EQ(running.wait_for(5s), std::future_status::ready);
    EXPECT_EQ(running.get(), std::future_status::ready);
  }
}

#ifdef DEFERRED_HAS_EVENTS_CBG
TEST_P(EventTest, ReentrantGroupOverlapsOnCallbackGroupEventsExecutor)
{
  if (!GetParam()) {return;}  // The legacy events executor is single-threaded.
  // Released EventsCBGExecutor versions can lose the wakeup for new reentrant
  // work while another callback runs (upstream rclcpp #3426 / Jazzy #3431).
  // Confirm that limitation with two native ROS timers, without deferred tasks.
  // Skip only if both native callbacks finish but cannot overlap. An incomplete
  // probe fails; a working native executor must pass the deferred assertions below.
  const auto native_overlap = native_reentrant_overlap();
  ASSERT_TRUE(native_overlap.has_value()) << "Native ROS timer probe did not complete";
  if (!native_overlap.value()) {
    GTEST_SKIP() << "Upstream EventsCBGExecutor cannot overlap native reentrant callbacks; "
                 << "requires the rclcpp reentrant wakeup fix (#3426 / #3431)";
  }
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto tasks = rd::create_deferred_executor(node, group);
  std::promise<void> entered;
  auto started = entered.get_future();
  std::promise<void> release;
  auto gate = release.get_future().share();
  auto running = tasks->submit([&]() {entered.set_value(); return gate.wait_for(3s);});
  {
    SpinThread spinning(*events);
    ASSERT_EQ(started.wait_for(5s), std::future_status::ready);
    auto second = tasks->submit([&]() {release.set_value();});
    ASSERT_EQ(running.wait_for(5s), std::future_status::ready);
    EXPECT_EQ(running.get(), std::future_status::ready);
    EXPECT_EQ(second.wait_for(5s), std::future_status::ready);
  }
}
INSTANTIATE_TEST_SUITE_P(EventExecutors, EventTest, ::testing::Values(false, true));
#else
INSTANTIATE_TEST_SUITE_P(EventExecutors, EventTest, ::testing::Values(false));
#endif
