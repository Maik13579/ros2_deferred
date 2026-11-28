// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "test_support.hpp"
#include <atomic>
#include <condition_variable>
#include <set>
#include <vector>

TEST_F(DeferredTest, ExternalConcurrentProducersAndLostWakeups)
{
  auto tasks = rd::create_deferred_executor(node);
  std::atomic<int> count{0};
  std::set<int> ids;
  std::vector<std::thread> producers;
  {
    SpinThread spinning(*executor);
    for (int producer = 0; producer < 4; ++producer) {
      producers.emplace_back([&, producer]() {
        for (int i = 0; i < 250; ++i) {
          EXPECT_TRUE(tasks->post([&, id = producer * 250 + i]() {
            ids.insert(id);
            ++count;
          }));
        }
      });
    }
    for (auto & producer : producers) {producer.join();}
    // FIFO puts this after all producer submissions; a terminal barrier also
    // verifies the executor wakes after a burst without another producer trigger.
    auto done = tasks->submit([]() {});
    EXPECT_EQ(done.wait_for(5s), std::future_status::ready);
  }
  EXPECT_EQ(count.load(), 1000);
  EXPECT_EQ(ids.size(), 1000u);
}

TEST_F(DeferredTest, ReentrantInvocationsOverlapOnMultiThreadedExecutor)
{
  executor->remove_node(node);
  rclcpp::executors::MultiThreadedExecutor multi(executor_options, 4);
  multi.add_node(node);
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto tasks = rd::create_deferred_executor(node, group);
  std::promise<void> entered;
  auto entered_future = entered.get_future();
  std::promise<void> release;
  auto gate = release.get_future().share();
  auto first = tasks->submit([&]() {
    entered.set_value();
    return gate.wait_for(3s) == std::future_status::ready;
  });
  {
    SpinThread spinning(multi);
    ASSERT_EQ(entered_future.wait_for(5s), std::future_status::ready);
    auto second = tasks->submit([&]() {release.set_value();});
    ASSERT_EQ(first.wait_for(5s), std::future_status::ready);
    EXPECT_TRUE(first.get());
    EXPECT_EQ(second.wait_for(5s), std::future_status::ready);
  }
}

TEST_F(DeferredTest, MutuallyExclusiveGroupIncludesOtherRosCallbacks)
{
  executor->remove_node(node);
  rclcpp::executors::MultiThreadedExecutor multi(executor_options, 4);
  multi.add_node(node);
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto tasks = rd::create_deferred_executor(node, group);
  std::atomic<int> active{0};
  std::atomic<int> violations{0};
  std::atomic<int> completed{0};
  auto work = [&]() {
    if (++active != 1) {++violations;}
    std::this_thread::yield();
    if (--active != 0) {++violations;}
    ++completed;
  };
  auto timer = node->create_wall_timer(1ms, work, group);
  for (int i = 0; i < 500; ++i) {tasks->post(work);}
  {
    SpinThread spinning(multi);
    auto done = tasks->submit([]() {});
    EXPECT_EQ(done.wait_for(5s), std::future_status::ready);
  }
  EXPECT_EQ(violations.load(), 0);
  EXPECT_GE(completed.load(), 500);
}

TEST_F(DeferredTest, CloseWhileExecutingDoesNotWaitAndCancelsOnlyPending)
{
  std::promise<void> entered;
  auto started = entered.get_future();
  std::promise<void> release;
  auto gate = release.get_future().share();
  auto tasks = rd::create_deferred_executor(node);
  auto running = tasks->submit([&]() {entered.set_value(); return gate.wait_for(3s);});
  auto pending = tasks->submit([]() {});
  {
    SpinThread spinning(*executor);
    ASSERT_EQ(started.wait_for(5s), std::future_status::ready);
    EXPECT_EQ(tasks->pending(), 1u);
    tasks->close();
    EXPECT_EQ(pending.wait_for(0s), std::future_status::ready);
    EXPECT_THROW(pending.get(), rd::TaskCancelled);
    EXPECT_FALSE(tasks->post([]() {}));
    // Destroying the facade is also safe during an invocation.
    tasks.reset();
    release.set_value();
    ASSERT_EQ(running.wait_for(5s), std::future_status::ready);
    EXPECT_EQ(running.get(), std::future_status::ready);
  }
}

TEST_F(DeferredTest, ConcurrentClearCloseAndSubmissionSettleEveryFuture)
{
  auto tasks = rd::create_deferred_executor(node);
  std::vector<rd::Submission<int>> futures;
  std::promise<void> go;
  auto gate = go.get_future().share();
  std::thread producer([&]() {
    gate.wait();
    for (int i = 0; i < 1000; ++i) {futures.push_back(tasks->submit([i]() {return i;}));}
  });
  std::thread cleaner([&]() {gate.wait(); for (int i = 0; i < 100; ++i) {tasks->clear();}});
  std::thread closer([&]() {gate.wait(); tasks->close();});
  go.set_value();
  producer.join(); cleaner.join(); closer.join();
  for (auto & future : futures) {
    EXPECT_EQ(future.wait_for(0s), std::future_status::ready);
    try {future.get(); FAIL() << "closed unspun tasks cannot execute";}
    catch (const rd::TaskRejected &) {EXPECT_FALSE(future.accepted);}
    catch (const rd::TaskCancelled &) {EXPECT_TRUE(future.accepted);}
  }
}

TEST_F(DeferredTest, PayloadDestructionCanReenterTheQueue)
{
  struct Payload
  {
    std::shared_ptr<rd::DeferredExecutor> tasks;
    std::atomic<int> * released;
    ~Payload() {tasks->pending(); ++*released;}
  };
  auto tasks = rd::create_deferred_executor(node, nullptr, {rd::OverflowPolicy::KeepLatest, 1});
  std::atomic<int> released{0};
  auto payload = std::make_unique<Payload>();
  payload->tasks = tasks;
  payload->released = &released;
  EXPECT_TRUE(tasks->post([owned = std::move(payload)]() {}));
  EXPECT_TRUE(tasks->post([]() {}));
  EXPECT_EQ(released.load(), 1);
  tasks->clear();
}

TEST_F(DeferredTest, BusyGroupDoesNotRetriggerRepeatedlyAndRearmsWhenAvailable)
{
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto scheduler = std::make_shared<rd::detail::Scheduler>(context, group, rd::QueueOptions{}, rd::ErrorHandler{});
  rclcpp::WaitSet wait_set({}, {}, {}, {}, {}, {}, context);
  wait_set.add_waitable(scheduler);
  int calls = 0;
  auto function = [&]() {++calls;};
  scheduler->enqueue(std::make_unique<rd::detail::PostedTask<decltype(function)>>(function));
  group->can_be_taken_from().store(false);
  {auto result = wait_set.wait(0ns); EXPECT_EQ(result.kind(), rclcpp::WaitResultKind::Ready);}
  // The first wait consumed the submission notification. A busy group must now
  // block instead of continually rebuilding a ready wait set.
  {auto result = wait_set.wait(1ms); EXPECT_EQ(result.kind(), rclcpp::WaitResultKind::Timeout);}
  group->can_be_taken_from().store(true);
  {auto result = wait_set.wait(100ms); EXPECT_EQ(result.kind(), rclcpp::WaitResultKind::Ready);}
  scheduler->take_data();  // Selection alone must not remove/cancel an invocation.
  EXPECT_EQ(scheduler->pending(), 1u);
  scheduler->execute(nullptr);
  EXPECT_EQ(calls, 1);
  scheduler->close();
}

TEST_F(DeferredTest, ShutdownRacesSubmissionAndAllowsRunningCallbackToFinish)
{
  auto tasks = rd::create_deferred_executor(node);
  std::promise<void> entered;
  auto started = entered.get_future();
  std::promise<void> release;
  auto gate = release.get_future().share();
  auto running = tasks->submit([&]() {entered.set_value(); return gate.wait_for(3s);});
  std::vector<rd::Submission<int>> futures;
  {
    SpinThread spinning(*executor);
    ASSERT_EQ(started.wait_for(5s), std::future_status::ready);
    std::thread producer([&]() {
      for (int i = 0; i < 1000; ++i) {futures.push_back(tasks->submit([]() {return 1;}));}
    });
    context->shutdown("racing shutdown");
    producer.join();
    release.set_value();
    ASSERT_EQ(running.wait_for(5s), std::future_status::ready);
    EXPECT_EQ(running.get(), std::future_status::ready);
  }
  for (auto & future : futures) {
    EXPECT_EQ(future.wait_for(0s), std::future_status::ready);
    try {future.get(); FAIL();}
    catch (const rd::TaskRejected &) {EXPECT_FALSE(future.accepted);}
    catch (const rd::TaskCancelled &) {EXPECT_TRUE(future.accepted);}
  }
}

TEST_F(DeferredTest, EventNotificationsCoalesceAndListenersCanInspectTheQueue)
{
  auto group = node->get_node_base_interface()->get_default_callback_group();
  auto scheduler = std::make_shared<rd::detail::Scheduler>(context, group, rd::QueueOptions{}, rd::ErrorHandler{});
  int notifications = 0;
  scheduler->set_on_ready_callback([&](std::size_t count, int entity) {
    EXPECT_EQ(count, 1u);
    EXPECT_EQ(entity, 0);
    EXPECT_GT(scheduler->pending(), 0u);  // Reenters without holding the queue mutex.
    ++notifications;
  });
  int calls = 0;
  auto function = [&]() {++calls;};
  for (int i = 0; i < 100; ++i) {
    scheduler->enqueue(std::make_unique<rd::detail::PostedTask<decltype(function)>>(function));
  }
  EXPECT_EQ(notifications, 1);
  for (int i = 0; i < 100; ++i) {scheduler->execute(nullptr);}
  EXPECT_EQ(calls, 100);
  EXPECT_EQ(notifications, 100);
  scheduler->clear_on_ready_callback();
  scheduler->close();
}
