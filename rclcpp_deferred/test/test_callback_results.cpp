// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "test_support.hpp"
#include <string>
#include <type_traits>
#include <utility>

TEST_F(DeferredTest, BoundCallbacksInferAndPreserveResultTypes)
{
  auto zero = rd::create_deferred_callback<>(node, []() {return 42;});
  auto one = rd::create_deferred_callback<int>(node, [](int value) {return std::to_string(value);});
  auto many = rd::create_deferred_callback<int, std::string>(
    node, [](int id, std::string name) {return std::make_pair(id, std::move(name));});
  static_assert(std::is_same_v<decltype(zero), std::shared_ptr<rd::DeferredCallback<int()>>>);
  static_assert(std::is_same_v<decltype(one),
    std::shared_ptr<rd::DeferredCallback<std::string(int)>>>);
  auto a = zero->submit();
  auto b = one->submit(7);
  auto c = many->submit(42, "example");
  static_assert(std::is_same_v<decltype(a), rd::Submission<int>>);
  static_assert(std::is_same_v<decltype(c), rd::Submission<std::pair<int, std::string>>>);
  ASSERT_TRUE(a.accepted && b.accepted && c.accepted);
  ASSERT_TRUE(spin_until([&]() {
    return a.wait_for(0s) == std::future_status::ready &&
           b.wait_for(0s) == std::future_status::ready &&
           c.wait_for(0s) == std::future_status::ready;
  }));
  EXPECT_EQ(a.get(), 42);
  EXPECT_EQ(b.get(), "7");
  EXPECT_EQ(c.get(), std::make_pair(42, std::string("example")));

  int state = 21;
  // An explicitly declared signature supports reference results to caller-owned state.
  rd::DeferredCallback<int &()> reference(node, [&]() -> int & {return state;});
  auto borrowed = reference.submit();
  ASSERT_TRUE(spin_until([&]() {return borrowed.wait_for(0s) == std::future_status::ready;}));
  EXPECT_EQ(&borrowed.get(), &state);
}

TEST_F(DeferredTest, BoundCallbacksTransferMoveOnlyArgumentsAndResults)
{
  auto callback = rd::create_deferred_callback(
    node, [offset = std::make_unique<int>(2)](std::unique_ptr<int> value) {
      *value += *offset;
      return value;
    });
  auto input = std::make_unique<int>(40);
  auto address = input.get();
  auto future = callback->submit(std::move(input));
  ASSERT_EQ(input, nullptr);
  ASSERT_TRUE(spin_until([&]() {return future.wait_for(0s) == std::future_status::ready;}));
  callback.reset();  // The completed future owns its result independently of the callback.
  auto result = future.get();
  EXPECT_EQ(result.get(), address);
  EXPECT_EQ(*result, 42);
}

TEST_F(DeferredTest, BoundCallbackResultsAndExceptionsFollowSubmissionMode)
{
  int calls = 0, posted_errors = 0;
  auto callback = rd::create_deferred_callback<int>(node, [&](int value) {
    ++calls;
    if (value < 0) {throw std::logic_error("bound failure");}
    return value * 2;
  }, nullptr, {}, [&](std::exception_ptr error) {
    ++posted_errors;
    EXPECT_THROW(std::rethrow_exception(error), std::logic_error);
  });
  // post still returns acceptance even though the predefined function returns int.
  EXPECT_TRUE(callback->post(1));
  EXPECT_TRUE(callback->post(-1));
  auto success = callback->submit(21);
  auto failure = callback->submit(-1);
  ASSERT_TRUE(spin_until([&]() {return failure.wait_for(0s) == std::future_status::ready;}));
  EXPECT_EQ(success.get(), 42);
  EXPECT_THROW(failure.get(), std::logic_error);
  EXPECT_EQ(calls, 4);
  EXPECT_EQ(posted_errors, 1);
}

TEST_F(DeferredTest, BoundResultFuturesSettleForEveryOverflowPolicyAndClosure)
{
  using P = rd::OverflowPolicy;
  for (auto options : {rd::QueueOptions{P::KeepAll, 0}, {P::DropOldest, 1},
      {P::DropNewest, 1}, {P::KeepLatest, 1}})
  {
    auto callback = rd::create_deferred_callback<int>(node, [](int value) {return value;},
      nullptr, options);
    auto first = callback->submit(1);
    auto second = callback->submit(2);
    EXPECT_EQ(second.accepted, options.policy != P::DropNewest);
    ASSERT_TRUE(spin_until([&]() {
      return first.wait_for(0s) == std::future_status::ready &&
             second.wait_for(0s) == std::future_status::ready;
    }));
    if (options.policy == P::DropOldest || options.policy == P::KeepLatest) {
      EXPECT_THROW(first.get(), rd::TaskCancelled);
    } else {
      EXPECT_EQ(first.get(), 1);
    }
    if (options.policy == P::DropNewest) {
      EXPECT_THROW(second.get(), rd::TaskRejected);
    } else {
      EXPECT_EQ(second.get(), 2);
    }
    auto cleared = callback->submit(3);
    EXPECT_EQ(callback->clear(), 1u);
    ASSERT_EQ(cleared.wait_for(0s), std::future_status::ready);
    EXPECT_THROW(cleared.get(), rd::TaskCancelled);
    auto closed = callback->submit(4);
    callback->close();
    ASSERT_EQ(closed.wait_for(0s), std::future_status::ready);
    EXPECT_THROW(closed.get(), rd::TaskCancelled);
    auto rejected = callback->submit(5);
    EXPECT_FALSE(rejected.accepted);
    ASSERT_EQ(rejected.wait_for(0s), std::future_status::ready);
    EXPECT_THROW(rejected.get(), rd::TaskRejected);
  }
}
