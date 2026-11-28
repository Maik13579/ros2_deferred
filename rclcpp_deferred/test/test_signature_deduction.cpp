// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "test_support.hpp"
#include <functional>
#include <string>
#include <type_traits>

namespace
{
int increment(int value) noexcept {return value + 1;}

struct LvalueCallable
{
  int operator()(int value) & noexcept {return value * 2;}
};

struct OverloadedCallable
{
  int operator()(int value) const {return value * 2;}
  std::string operator()(std::string value) const {return value + "!";}
};
}  // namespace

TEST_F(DeferredTest, CallbackSignaturesAreDeducedFromFunctionsAndFunctors)
{
  auto function = rd::create_deferred_callback(node, increment);
  auto mutable_lambda = rd::create_deferred_callback(
    node, [offset = 1](int value) mutable noexcept {return value + offset++;});
  auto functor = rd::create_deferred_callback(node, LvalueCallable{});
  std::function<int(int)> erased = increment;
  auto wrapped = rd::create_deferred_callback(node, std::ref(increment));
  auto erased_callback = rd::create_deferred_callback(node, erased);
  static_assert(std::is_same_v<decltype(function), std::shared_ptr<rd::DeferredCallback<int(int)>>>);
  auto a = function->submit(41);
  auto b = mutable_lambda->submit(41);
  auto c = functor->submit(21);
  auto d = wrapped->submit(41);
  auto e = erased_callback->submit(41);
  ASSERT_TRUE(spin_until([&]() {
    return a.wait_for(0s) == std::future_status::ready &&
           b.wait_for(0s) == std::future_status::ready &&
           c.wait_for(0s) == std::future_status::ready &&
           d.wait_for(0s) == std::future_status::ready &&
           e.wait_for(0s) == std::future_status::ready;
  }));
  EXPECT_EQ(a.get(), 42);
  EXPECT_EQ(b.get(), 42);
  EXPECT_EQ(c.get(), 42);
  EXPECT_EQ(d.get(), 42);
  EXPECT_EQ(e.get(), 42);
}

TEST_F(DeferredTest, DeducedCallbackArgumentsUseOwnedDecayedTypes)
{
  auto callback = rd::create_deferred_callback(
    node, [](const std::string & name, int id) {return name + ":" + std::to_string(id);});
  static_assert(std::is_same_v<decltype(callback),
    std::shared_ptr<rd::DeferredCallback<std::string(std::string, int)>>>);
  std::string name = "example";
  auto result = callback->submit(name, 42);
  name = "changed";  // Submission already copied the lvalue into owned argument storage.
  ASSERT_TRUE(spin_until([&]() {return result.wait_for(0s) == std::future_status::ready;}));
  EXPECT_EQ(result.get(), "example:42");
}

TEST_F(DeferredTest, ExplicitArgumentsSelectGenericAndOverloadedCallbacks)
{
  auto generic = rd::create_deferred_callback<int>(node, [](auto value) {return value * 2;});
  auto overloaded = rd::create_deferred_callback<std::string>(node, OverloadedCallable{});
  // A generic callable invocable without arguments retains the zero-argument form.
  auto zero = rd::create_deferred_callback<>(node, [](auto... values) {return sizeof...(values);});
  auto a = generic->submit(21);
  auto b = overloaded->submit("example");
  auto c = zero->submit();
  ASSERT_TRUE(spin_until([&]() {
    return a.wait_for(0s) == std::future_status::ready &&
           b.wait_for(0s) == std::future_status::ready &&
           c.wait_for(0s) == std::future_status::ready;
  }));
  EXPECT_EQ(a.get(), 42);
  EXPECT_EQ(b.get(), "example!");
  EXPECT_EQ(c.get(), 0u);
}
