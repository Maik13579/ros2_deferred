// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef RCLCPP_DEFERRED__DETAIL__CALLBACK_SIGNATURE_HPP_
#define RCLCPP_DEFERRED__DETAIL__CALLBACK_SIGNATURE_HPP_

#include <functional>
#include <type_traits>

namespace rclcpp_deferred::detail
{
/// Inspect a unique callable signature, removing argument references for owned storage.
template<class F, class = void>
struct CallableSignature {};

template<class R, class... Args>
struct CallableSignature<R(Args...)>
{
  using type = R(std::decay_t<Args>...);
};

template<class R, class... Args>
struct CallableSignature<R (*)(Args...)> : CallableSignature<R(Args...)> {};

template<class R, class... Args>
struct CallableSignature<R (*)(Args...) noexcept> : CallableSignature<R(Args...)> {};

// These member signatures describe a functor's operator(), excluding its implicit this.
template<class C, class R, class... Args>
struct CallableSignature<R (C::*)(Args...)> : CallableSignature<R(Args...)> {};

template<class C, class R, class... Args>
struct CallableSignature<R (C::*)(Args...) const> : CallableSignature<R(Args...)> {};

template<class C, class R, class... Args>
struct CallableSignature<R (C::*)(Args...) noexcept> : CallableSignature<R(Args...)> {};

template<class C, class R, class... Args>
struct CallableSignature<R (C::*)(Args...) const noexcept> : CallableSignature<R(Args...)> {};

template<class C, class R, class... Args>
struct CallableSignature<R (C::*)(Args...) &> : CallableSignature<R(Args...)> {};

template<class C, class R, class... Args>
struct CallableSignature<R (C::*)(Args...) const &> : CallableSignature<R(Args...)> {};

template<class C, class R, class... Args>
struct CallableSignature<R (C::*)(Args...) & noexcept> : CallableSignature<R(Args...)> {};

template<class C, class R, class... Args>
struct CallableSignature<R (C::*)(Args...) const & noexcept> : CallableSignature<R(Args...)> {};

template<class F>
struct CallableSignature<F, std::void_t<decltype(&F::operator())>>
  : CallableSignature<decltype(&F::operator())> {};

template<class F>
struct CallableSignature<std::reference_wrapper<F>> : CallableSignature<std::decay_t<F>> {};

/// Preserve zero-argument invocation of generic or overloaded callables.
template<class F, class = void>
struct DeducedCallbackSignature
{
  static_assert(std::is_invocable_v<F &>,
    "cannot deduce callback arguments; pass explicit argument types to create_deferred_callback");
  using Result = std::invoke_result_t<F &>;
  using type = Result();
};

template<class F>
struct DeducedCallbackSignature<F, std::void_t<
    std::enable_if_t<!std::is_member_function_pointer_v<F>>,
    typename CallableSignature<F>::type>> : CallableSignature<F> {};

/// Explicit arguments select generic/overloaded invocations; an empty pack enables deduction.
template<class F, class... Args>
struct CallbackSignatureFor
{
  using Result = std::invoke_result_t<F &, Args...>;
  using type = Result(Args...);
};

template<class F>
struct CallbackSignatureFor<F> : DeducedCallbackSignature<F> {};
}  // namespace rclcpp_deferred::detail
#endif  // RCLCPP_DEFERRED__DETAIL__CALLBACK_SIGNATURE_HPP_
