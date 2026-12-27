#pragma once
// Non-owning, allocation-free callable reference - the modern replacement for
// the C-style "void* context + function pointer" pairs that used to plumb
// callbacks through the stack. Trivially copyable, two words, and either
// binds a callable object by reference or a member function of an object:
//
//   FunctionRef<bool(Packet&&)> sink = FunctionRef<bool(Packet&&)>::bind<&Driver::stage>(drv);
//
// The referenced object must outlive the FunctionRef (the usual lifetime
// rule for drivers and the stack, which own each other for the program's
// duration). A default-constructed FunctionRef is falsy; invoking it is a
// no-op returning a value-initialized result.

#include <functional>
#include <memory>
#include <type_traits>
#include <utility>

namespace Kvasir::Net {

template<typename Signature>
class FunctionRef;

template<typename Result, typename... Args>
class FunctionRef<Result(Args...)> {
public:
    constexpr FunctionRef() = default;

    template<typename Callable>
        requires(!std::is_same_v<std::remove_cvref_t<Callable>,
                                 FunctionRef>
                 && std::is_invocable_r_v<Result,
                                          Callable&,
                                          Args...>)
    constexpr FunctionRef(Callable& callable)
      : object_{std::addressof(callable)}
      , invoke_{[](void* object,
                   Args... args) -> Result {
          return std::invoke(*static_cast<Callable*>(object), std::forward<Args>(args)...);
      }} {}

    // Bind a member function: FunctionRef<Sig>::bind<&Type::method>(instance)
    template<auto Method,
             typename Owner>
        requires std::is_invocable_r_v<Result,
                                       decltype(Method),
                                       Owner&,
                                       Args...>
    [[nodiscard]] static constexpr FunctionRef bind(Owner& instance) {
        FunctionRef reference;
        reference.object_ = std::addressof(instance);
        reference.invoke_ = [](void* object, Args... args) -> Result {
            return std::invoke(Method, *static_cast<Owner*>(object), std::forward<Args>(args)...);
        };
        return reference;
    }

    constexpr Result operator()(Args... args) const {
        if(invoke_ == nullptr) { return Result(); }
        return invoke_(object_, std::forward<Args>(args)...);
    }

    [[nodiscard]] constexpr explicit operator bool() const { return invoke_ != nullptr; }

private:
    void* object_{};
    Result (*invoke_)(void*,
                      Args...){};
};

}   // namespace Kvasir::Net
