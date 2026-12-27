#pragma once
// The stack's log lines. It has no logger of its own: every line goes through NET_LOG_D /
// NET_LOG_I / NET_LOG_W / NET_LOG_E, format-string first, std::format syntax.
//
// An application says where they go by defining the four macros before any net header, or
// by having uc_log on its include path (the Kvasir SDK's logger; the test suites shim it),
// in which case they become UC_LOG_* lines. Without either they compile to nothing; the
// arguments are still evaluated, so a variable that exists only to be logged is not unused.
// No crit level: the stack never ends a run. A re-initialisation or a refused input is a warning, a
// function lost (link, lease, a part that does not answer) an error (Kvasir's check_fatal_sites.py, error mode).
#ifndef NET_LOG_D
    #if defined(NET_LOG_UC_LOG) || __has_include(<uc_log/uc_log.hpp>)
        #include <uc_log/uc_log.hpp>
        #define NET_LOG_D(...) UC_LOG_D(__VA_ARGS__)
        #define NET_LOG_I(...) UC_LOG_I(__VA_ARGS__)
        #define NET_LOG_W(...) UC_LOG_W(__VA_ARGS__)
        #define NET_LOG_E(...) UC_LOG_E(__VA_ARGS__)
    #else
namespace Kvasir::Net::Detail {
template<typename... Ts>
constexpr void discardLog(Ts const&...) {}
}   // namespace Kvasir::Net::Detail

        #define NET_LOG_D(...) ::Kvasir::Net::Detail::discardLog(__VA_ARGS__)
        #define NET_LOG_I(...) ::Kvasir::Net::Detail::discardLog(__VA_ARGS__)
        #define NET_LOG_W(...) ::Kvasir::Net::Detail::discardLog(__VA_ARGS__)
        #define NET_LOG_E(...) ::Kvasir::Net::Detail::discardLog(__VA_ARGS__)
    #endif
#endif
