#pragma once
// The two compiler attributes the stack uses, spelled once. Overridable by defining them
// before any net header.
#ifndef NET_ALWAYS_INLINE
    #if defined(__clang__) || defined(__GNUC__)
        #define NET_ALWAYS_INLINE gnu::always_inline
    #else
        #define NET_ALWAYS_INLINE
    #endif
#endif
