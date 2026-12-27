#pragma once
#include <cassert>

// NET_DCHECK(condition): what the code relies on, checked again the long way in the builds that look for faults - the
// host tests, and a firmware's debug and sanitize variants (its KVASIR_DCHECK_LEVEL, 0 in the release variants). For a
// check in a path that every frame or service pass takes: the condition is not evaluated where it is off, as in the
// host's benchmark (NET_NO_DCHECK). An assert, not the SDK's KVASIR_DCHECK: the network stack's core includes the
// standard library only.
#if defined(NET_NO_DCHECK) || (defined(KVASIR_DCHECK_LEVEL) && KVASIR_DCHECK_LEVEL == 0)
    #define NET_DCHECK(condition) static_cast<void>(sizeof(condition))
#else
    #define NET_DCHECK(condition) assert(condition)
#endif
