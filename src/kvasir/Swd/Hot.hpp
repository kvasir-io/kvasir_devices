#pragma once

// SWD_HOT: a function on the path of a burst of the debug wire - a list of transfers built, sent and its answers taken
// apart - whose speed depends on where it runs. On a Kvasir firmware it is the SDK's KVASIR_HOT_FUNC
// (kvasir/Util/attributes.hpp), and the image's HOT_FUNCS option places it: off (the default: nothing changes), flash
// (grouped at the start of .text) or ram (copied to RAM at boot). Without that option, and in the host tests, it is
// empty and nothing of the SDK is included: the option sets KVASIR_HOT_FUNCS_RAM or KVASIR_HOT_FUNCS_FLASH.
//
// Why: a probe reads a target's log rings some hundred to some thousand times a second, each time through this path,
// with a network stack and its requests' handlers between two of them. On a chip that runs from flash through a cache
// smaller than that loop (an RP2350's 16 KiB) the path is fetched from the flash again for every pass, and that fetch,
// not its instructions, is what it costs.
//
// Inlined, a function runs where its caller runs. A SWD_HOT entry point that code outside the hot set calls is
// gnu::noinline too.
#if defined(KVASIR_HOT_FUNCS_RAM) || defined(KVASIR_HOT_FUNCS_FLASH)
    #include "kvasir/Util/attributes.hpp"
    #define SWD_HOT KVASIR_HOT_FUNC
#else
    #define SWD_HOT
#endif
