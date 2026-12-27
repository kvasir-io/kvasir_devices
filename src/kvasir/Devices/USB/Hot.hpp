#pragma once

// USB_HOT: a function every packet of a bulk endpoint runs through - the interrupt's dispatch, an endpoint's packets
// taken and armed, its queue's two sides -, whose speed depends on where it runs. On a Kvasir firmware it is the SDK's
// KVASIR_HOT_FUNC (kvasir/Util/attributes.hpp), and the image's HOT_FUNCS option places it: off (the default: nothing
// changes), flash (grouped at the start of .text) or ram (copied to RAM at boot). Without the SDK it is empty.
//
// Why: on a chip that runs from flash through a cache smaller than its main loop (an RP2350's 16 KiB) this path is
// fetched from the flash again for every packet, and how much of it is an accident of the image's addresses, drawn again
// by every change anywhere in the image. Measured on an RP2350 that took 384 KiB from its host beside a network stack:
// 1.37 to 1.86 s for the same source with 0 to 5 KiB of unused bytes in front of it, 1.36 s in each of three such
// placements with this path in RAM (5.4 KiB, the application's own pass over its channels included). The likely way it
// costs that much, not measured by itself: a full-speed OUT packet the endpoint is not armed for is answered with a NAK
// after the host has sent all of it, and is sent again, some 50 us each time.
//
// Inlined, a function runs where its caller runs. A USB_HOT entry point that code outside the hot set calls is
// gnu::noinline too.
//
// USB_COLD: a rare path the interrupt calls (a SETUP, a bus reset, a suspend, a cancel's answer). It stays out of line,
// so it does not ride into RAM inlined in the interrupt handler.
#define USB_COLD gnu::cold, gnu::noinline

#if __has_include("kvasir/Util/attributes.hpp")
    #include "kvasir/Util/attributes.hpp"
    #define USB_HOT KVASIR_HOT_FUNC
#else
    #define USB_HOT
#endif
