#pragma once

// NET_HOT: a function on the per-frame path of the stack or a link driver, whose speed depends on where it runs. On a
// Kvasir firmware it is the SDK's KVASIR_HOT_FUNC (kvasir/Util/attributes.hpp), and the image's HOT_FUNCS option places
// it: off (the default: nothing changes), flash (grouped at the start of .text) or ram (copied to RAM at boot). Without
// the SDK, as in the host tests, it is empty.
//
// What carries it was measured on an RP2350 + W5500 board running from flash, where the per-frame code is larger than
// the 16 KiB XIP cache. Each group was taken out in turn from a release image with all of them in RAM:
//   W5500 driver: poll, bus and RX/TX chain steps  15 KiB: upload +14 %, download +8 %, echo +15 %, small frames +12 %
//   receive: frame, IP, UDP/TCP input, checksums  14 KiB: upload +8 %, download +7 %, echo +13 %, small frames +18 %
//   transmit: TCP output, IP send and dispatch     3 KiB: upload +5 %, download +8 %, echo +9 %
// Together, about 29 KiB of RAM with the NET_COLD paths out: upload, download and echo +47-54 %, UDP download +15 %,
// small frames 2x. Measured and left out: the SPI master's request path (within noise once the rest is in RAM).
//
// The small functions the hot set calls carry it too, those a pass asks of every socket and listener among them. What
// the hot code calls in flash is more than a set of the XIP cache can hold where three of its lines meet in one (two
// ways), and which lines meet is an accident of their addresses, drawn again by every change anywhere in the image. Two
// versions of the stack missed 370 and 630 times per 1-byte echo, and the round trip followed: 0.51 and 0.59 ms. With
// these functions in RAM, 1.7 KiB, the slower one missed 200 to 290 times and took 0.48 ms.
//
// The TC6 (10BASE-T1S) and CYW43 (WiFi) drivers carry it on the same steps, picked from a profile of each, and so do
// Endian.hpp's load/store helpers. Measured the same way: with net on the second core over the W5500, TCP +34 %; over
// 10BASE-T1S the segment is the limit (+1-3 %; the idle loop rate +55 %); over WiFi TCP +8-15 %, as far as the radio
// lets it.
//
// Inlined, a function runs where its caller runs. A NET_HOT entry point that code outside the hot set calls (a
// driver's poll(), called once a pass by the application) is gnu::noinline too: once the W5500 driver's poll() had
// shrunk, the compiler inlined it into the application's flash-resident caller, and the whole receive loop ran from
// flash again.
//
// NET_COLD: a rare path that a NET_HOT function calls (ARP, ICMP, ICMPv6/NDP, IGMP). It stays out of line, so it does
// not ride into RAM inlined in its hot caller, and the call is marked unlikely there. In a W5500 image the four uses
// took 3.9 KiB off with throughput unchanged. NetStack::serviceSlow was measured as one too and stays hot: it runs
// every 4 ms, and from flash it cost download 3 % and echo 4 %. It is pinned, NET_HOT and gnu::noinline, always a
// function of its own with the hot set (in RAM with HOT_FUNCS=ram): unmarked, it ran where the inliner put it - in a
// sanitize build of an image inlined into the driver's poll, in RAM (5 KiB), in the release_log build of the same image
// a 7.8 KiB function in flash. Pinned, it took the DHCP clients' service with it (8.3-10 KiB of RAM an image);
// DhcpClient::service and Dhcpv6Client::service are NET_COLD - due on second-scale timers. LineCommandServer::dispatch
// is one for an application that places its service loop hot: once per admin line, it inlines every command's body (6
// KiB in one such image).
#define NET_COLD gnu::cold, gnu::noinline

// NET_WARM: a small function that the hot code calls out of line. In flash each of them takes lines of the RP2350's XIP
// cache, and which push each other out is an accident of the link. The image's WARM_FUNCS option (`ram`, the default is
// `off`) puts them beside the hot ones (KVASIR_WARM_FUNC). For one called in every pass or with every frame; one on a
// rare path is left alone. The image's <name>_warm.txt names what hot code calls and nobody marked; `warm_funcs.py
// --accepted` holds it against a list.

#if __has_include("kvasir/Util/attributes.hpp")
    #include "kvasir/Util/attributes.hpp"
    #define NET_HOT  KVASIR_HOT_FUNC
    #define NET_WARM KVASIR_WARM_FUNC
#else
    #define NET_HOT
    #define NET_WARM
#endif
