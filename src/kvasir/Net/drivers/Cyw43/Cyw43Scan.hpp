#pragma once
// Scanning for access points: the escan request, and the parser for the
// results the chip sends back as async events.
//
// NOTHING HERE TOUCHES THE CHIP, and that is the point. An escan result is a
// packed Broadcom structure that arrives off the air from a stranger's beacon,
// with lengths and offsets inside it that nothing else validates; a parser for
// that belongs where a host test with ASan can throw malformed input at it,
// not behind a bus that only exists on the board. Cyw43Raw.hpp holds the state
// - when a scan is running, what it found - and calls in here for the bytes.
//
// The wire format was read out of the vendor driver
// (pico-sdk/lib/cyw43-driver/src/cyw43_ll.{c,h}: cyw43_wifi_scan_options_t,
// cyw43_scan_result_internal_t, cyw43_ll_wifi_parse_scan_result) as protocol
// documentation. No vendor code is reproduced; the offsets below are derived
// from those declarations and re-derived in the comments so the derivation can
// be checked without the vendor tree at hand.

// Deliberately includes nothing from this driver: the point of the file is
// that it can be compiled and fuzzed on a host with no chip, no bus and no
// firmware blob in sight.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace Kvasir { namespace CYW43 {

    // What a network is protected with, as far as a scan can tell: the beacon
    // says which key management it offers, not which one a join would end up
    // using. Ordered by strength so the strongest advertised scheme wins when
    // an AP offers several (a WPA/WPA2 mixed-mode beacon carries both IEs).
    enum class Security : std::uint8_t { open, wep, wpa, wpa2 };

    [[nodiscard]] constexpr std::string_view describe(Security s) {
        switch(s) {
        case Security::open: return "open";
        case Security::wep:  return "wep";
        case Security::wpa:  return "wpa";
        case Security::wpa2: return "wpa2";
        }
        return "?";
    }

    struct ScanResult {
        // Sanitised at parse time - see sanitiseSsid below. Never longer than
        // 32 bytes, which is the 802.11 limit and the size of the field the
        // beacon carries it in.
        std::array<char, 32>        ssid{};
        std::uint8_t                ssidLen{};
        std::array<std::uint8_t, 6> bssid{};
        std::int16_t                rssi{};   // dBm, negative
        std::uint8_t                channel{};
        Security                    security{};

        [[nodiscard]] std::string_view name() const { return {ssid.data(), ssidLen}; }
    };

    namespace escan {

        // ---- the request ---------------------------------------------------
        //
        // cyw43_wifi_scan_options_t with natural alignment, which is what the
        // firmware expects because that is how the vendor driver declares and
        // memcpy-free-sends it:
        //
        //   version      u32 @ 0    ESCAN_REQ_VERSION
        //   action       u16 @ 4    WL_SCAN_ACTION_START
        //   syncId      u16 @ 6
        //   ssid_len     u32 @ 8    0 = every network
        //   ssid[32]        @ 12
        //   bssid[6]        @ 44    all-ff = any
        //   bss_type      i8 @ 50   2 = any
        //   scan_type     i8 @ 51   0 = active
        //   nprobes      i32 @ 52   -1 = firmware default
        //   active_time  i32 @ 56   -1
        //   passive_time i32 @ 60   -1
        //   home_time    i32 @ 64   -1
        //   channel_num  i32 @ 68   0 = every channel
        //   channel_list u16 @ 72
        //   (two bytes of tail padding to the u32 alignment of the struct)
        inline constexpr std::size_t requestSize = 76;

        inline constexpr std::uint32_t reqVersion  = 1;
        inline constexpr std::uint16_t actionStart = 1;
        inline constexpr std::int8_t   bssTypeAny  = 2;

        // Event `status` values that arrive on Event::escanResult. Shared with
        // the join paths in the vendor firmware, hence the generic names.
        inline constexpr std::uint32_t statusSuccess = 0;
        inline constexpr std::uint32_t statusPartial = 8;   // one BSS follows
        inline constexpr std::uint32_t statusAbort   = 4;

        inline void storeLe16(std::span<std::byte> out,
                              std::size_t          at,
                              std::uint16_t        value) {
            out[at]     = static_cast<std::byte>(value & 0xff);
            out[at + 1] = static_cast<std::byte>((value >> 8) & 0xff);
        }

        inline void storeLe32(std::span<std::byte> out,
                              std::size_t          at,
                              std::uint32_t        value) {
            for(std::size_t i = 0; i < 4; ++i) {
                out[at + i] = static_cast<std::byte>((value >> (8 * i)) & 0xff);
            }
        }

        [[nodiscard]] inline std::uint16_t loadLe16(std::span<std::uint8_t const> in,
                                                    std::size_t                   at) {
            return static_cast<std::uint16_t>(in[at] | (in[at + 1] << 8));
        }

        [[nodiscard]] inline std::uint32_t loadLe32(std::span<std::uint8_t const> in,
                                                    std::size_t                   at) {
            std::uint32_t value = 0;
            for(std::size_t i = 0; i < 4; ++i) {
                value |= static_cast<std::uint32_t>(in[at + i]) << (8 * i);
            }
            return value;
        }

        // ---- one result ------------------------------------------------------
        //
        // The event payload is a wl_escan_result_t: a 12-byte envelope
        // (buflen u32, version u32, syncId u16, bss_count u16) and then the
        // first wl_bss_info_t. Offsets inside that BSS block, from
        // cyw43_scan_result_internal_t with natural alignment:
        //
        //   version u32 @ 0   length u32 @ 4    bssid[6] @ 8
        //   beacon_period u16 @ 14              capability u16 @ 16
        //   ssid_len u8 @ 18                    ssid[32] @ 19
        //   (5 bytes of padding to align the rateset)
        //   rateset_count u32 @ 52              rates[16] @ 56
        //   chanspec u16 @ 72                   atim_window u16 @ 74
        //   dtim_period u8 @ 76                 rssi i16 @ 78
        //   phy_noise i8 @ 80  n_cap u8 @ 81    nbss_cap u32 @ 84
        //   ctl_ch u8 @ 88     reserved32 @ 92  flags u8 @ 96
        //   reserved[3] @ 97   basic_mcs[16] @ 100
        //   ie_offset u16 @ 116                 ieLength u32 @ 120
        //   SNR i16 @ 124                       (sizeof 128)
        //
        // Cross-check: the vendor's own overlay of the same bytes,
        // cyw43_ev_scan_result_t, places bssid at 20, ssid_len at 30, channel
        // at 84 and rssi at 90 counting from the payload start - which is
        // exactly BssAt plus 8, 18, 72 and 78. The two declarations agree, so
        // the padding above is not a guess.
        inline constexpr std::size_t bssAt = 12;

        inline constexpr std::size_t bssLengthAt   = bssAt + 4;
        inline constexpr std::size_t bssidAt       = bssAt + 8;
        inline constexpr std::size_t capabilityAt  = bssAt + 16;
        inline constexpr std::size_t ssidLenAt     = bssAt + 18;
        inline constexpr std::size_t ssidAt        = bssAt + 19;
        inline constexpr std::size_t chanspecAt    = bssAt + 72;
        inline constexpr std::size_t rssiAt        = bssAt + 78;
        inline constexpr std::size_t ieOffsetAt    = bssAt + 116;
        inline constexpr std::size_t ieLengthAt    = bssAt + 120;
        inline constexpr std::size_t bssInfoSize   = 128;
        inline constexpr std::size_t minResultSize = bssAt + bssInfoSize;

        inline constexpr std::uint16_t capPrivacy       = 0x0010;
        inline constexpr std::uint8_t  ieRsn            = 48;
        inline constexpr std::uint8_t  ieVendorSpecific = 221;

        // 00:50:F2:01 - the Microsoft OUI plus type 1, which is what a WPA1
        // information element is: WPA predates 802.11i having an element ID of
        // its own, so it ships as a vendor element and this is how it is
        // recognised.
        inline constexpr std::array<std::uint8_t, 4> wpaOuiType1{0x00, 0x50, 0xf2, 0x01};

    }   // namespace escan

    // Fill an escan request that asks for every network on every channel.
    //
    // `syncId` is echoed back in every result. It is not used to match results
    // to requests here - only one scan runs at a time and the completion event
    // ends it - but the firmware wants a value.
    inline void buildEscanRequest(std::span<std::byte,
                                            escan::requestSize> out,
                                  std::uint16_t                 syncId = 1) {
        std::ranges::fill(out, std::byte{0});
        escan::storeLe32(out, 0, escan::reqVersion);
        escan::storeLe16(out, 4, escan::actionStart);
        escan::storeLe16(out, 6, syncId);
        escan::storeLe32(out, 8, 0);   // ssid_len 0: not a directed scan
        // bssid all-ff: any BSS. Zeroes would be a directed probe at 00:00:...
        for(std::size_t i = 0; i < 6; ++i) { out[44 + i] = std::byte{0xff}; }
        out[50] = static_cast<std::byte>(escan::bssTypeAny);
        out[51] = std::byte{0};                                          // active scan
        for(std::size_t const at : {52U, 56U, 60U, 64U}) {               // nprobes, times
            escan::storeLe32(out, at, static_cast<std::uint32_t>(-1));   // firmware default
        }
        escan::storeLe32(out, 68, 0);   // channel_num 0: every channel
        escan::storeLe16(out, 72, 0);
    }

    // How many bytes of a well-formed UTF-8 sequence start at `at`, or 0.
    //
    // The Unicode table 3-7 ranges, in full: continuation bytes have to be
    // 80..bf, and the first continuation is narrowed for e0/ed/f0/f4 so that
    // overlong encodings (c0 af is the classic filter bypass for '/'),
    // surrogate halves and planes past U+10FFFF are all rejected rather than
    // forwarded to a browser that would render them as something else.
    [[nodiscard]] inline std::size_t utf8SequenceLength(std::span<std::uint8_t const> raw,
                                                        std::size_t                   at) {
        std::uint8_t const lead = raw[at];
        std::size_t        len  = 0;
        std::uint8_t       lo   = 0x80;
        std::uint8_t       hi   = 0xbf;
        if(lead >= 0xc2 && lead <= 0xdf) {
            len = 2;
        } else if(lead >= 0xe0 && lead <= 0xef) {
            len = 3;
            if(lead == 0xe0) { lo = 0xa0; }
            if(lead == 0xed) { hi = 0x9f; }
        } else if(lead >= 0xf0 && lead <= 0xf4) {
            len = 4;
            if(lead == 0xf0) { lo = 0x90; }
            if(lead == 0xf4) { hi = 0x8f; }
        } else {
            return 0;
        }
        if(at + len > raw.size()) { return 0; }
        for(std::size_t i = 1; i < len; ++i) {
            std::uint8_t const c = raw[at + i];
            if(c < (i == 1 ? lo : 0x80) || c > (i == 1 ? hi : 0xbf)) { return 0; }
        }
        return len;
    }

    // An SSID is 32 arbitrary bytes chosen by whoever put the access point
    // there, and it ends up in a log line and in an HTML page. Well-formed
    // UTF-8 passes through byte-for-byte - the page's <option value> has to
    // carry the exact beacon bytes or an emoji-named network can be seen but
    // never joined from the portal. Control
    // characters and ill-formed sequences still become '.', one per byte,
    // which is the trade against forwarding a terminal escape or an overlong
    // encoding into a log line and a browser.
    [[nodiscard]] inline std::uint8_t sanitiseSsid(std::span<std::uint8_t const> raw,
                                                   std::span<char,
                                                             32>                 out) {
        std::size_t const n = std::min<std::size_t>(raw.size(), out.size());
        std::size_t       i = 0;
        while(i < n) {
            char const c = static_cast<char>(raw[i]);
            if(c >= 0x20 && c <= 0x7e) {
                out[i++] = c;
                continue;
            }
            std::size_t const len = utf8SequenceLength(raw.first(n), i);
            if(len == 0) {
                out[i++] = '.';
                continue;
            }
            for(std::size_t k = 0; k < len; ++k, ++i) { out[i] = static_cast<char>(raw[i]); }
        }
        return static_cast<std::uint8_t>(n);
    }

    // Which key management the beacon's information elements advertise.
    //
    // `ies` must already be known to lie inside the payload; this walks it and
    // stops at the first element whose own length runs past the end, because a
    // truncated element list says nothing about what follows it.
    [[nodiscard]] inline Security securityFromIes(std::span<std::uint8_t const> ies,
                                                  std::uint16_t                 capability) {
        bool        rsn = false;
        bool        wpa = false;
        std::size_t at  = 0;
        while(at + 2 <= ies.size()) {
            std::uint8_t const id  = ies[at];
            std::uint8_t const len = ies[at + 1];
            if(at + 2 + len > ies.size()) { break; }
            if(id == escan::ieRsn) {
                rsn = true;
            } else if(id == escan::ieVendorSpecific && len >= 4
                      && std::ranges::equal(ies.subspan(at + 2, 4), escan::wpaOuiType1))
            {
                wpa = true;
            }
            at += 2 + len;
        }
        if(rsn) { return Security::wpa2; }
        if(wpa) { return Security::wpa; }
        if((capability & escan::capPrivacy) != 0) { return Security::wep; }
        return Security::open;
    }

    // Why a result yielded no network, which is NOT one question but two.
    //
    // These used to be the same `nullopt`, and conflating them misleads: a
    // site where the only 2.4 GHz network is the one already
    // joined, surrounded by access points that suppress their names, reported
    // "1 network found" and looked exactly like a broken parser. `hidden` is
    // the air being coy; `malformed` is this code or the chip being wrong. A
    // device that cannot tell a user which one it is leaves them guessing at
    // the same thing.
    enum class ScanParse : std::uint8_t { ok, hidden, malformed };

    struct ParsedScanResult {
        ScanParse  status{ScanParse::malformed};
        ScanResult value{};

        [[nodiscard]] constexpr explicit operator bool() const { return status == ScanParse::ok; }
    };

    // Parse the first BSS out of one escan result event.
    //
    // Only the FIRST BSS is read. `bss_count` can in principle exceed one, and
    // the vendor driver ignores the rest too; walking further would mean
    // trusting `bss.length` to step with, which is the field least worth
    // trusting in the structure.
    [[nodiscard]] inline ParsedScanResult parseEscanResult(std::span<std::uint8_t const> payload) {
        if(payload.size() < escan::minResultSize) { return {.status = ScanParse::malformed}; }

        std::uint8_t const ssidLen = payload[escan::ssidLenAt];
        // An access point that suppresses its name sends a zero-length SSID in
        // its beacon. That is a real network we simply cannot name, not a bad
        // frame - an active scan's probe response would carry the name, and
        // this driver does not do directed probes.
        if(ssidLen == 0) { return {.status = ScanParse::hidden}; }
        if(ssidLen > 32) { return {.status = ScanParse::malformed}; }

        ScanResult result{};
        result.ssidLen
          = sanitiseSsid(payload.subspan(escan::ssidAt, ssidLen), std::span<char, 32>{result.ssid});
        std::ranges::copy(payload.subspan(escan::bssidAt, 6), result.bssid.begin());
        result.rssi = static_cast<std::int16_t>(escan::loadLe16(payload, escan::rssiAt));
        // The chanspec packs band and bandwidth into the upper bits; the
        // control channel is the low byte.
        result.channel
          = static_cast<std::uint8_t>(escan::loadLe16(payload, escan::chanspecAt) & 0xff);

        auto const capability = escan::loadLe16(payload, escan::capabilityAt);
        auto const bssLength  = escan::loadLe32(payload, escan::bssLengthAt);
        auto const ieOffset   = escan::loadLe16(payload, escan::ieOffsetAt);
        auto const ieLength   = escan::loadLe32(payload, escan::ieLengthAt);

        // TWO bounds, not one. The vendor checks the elements against
        // `bss.length` and then indexes the buffer with them - but
        // `bss.length` is itself a field out of the same untrusted structure,
        // so agreeing with it proves only that the beacon is self-consistent.
        // What has to hold is that the elements lie inside the bytes actually
        // received. A beacon claiming a 4 GB element block passes the first
        // test and walks off the end.
        std::uint64_t const ieEnd = static_cast<std::uint64_t>(ieOffset) + ieLength;
        if(ieEnd <= bssLength && escan::bssAt + ieEnd <= payload.size()) {
            result.security = securityFromIes(
              payload.subspan(escan::bssAt + ieOffset, static_cast<std::size_t>(ieLength)),
              capability);
        } else {
            // The element block is unusable, but the capability bit is in the
            // fixed part and still readable. Reporting "secured, scheme
            // unknown" beats reporting an open network that is not one.
            result.security
              = (capability & escan::capPrivacy) != 0 ? Security::wep : Security::open;
        }
        return {.status = ScanParse::ok, .value = result};
    }

}}   // namespace Kvasir::CYW43
