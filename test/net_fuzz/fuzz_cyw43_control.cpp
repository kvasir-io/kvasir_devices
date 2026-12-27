// The CYW43 radio's receive side above the bus (Kvasir::CYW43::Ll): the gSPI interrupt and status words, the
// SDPCM frame and its three channels - control (an ioctl's reply), async events, data - and the escan result an
// event carries (Cyw43Scan.hpp).
//
// WHY THIS TARGET EXISTS
//
// Every length here comes off the bus: the F2 packet length in the status word, the SDPCM frame size and its
// complement, the SDPCM header length, the BDC data offset, the CDC header, an event's fixed offsets, a beacon's
// element offsets. The SDPCM header length was used unchecked on two of the three channels until a review found it
// (Cyw43Ll.hpp parseSdpcm), and an ioctl reply of exactly two headers was refused by an off-by-one bound for
// months (test_cyw43_ll_control.cpp). Nothing had fuzzed any of it.
//
// WHAT THE INPUT MEANS
//
// The input is the chip. Every byte the low-level layer READS from the bus - register values, the frame - and the
// host-wake line's level come from it, in the order they are read; writes are taken and dropped. The input also
// picks what the layer does next, one byte per step: poll for a packet into its own buffer, poll into an external
// one the size of a pool slot (as Cyw43Raw::pumpRx does), or run an ioctl round trip whose reply, events and data
// come from the input too.
//
// THE ORACLE
//
// ASan/UBSan for the parsing. And: whatever a packet hands up - a data frame, an event's payload, a control reply -
// lies inside the bytes the last WLAN read actually received. A frame size the SDPCM header claims beyond what the
// bus delivered is bytes nobody sent: stale contents of the buffer or of the next pool slot.

#include "kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Scan.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

namespace Cyw43Fuzz {

namespace C = Kvasir::CYW43;

void require(bool holds) {
    if(!holds) { __builtin_trap(); }
}

// A clock that moves 100 us on every read: the layer's waits (an ioctl's 500 ms, the 1000 status reads) are
// bounded in reads of the clock, and 5000 of them end the longest.
struct Clock {
    using duration   = std::chrono::nanoseconds;
    using time_point = std::chrono::time_point<Clock, duration>;

    static inline time_point current{};

    static time_point now() {
        current += std::chrono::microseconds{100};
        return current;
    }

    template<typename Duration,
             int Count>
    static void delay() {}
};

// The chip: what the bus reads is the next bytes of the script, zero once it is used up.
struct Script {
    static inline std::span<std::uint8_t const> bytes{};

    static std::uint8_t next() {
        if(bytes.empty()) { return 0; }
        auto const b = bytes.front();
        bytes        = bytes.subspan(1);
        return b;
    }
};

// What the last read of function 2 (WLAN, the F2 FIFO) received: a packet may only hand up bytes from in here.
inline std::span<std::byte const> lastWlanRead{};

struct Spi {
    static bool write(std::span<std::byte const>) { return true; }

    static bool transceive(std::span<std::byte const> tx,
                           std::span<std::byte>       rx) {
        std::uint32_t command = 0;
        for(std::size_t i = 0; i < 4 && i < tx.size(); ++i) {
            command |= std::to_integer<std::uint32_t>(tx[i]) << (8U * i);
        }
        for(auto& b : rx) { b = std::byte{Script::next()}; }
        if(((command >> 28U) & 3U) == std::to_underlying(C::Func::wlan)) { lastWlanRead = rx; }
        return true;
    }
};

struct ChipSelect {
    static void drive(bool) {}
};

// The host-wake line: one byte of the script per look, bit 0.
struct HostWake {
    static bool level() { return (Script::next() & 1U) != 0; }
};

template<typename Pin>
struct Action {
    bool level;
};

template<typename Pin>
struct Read {};

template<typename Pin>
[[nodiscard]] constexpr Action<Pin> set(Pin) {
    return {true};
}

template<typename Pin>
[[nodiscard]] constexpr Action<Pin> clear(Pin) {
    return {false};
}

template<typename Pin>
[[nodiscard]] constexpr Read<Pin> read(Pin) {
    return {};
}

template<typename... Pins>
void apply(Action<Pins>... actions) {
    (Pins::drive(actions.level), ...);
}

template<typename Pin>
std::tuple<bool> apply(Read<Pin>) {
    return {Pin::level()};
}

using Ll = C::Ll<Clock, Spi, ChipSelect, HostWake>;

inline unsigned volatile touched{};

// Inside what the bus delivered, and every byte read, so a span past an allocation is AddressSanitizer's.
void handedUp(std::span<std::uint8_t const> payload) {
    if(payload.empty()) { return; }
    auto const* const first = reinterpret_cast<std::byte const*>(payload.data());
    require(!lastWlanRead.empty());
    require(first >= lastWlanRead.data());
    require(first + payload.size() <= lastWlanRead.data() + lastWlanRead.size());
    unsigned sum = 0;
    for(auto const b : payload) { sum += b; }
    touched = sum;
}

struct Sinks {
    void onEvent(C::EventMsg const& event) {
        handedUp(event.data);
        if(event.type == C::Event::escanResult) {
            auto const parsed = C::parseEscanResult(event.data);
            if(parsed) { require(parsed.value.ssidLen <= parsed.value.ssid.size()); }
        }
    }

    void onData(std::uint8_t,
                std::span<std::uint8_t> payload) {
        handedUp(payload);
    }
};

void check(C::RxPacket const& packet,
           Sinks&             sinks) {
    using Kind = C::RxPacket::Kind;
    if(packet.kind == Kind::event) {
        sinks.onEvent(packet.event);
    } else if(packet.kind != Kind::none) {
        handedUp(packet.payload);
    }
}

}   // namespace Cyw43Fuzz

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    using namespace Cyw43Fuzz;
    if(size < 1) { return 0; }
    Clock::current = {};
    lastWlanRead   = {};
    Script::bytes  = std::span{data, size};

    // On the heap, so a frame read past the layer's own buffer leaves the allocation.
    auto  ll = std::make_unique<Ll>();
    Sinks sinks{};
    ll->onEvent = Ll::EventSink::bind<&Sinks::onEvent>(sinks);
    ll->onData  = Ll::DataSink::bind<&Sinks::onData>(sinks);
    // Bit 0 of the first byte: the bus is awake already, or the wake-up handshake runs from the script too.
    ll->busUp = (Script::next() & 1U) != 0;

    for(int step = 0; step < 64 && !Script::bytes.empty(); ++step) {
        auto const op = Script::next();
        switch(op % 4U) {
        case 0: check(ll->pollPacket(), sinks); break;
        case 1:
            {
                // A pool slot behind its receive offset, as pumpRx hands it over - its own allocation.
                std::vector<std::uint8_t> slot(1536 - 32);
                check(ll->pollPacket(slot), sinks);
                break;
            }
        case 2:
            {
                // An ioctl round trip: the reply copied into `out`, events and data on the way dispatched.
                std::array<std::uint8_t, 64> out{};
                (void)ll->getIovar("cur_etheraddr", std::span{out}.first(op / 4U % out.size()));
                break;
            }
        default:
            // The id the chip's next reply must carry moves, so an old reply is refused and the window wraps.
            ll->reqIoctlId   = static_cast<std::uint16_t>(Script::next() << 8U | Script::next());
            ll->ioctlIdFirst = static_cast<std::uint16_t>(ll->reqIoctlId - (op >> 2U));
            break;
        }
    }
    return 0;
}
