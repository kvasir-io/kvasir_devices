#pragma once
// An iperf2-compatible throughput server (`iperf -c <host>` and `iperf -c <host> -u`),
// as two services: a TCP sink that counts what arrives on port 5001, and a UDP sink that
// counts datagrams by the sequence number iperf puts in them, tracks loss, reordering and
// jitter, and answers the client's final datagram with the server report iperf expects
// (iperf 2.2.1, include/payloads.h: `server_hdr_v1`, ten big-endian 32-bit words, behind the
// echoed `UDP_datagram`, which is sixteen bytes - id, tv_sec, tv_usec, id2 - and where the
// client looks for the report: src/Client.cpp reads it at `(UDP_datagram*)buffer + 1`).
// A TCP client needs no report: it prints its own numbers and the server's interval log
// shows what really arrived.
//
//   Kvasir::Net::iperf::TcpServer tcp{node.tcp(Kvasir::Net::iperf::defaultPort)};
//   Kvasir::Net::iperf::UdpServer udp{node.udp(Kvasir::Net::iperf::defaultPort)};
//   Kvasir::Net::ServiceGroup     group{node, tcp, udp};
//   ...
//   auto const bytes = tcp.takeInterval();   // once a second: bytes since the last call
//
// Not covered: the `-d` / `-r` dual and trade-off modes (the server would have to connect
// back), iperf3 (a different protocol), the extended reports (`server_hdr_extension`), and
// sequence numbers past 31 bits: the client splits its 64-bit number into `id` (low half)
// and `id2`, and the low half is what is counted here (iperf's src/Client.cpp keeps `id`
// meaningful on its own for a server that reads only it), up to 2^31 datagrams a run.
#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Log.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <span>
#include <utility>

namespace Kvasir::Net::iperf {

constexpr std::uint16_t defaultPort    = 5001;
constexpr std::uint32_t headerVersion1 = 0x8000'0000U;

// The first sixteen bytes of every iperf UDP datagram (`struct UDP_datagram`): the sequence
// number's low half (negative in the last datagram, which asks for the report), the client's
// send time, and the sequence number's high half, which is carried and not read.
struct UdpDatagramHeader {
    std::int32_t  id{};
    std::uint32_t tvSec{};
    std::uint32_t tvUsec{};

    static constexpr std::size_t size = 16;

    static UdpDatagramHeader parse(std::span<std::byte const> data) {
        UdpDatagramHeader h{};
        if(data.size() < size) { return h; }
        h.id     = static_cast<std::int32_t>(loadBigEndian<std::uint32_t>(data, 0));
        h.tvSec  = loadBigEndian<std::uint32_t>(data, 4);
        h.tvUsec = loadBigEndian<std::uint32_t>(data, 8);
        return h;
    }
};

// What the UDP server sends back after the last datagram: iperf's server_hdr_v1. `datagrams` is the highest
// sequence number seen - how many the client sent, not how many arrived - and `lost` the gaps in the sequence
// less the datagrams that arrived late (src/Reporter.c).
struct ServerReport {
    std::uint64_t bytes{};
    std::uint32_t stopSec{};
    std::uint32_t stopUsec{};
    std::uint32_t lost{};
    std::uint32_t outOfOrder{};
    std::uint32_t datagrams{};
    std::uint32_t jitterSec{};
    std::uint32_t jitterUsec{};

    static constexpr std::size_t size = UdpDatagramHeader::size + 10 * 4;

    // The report as it goes on the wire, behind the client's last header echoed back.
    void write(std::span<std::byte>       out,
               std::span<std::byte const> lastHeader) const {
        for(std::size_t i = 0; i < UdpDatagramHeader::size; ++i) {
            out[i] = i < lastHeader.size() ? lastHeader[i] : std::byte{0};
        }
        auto const word = [&](std::size_t n, std::uint32_t v) {
            storeBigEndian<std::uint32_t>(out, UdpDatagramHeader::size + 4 * n, v);
        };
        word(0, headerVersion1);
        word(1, static_cast<std::uint32_t>(bytes >> 32));
        word(2, static_cast<std::uint32_t>(bytes));
        word(3, stopSec);
        word(4, stopUsec);
        word(5, lost);
        word(6, outOfOrder);
        word(7, datagrams);
        word(8, jitterSec);
        word(9, jitterUsec);
    }
};

// TCP: everything that arrives on the port is counted and dropped, per connection and in
// total. A connection's bytes and duration are what `iperf -c` measures from its side.
template<typename Port, std::size_t MaxConnections = 8>
class TcpServer {
public:
    using Clock = typename Port::Clock;

    struct Totals {
        std::uint64_t bytes{};
        std::uint32_t connections{};
        std::uint32_t finished{};
        std::uint64_t lastBytes{};      ///< of the last connection that closed
        Millis32      lastDuration{};   ///< how long it was open
    };

    explicit TcpServer(Port port) : port_{port} {}

    template<typename TickT>
    void service(TickT const& tick) {
        port_.service(
          [&](auto& conn) {
              std::size_t got = 0;
              // Several views per pass: one would cap the rate at the poll rate.
              for(int drained = 0; drained < 8; ++drained) {
                  auto received = conn.receiveView();
                  if(!received) { break; }
                  auto const n = received.bytes().size();
                  received.commit(n);
                  got += n;
              }
              totals_.bytes += got;
              interval_ += got;
              // The connection's own bookkeeping rides in a small table keyed by the
              // pool slot; a connection that closed is reported once.
              auto& slot = slot_(conn);
              slot.bytes += got;
              if(conn.closed() && slot.open) {
                  slot.open = false;
                  ++totals_.finished;
                  totals_.lastBytes = slot.bytes;
                  totals_.lastDuration
                    = std::chrono::duration_cast<std::chrono::milliseconds>(tick.now - slot.since);
                  NET_LOG_D("iperf tcp: {} bytes in {} from {} port {}: {} kbit/s",
                            slot.bytes,
                            totals_.lastDuration,
                            conn.remoteIp(),
                            conn.remotePort(),
                            kbitPerS(slot.bytes, totals_.lastDuration));
              }
          },
          [&](auto& conn) {
              ++totals_.connections;
              auto& slot = slot_(conn);
              slot.open  = true;
              slot.bytes = 0;
              slot.since = tick.now;
              NET_LOG_D("iperf tcp: connection from {} port {}",
                        conn.remoteIp(),
                        conn.remotePort());
          });
    }

    [[nodiscard]] Totals const& totals() const { return totals_; }

    /// Bytes received since the last call: an interval report's input.
    [[nodiscard]] std::uint64_t takeInterval() {
        auto const n = interval_;
        interval_    = 0;
        return n;
    }

    // Bits per millisecond are kbit/s.
    static constexpr std::uint32_t kbitPerS(std::uint64_t bytes,
                                            Millis32      duration) {
        return duration == Millis32{0} ? 0U
                                       : static_cast<std::uint32_t>(bytes * 8U / duration.count());
    }

private:
    struct Slot {
        bool                       open{};
        std::uint64_t              bytes{};
        typename Clock::time_point since{};
        IpAddr                     ip{};
        std::uint16_t              port{};
    };

    // A connection's bookkeeping, keyed by its peer (unique among the connections open at
    // once); a new peer takes a free slot, or the oldest closed one.
    template<typename Conn>
    Slot& slot_(Conn& conn) {
        auto const ip   = conn.remoteIp();
        auto const port = conn.remotePort();
        for(auto& s : slots_) {
            if(s.open && s.port == port && s.ip == ip) { return s; }
        }
        for(auto& s : slots_) {
            if(!s.open) {
                s.ip   = ip;
                s.port = port;
                return s;
            }
        }
        return slots_[0];
    }

    Port                             port_;
    Totals                           totals_{};
    std::uint64_t                    interval_{};
    std::array<Slot, MaxConnections> slots_{};
};

template<typename Port>
TcpServer(Port) -> TcpServer<Port>;

// UDP: datagrams counted by the sequence number in their first word, which starts at 1; the
// last one (a negative id, its magnitude the number) is answered with the server report,
// again whenever the client repeats it. Loss is what the sequence skipped, reordering what
// arrived late - both as iperf 2.2.1's own server accounts them (src/Reporter.c) -; jitter
// is RFC 1889's smoothed interarrival estimate over the client's timestamps and this side's
// clock.
template<typename Port>
class UdpServer {
public:
    using Clock = typename Port::Clock;

    struct Totals {
        std::uint64_t bytes{};
        std::uint32_t datagrams{};
        std::uint32_t lost{};
        std::uint32_t outOfOrder{};
        std::uint32_t reports{};
        // Reports sent again because the client repeated its last datagram.
        std::uint32_t                                    reportsRepeated{};
        std::chrono::duration<std::uint32_t, std::micro> jitter{};
    };

    explicit UdpServer(Port port) : port_{std::move(port)} {}

    template<typename TickT>
    void service(TickT const& tick) {
        port_.service([&](auto& d) { onDatagram_(d, tick.now); });
    }

    [[nodiscard]] Totals const& totals() const { return totals_; }

    [[nodiscard]] std::uint64_t takeInterval() {
        auto const n = interval_;
        interval_    = 0;
        return n;
    }

    /// The last report sent, for the log.
    [[nodiscard]] ServerReport const& lastReport() const { return report_; }

private:
    template<typename Datagram>
    void onDatagram_(Datagram&                  d,
                     typename Clock::time_point now) {
        if(d.data.size() < UdpDatagramHeader::size) { return; }
        auto const header = UdpDatagramHeader::parse(d.data);

        // iperf 2.2.1, src/Server.cpp (ReadPacketID): a negative id is the run's last datagram and its magnitude
        // that datagram's sequence number; from there on it is a datagram like the others. Widened before the
        // sign is turned: the lowest id has no positive twin in 32 bits.
        bool const         last = header.id < 0;
        std::int64_t const id   = last ? -std::int64_t{header.id} : std::int64_t{header.id};

        if(!running_) {
            // The client repeats its last datagram until it has seen the report (src/Client.cpp,
            // AwaitServerFinPacket), with the same number or, 2.2.1 on the wire, each time one higher. From the same
            // peer it gets the same report again and starts no run: it is the old run's end, not a new run of one
            // datagram with all before it lost.
            if(last && haveReport_ && id >= reportedNumber_ && d.from.port == reportedPort_
               && d.from.ip == reportedIp_)
            {
                sendReport_(d);
                ++totals_.reportsRepeated;
                return;
            }
            running_     = true;
            start_       = now;
            highest_     = 0;
            gaps_        = 0;
            run_         = Totals{};
            jitter_      = std::chrono::microseconds{0};
            lastTransit_ = std::chrono::microseconds{0};
            haveTransit_ = false;
        }

        ++run_.datagrams;
        run_.bytes += d.data.size();
        interval_ += d.data.size();

        // src/Reporter.c (reporter_handle_packet_oneway_transit): sequence numbers start at 1 (src/Client.cpp sets
        // the first packetID to 1; a 0 is not accounted). "packet loss occured if the datagram numbers aren't
        // sequential": one at or below the highest seen arrived out of order, a jump past the next one is a gap,
        // and the highest seen never goes down.
        if(id > 0) {
            if(id <= highest_) {
                ++run_.outOfOrder;
            } else {
                gaps_ += static_cast<std::uint64_t>(id - highest_ - 1);
                highest_ = id;
            }
            // Jitter (RFC 1889 A.8): transit = arrival - send time; the smoothed absolute
            // difference between consecutive transits. The clocks' offset cancels.
            // The send time is the header's two wire fields.
            auto const sent
              = std::chrono::seconds{header.tvSec} + std::chrono::microseconds{header.tvUsec};
            auto const transit
              = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch())
              - sent;
            if(haveTransit_) {
                auto const delta = std::chrono::abs(transit - lastTransit_);
                jitter_ += (delta - jitter_) / 16;
            }
            lastTransit_ = transit;
            haveTransit_ = true;
        }
        if(!last) { return; }

        // The run's end. src/Reporter.c: "assume most of the time out-of-order packets are not duplicate packets,
        // so conditionally subtract them from the lost packets" - the loss is the gaps less the late arrivals, not
        // below zero - and the datagram count is the highest sequence number, which is how many the client sent.
        run_.lost
          = static_cast<std::uint32_t>(gaps_ > run_.outOfOrder ? gaps_ - run_.outOfOrder : 0);
        auto const elapsed = std::chrono::duration_cast<std::chrono::microseconds>(now - start_);
        // The report's wire fields: seconds and microseconds, as iperf2's server_hdr_v1 has them.
        report_ = ServerReport{
          .bytes      = run_.bytes,
          .stopSec    = static_cast<std::uint32_t>(elapsed.count() / 1'000'000),
          .stopUsec   = static_cast<std::uint32_t>(elapsed.count() % 1'000'000),
          .lost       = run_.lost,
          .outOfOrder = run_.outOfOrder,
          .datagrams  = static_cast<std::uint32_t>(highest_),
          .jitterSec  = static_cast<std::uint32_t>(jitter_.count() / 1'000'000),
          .jitterUsec = static_cast<std::uint32_t>(jitter_.count() % 1'000'000),
        };
        sendReport_(d);
        haveReport_     = true;
        reportedNumber_ = id;
        reportedIp_     = d.from.ip;
        reportedPort_   = d.from.port;
        ++totals_.reports;
        totals_.bytes += run_.bytes;
        totals_.datagrams += run_.datagrams;
        totals_.lost += run_.lost;
        totals_.outOfOrder += run_.outOfOrder;
        totals_.jitter = jitter_;
        NET_LOG_D("iperf udp: {} datagrams, {} bytes in {}, {} lost, {} out of order, jitter {}",
                  run_.datagrams,
                  run_.bytes,
                  std::chrono::duration_cast<std::chrono::milliseconds>(elapsed),
                  run_.lost,
                  run_.outOfOrder,
                  jitter_);
        running_ = false;
    }

    // The report behind the last datagram's own header, to whoever sent that datagram.
    template<typename Datagram>
    void sendReport_(Datagram& d) {
        std::array<std::byte, ServerReport::size> out{};
        report_.write(out, d.data.first(UdpDatagramHeader::size));
        (void)port_->reply(d, std::span<std::byte const>{out});
    }

    Port                       port_;
    Totals                     totals_{};
    Totals                     run_{};
    ServerReport               report_{};
    std::uint64_t              interval_{};
    bool                       running_{false};
    typename Clock::time_point start_{};
    // The highest sequence number seen in this run, and the sum of the gaps the sequence jumped. 64 bits: the
    // last datagram's number is the magnitude of a negative 32-bit id, which can be 2^31.
    std::int64_t              highest_{};
    std::uint64_t             gaps_{};
    std::chrono::microseconds jitter_{};
    std::chrono::microseconds lastTransit_{};
    bool                      haveTransit_{false};
    // The last datagram the last report answered: the client may send it again.
    bool          haveReport_{false};
    std::int64_t  reportedNumber_{};
    IpAddr        reportedIp_{};
    std::uint16_t reportedPort_{};
};

template<typename Port>
UdpServer(Port) -> UdpServer<Port>;

}   // namespace Kvasir::Net::iperf
