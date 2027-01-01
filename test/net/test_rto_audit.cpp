// RtoAudit (RtoAudit.hpp), the oracle that every retransmission timeout of the simulation follows a loss it waited
// for, asked here of one connection and a wire whose ledger is written by hand: which acknowledgement in a segment the
// station had to refuse as old explains a timeout.
//
// A segment that ends before RCV.NXT as the station's last acknowledgement put it on the wire (RCV.WUP) is not
// acceptable; RFC 9293 section 3.10.7.4 answers it and drops it, its acknowledgement field unread (Linux v6.12:
// net/ipv4/tcp_input.c, tcp_sequence and tcp_validate_incoming). A peer that keeps the rules sends such a segment in
// three shapes: a repeat the first copy overtook - octets or a FIN -, an acknowledgement alone one octet before
// RCV.WUP, numbered from before a zero-window probe octet the station took (BSD's persist rule; test_sim_tcp's
// onceFailed seeds 77 and 107), and an acknowledgement alone that data the peer sent after it overtook. Any other alone
// is numbered behind what the peer had sent: a sender's bug, which explains nothing - the rule taken for any refused
// segment would excuse it.
//
// One that begins past the right edge of the window is not acceptable either (Linux: tcp_sequence, "after(seq,
// tp->rcv_nxt + tcp_receive_window(tp))"). A peer that keeps RFC 9293's rules sends there after an acknowledgement
// of ours, in a retransmission numbered before SND.WL1, advanced its SND.UNA and left its SND.WND (section 3.10.7.4;
// lwIP, test_sim_lwip's onceFailed seeds 98 and 186). Past the farthest edge the station offered, scaled as both SYNs
// agreed (RFC 7323 section 2.3), and only where the station counted a segment outside its window in a pass of the
// step that handed it over - its window may be larger than the one on the wire, and then it read the acknowledgement.
//
// A segment sent to a hardware address an ARP packet named and no other port of the wire sends from is taken by
// nobody: lost (SimWire.hpp, Fate::misaddressed). A station sends there once it learned its neighbour's address from
// an ARP answer with a bit flipped - ARP carries no checksum (RFC 826), and the wire's damage passes the frame check
// sequence: fuzz_sim's rule_syn_to_a_flipped_arp_address, a SYN the audit had called a timeout with nothing lost. To
// an address nothing on the wire named, the station wrote a wrong one itself: that explains nothing.
//
// And ProbeCrossings (RtoAudit.hpp), which bounds the segments without data a station refuses on a quiet wire: an
// acknowledgement alone at the zero-window probe octet the peer sent just before counts, and nothing else does.
//
// The frames are built here from the header layouts (RFC 791 section 3.1, RFC 9293 section 3.1, RFC 7323 section
// 2.2); RtoAudit reads them with FlowCheck::read, which takes no checksum.
//
// Last, the stack itself in front of the audit, frame by frame and without a seed: that it refuses the shapes above
// and its timer runs out for them, and that a SACK recovery's repair of the hole at SND.UNA restarts its timer
// (Tcp::retransmitNextHole) - left running, it ran out a millisecond after the repair, a timeout the audit calls
// unexplained.

#include "MemoryFrames.hpp"
#include "RtoAudit.hpp"
#include "TcpLossBoard.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <optional>
#include <span>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace {

using namespace std::chrono_literals;

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::size_t   stationPort = 0;   // of the wire
constexpr std::size_t   peerPort    = 1;
constexpr std::uint16_t stationTcp  = 49200;
constexpr std::uint16_t peerTcp     = 80;
constexpr std::uint32_t stationIss  = 1000;
constexpr std::uint32_t rcvWup      = 5001;   // what the station's segment acknowledges

constexpr std::uint32_t window    = 4096;   // the station's, in the header
constexpr std::uint32_t rightEdge = rcvWup + window;

constexpr std::uint8_t finFlag = 0x01;
constexpr std::uint8_t synFlag = 0x02;
constexpr std::uint8_t rstFlag = 0x04;
constexpr std::uint8_t ackFlag = 0x10;

// A TCP segment between the two: `fromStation` from 192.0.2.1:49200 to 192.0.2.2:80, else the other way.
struct Segment {
    bool                        fromStation{false};
    std::uint8_t                flags{ackFlag};
    std::uint32_t               seq{};
    std::uint32_t               ack{};
    std::size_t                 length{0};   // of the data
    std::uint16_t               window{static_cast<std::uint16_t>(::window)};
    std::optional<std::uint8_t> scale{};   // a window scale option (RFC 7323 section 2.2)
};

// It as an Ethernet frame of IPv4 and TCP.
[[nodiscard]] std::vector<std::byte> frame(Segment const& segment) {
    auto const [fromStation, flags, seq, ack, length, windowField, scale] = segment;
    std::size_t const      header                                         = scale ? 24 : 20;
    std::vector<std::byte> out(14 + 20 + header + length);
    auto const             put = [&](std::size_t at, std::uint32_t value, std::size_t octets) {
        for(std::size_t i = 0; i < octets; ++i) {
            out[at + i] = static_cast<std::byte>((value >> (8 * (octets - 1 - i))) & 0xffU);
        }
    };
    put(12, 0x0800, 2);
    put(14, 0x45, 1);   // version 4, five words of header
    put(14 + 2, static_cast<std::uint32_t>(20 + header + length), 2);
    put(14 + 8, 64, 1);
    put(14 + 9, 6, 1);   // TCP
    put(14 + 12, fromStation ? 0xc0000201U : 0xc0000202U, 4);
    put(14 + 16, fromStation ? 0xc0000202U : 0xc0000201U, 4);
    put(14 + 10, Kvasir::Net::ipChecksum(std::span{out}.subspan(14, 20)), 2);
    put(34, fromStation ? stationTcp : peerTcp, 2);
    put(34 + 2, fromStation ? peerTcp : stationTcp, 2);
    put(34 + 4, seq, 4);
    put(34 + 8, ack, 4);
    put(34 + 12, static_cast<std::uint32_t>(header / 4) << 4U, 1);
    put(34 + 13, flags, 1);
    put(34 + 14, windowField, 2);
    if(scale) {
        put(34 + 20, 1, 1);   // NOP, then kind 3, length 3, shift.cnt
        put(34 + 21, 3, 1);
        put(34 + 22, 3, 1);
        put(34 + 23, *scale, 1);
    }
    Kvasir::Net::Ipv4Address const station{"192.0.2.1"};
    Kvasir::Net::Ipv4Address const peer{"192.0.2.2"};
    put(34 + 16,
        Kvasir::Net::l4Checksum(fromStation ? station : peer,
                                fromStation ? peer : station,
                                6,
                                std::span{out}.subspan(34)),
        2);
    return out;
}

using TimePoint = std::chrono::time_point<std::chrono::steady_clock, std::chrono::microseconds>;

// The wire, as far as RtoAudit reads it: its ledger (NetSim::Wire::ledger), empty unless told otherwise - nothing lost.
struct QuietWire {
    using time_point = TimePoint;

    enum class Fate : std::uint8_t { duplicated, reordered, lost };

    struct Entry {
        TimePoint                                    at{};
        std::size_t                                  port{};
        Fate                                         fate{};
        std::optional<WireCheck::FlowCheck::Segment> segment{};
    };

    std::vector<Entry> entries{};

    [[nodiscard]] std::span<Entry const> ledger() const { return entries; }
};

// The clock of a real wire (NetSim::Wire): its time points only.
struct WireClock {
    using time_point = TimePoint;
};

struct Number {
    std::uint32_t number{};

    [[nodiscard]] std::uint32_t value() const { return number; }
};

// A station of one connection, as far as RtoAudit reads it.
struct Station {
    struct Traits {
        static constexpr std::chrono::milliseconds tcpOutOfWindowAckInterval{500};
    };

    struct Answered {
        std::optional<TimePoint> last{};

        [[nodiscard]] bool set() const { return last.has_value(); }

        [[nodiscard]] TimePoint at() const { return last.value_or(TimePoint{}); }
    };

    struct Connection {
        Kvasir::Net::TcpState state{Kvasir::Net::TcpState::established};
        Number                iss{stationIss};
        std::uint8_t          retries{0};
        std::uint16_t         localPort{stationTcp};
        std::uint16_t         remotePort{peerTcp};
        int                   remoteIp{};
        Number                sndUna{stationIss + 1};
        Number                rcvWup{};   // ProbeCrossings reads it
        Answered              outOfWindowAckAt{};
    };

    struct HalfOpen {
        bool          active{false};
        Number        iss{};
        std::uint8_t  retries{0};
        std::uint16_t localPort{};
        std::uint16_t remotePort{};
        int           remoteIp{};
        Answered      answeredAt{};
    };

    struct {
        struct {
            std::uint64_t tcpSpuriousTimeouts{}, tcpConnectionsRefused{}, tcpSynsBacklogFull{},
              tcpSynAckDropped{}, tcpOutOfOrderDropped{}, tcpOutOfOrderEvicted{}, tcpRxNoChunk{},
              tcpRxShortAccept{}, neighborParkedDropped{}, tcpRetransmitsStillParked{},
              neighborResolutionFailed{}, tcpPawsDropped{}, tcpRxOutOfWindow{},
              tcpRxEmptyOutOfWindow{}, tcpRxHeldBack{}, tcpBadAckDropped{},
              tcpChallengeAcksSkipped{};
        } stats;
    } host;

    struct {
        std::array<Connection, 1> conns{};

        struct {
            std::array<HalfOpen, 1> entries{};
        } backlog;
    } tcp;

    struct {
        bool parked{false};

        [[nodiscard]] bool waitsForNeighbour(int) const { return parked; }
    } l3;
};

// The station sends 100 octets from SND.UNA with its acknowledgement at RCV.WUP; `peer` arrives, acknowledging them
// all; the timer runs out at 300 ms with nothing lost on the wire. Whether the audit calls that timeout unexplained.
// `left`: what the peer had put on the wire, in that order, before `peer` arrived.
[[nodiscard]] bool unexplained(std::vector<std::byte> const& peer,
                               std::vector<Segment> const&   left = {}) {
    NetSim::RtoAudit audit{stationPort};
    Station          station;
    QuietWire const  wire;
    audit.passBeside(station, 0, wire, TimePoint{0ms});
    audit.offered(stationPort,
                  frame({.fromStation = true, .seq = stationIss + 1, .ack = rcvWup, .length = 100}),
                  TimePoint{10ms});
    for(auto const& one : left) { audit.offered(peerPort, frame(one), TimePoint{12ms}); }
    audit.delivered(peerPort, peer, TimePoint{20ms});
    station.tcp.conns[0].retries = 1;
    audit.passBeside(station, 0, wire, TimePoint{300ms});
    if(audit.timeouts() != 1) {
        check(false, "the audit counts the one timeout");
        return false;
    }
    return audit.finding().has_value();
}

// As unexplained, and the timer runs out once more at 900 ms, nothing on the wire since the first timeout: whether
// the audit calls the second timeout unexplained (what it waited for since its last timeout is all that counts).
[[nodiscard]] bool unexplainedLater(std::vector<std::byte> const& peer) {
    NetSim::RtoAudit audit{stationPort};
    Station          station;
    QuietWire const  wire;
    audit.passBeside(station, 0, wire, TimePoint{0ms});
    audit.offered(stationPort,
                  frame({.fromStation = true, .seq = stationIss + 1, .ack = rcvWup, .length = 100}),
                  TimePoint{10ms});
    audit.delivered(peerPort, peer, TimePoint{20ms});
    station.tcp.conns[0].retries = 1;
    audit.passBeside(station, 0, wire, TimePoint{300ms});
    bool const first             = audit.finding().has_value();
    station.tcp.conns[0].retries = 2;
    audit.passBeside(station, 0, wire, TimePoint{900ms});
    if(first || audit.timeouts() != 2) {
        check(false, "the audit counts both timeouts and explains the first");
        return false;
    }
    return audit.finding().has_value();
}

void refusedAsOld() {
    std::printf("an acknowledgement in a segment refused as old (behind RCV.WUP %u)\n",
                static_cast<unsigned>(rcvWup));
    std::uint32_t const acked = stationIss + 1 + 100;
    check(unexplained(frame({.seq = rcvWup, .ack = acked})),
          "control: acceptable, at RCV.WUP - the station read it, and the timeout is a finding");
    check(!unexplained(frame({.seq = rcvWup - 1, .ack = acked})),
          "an acknowledgement alone at RCV.WUP - 1, behind a probe octet taken: explains it");
    check(!unexplained(frame({.seq = rcvWup - 200, .ack = acked, .length = 100})),
          "a repeat of 100 octets the first copy overtook: explains it");
    check(!unexplained(frame({.flags = ackFlag | finFlag, .seq = rcvWup - 2, .ack = acked})),
          "a repeated FIN alone, ending before RCV.WUP: explains it");
    check(unexplained(frame({.seq = rcvWup - 2, .ack = acked})),
          "an acknowledgement alone at RCV.WUP - 2, numbered behind what the peer sent: explains "
          "nothing");
    check(unexplained(frame({.seq = rcvWup - 1000, .ack = acked})),
          "nor one a thousand octets back");
    check(unexplained(frame({.seq = rcvWup - 200, .ack = stationIss + 1, .length = 100})),
          "a repeat that acknowledges nothing past SND.UNA explains nothing");
    check(!unexplained(frame({.seq = rcvWup - 101, .ack = acked, .length = 100})),
          "a repeat that ends an octet before RCV.WUP: explains it");
    check(unexplained(frame({.seq = rcvWup - 100, .ack = acked, .length = 100})),
          "one that ends at RCV.WUP is acceptable (Linux's tcp_sequence; Tcp::acceptability): "
          "explains nothing");
    check(unexplainedLater(frame({.seq = rcvWup - 1, .ack = acked})),
          "a refused acknowledgement explains the timeout after it, not the next one");
}

// An acknowledgement alone that the peer's own later data overtook: numbered at the end of all the peer had sent as it
// left, behind RCV.WUP as it arrives (test_sim_options_recovery, forward RTO, everything: IPv4 seed 2703, IPv6 seed
// 1315 - the report F-RTO's step 3 waited for, and the data carries no SACK block).
void overtakenByLaterData() {
    std::printf("an acknowledgement alone overtaken by the peer's later data\n");
    std::uint32_t const acked = stationIss + 1 + 100;
    Segment const       earlier{.seq = rcvWup - 300, .ack = stationIss + 1, .length = 100};
    Segment const       alone{.seq = rcvWup - 200, .ack = acked};
    Segment const       later{.seq = rcvWup - 200, .ack = stationIss + 1, .length = 200};
    check(!unexplained(frame(alone), {earlier, alone, later}),
          "left between the data before it and the data after it: explains it");
    check(unexplained(frame(alone), {earlier, later, alone}),
          "left behind the data after it, numbered behind what the peer had sent: a sender's bug, "
          "explains nothing");
    check(unexplained(frame(alone),
                      {
                        earlier,
                        {.seq = alone.seq, .ack = stationIss + 1},
                        later,
                        alone
    }),
          "nor does it for another one of its number that left in time");
    check(unexplained(frame({
                        .seq = alone.seq,
                        .ack = stationIss + 1
    }),
                      {earlier, {.seq = alone.seq, .ack = stationIss + 1}, later}),
          "one that acknowledges nothing past SND.UNA explains nothing");
    check(!unexplained(frame(alone),
                       {
                         {     .seq = rcvWup + 50000,            .ack = 1,         .length = 100},
                         {.flags = synFlag | ackFlag, .seq = rcvWup - 201, .ack = stationIss + 1},
                         alone,
                         later
    }),
          "a new handshake on the ports: how far an earlier connection had sent is forgotten");
}

// The station sends 100 octets from SND.UNA with its acknowledgement at RCV.WUP and `stationWindow` in the header
// (`before`, ahead of it: its handshake, `after`: more segments of its own); `peer` arrives at 20 ms and the passes at
// `passes` follow, the station counting a segment outside its window in the last pass at `refusedAt` (none: it took
// them all); the timer runs out at 300 ms with nothing lost on the wire. Whether the audit calls that timeout
// unexplained.
[[nodiscard]] bool unexplainedBeyond(std::vector<std::byte> const&                 peer,
                                     std::optional<std::chrono::milliseconds>      refusedAt,
                                     std::vector<Segment> const&                   before = {},
                                     std::vector<Segment> const&                   after  = {},
                                     std::vector<std::chrono::milliseconds> const& passes = {21ms,
                                                                                             21ms,
                                                                                             22ms},
                                     std::uint16_t stationWindow = window) {
    NetSim::RtoAudit audit{stationPort};
    Station          station;
    QuietWire const  wire;
    audit.passBeside(station, 0, wire, TimePoint{0ms});
    for(auto const& one : before) {
        if(one.fromStation) {
            audit.offered(stationPort, frame(one), TimePoint{1ms});
        } else {
            audit.delivered(peerPort, frame(one), TimePoint{1ms});
        }
    }
    audit.offered(stationPort,
                  frame({.fromStation = true,
                         .seq         = stationIss + 1,
                         .ack         = rcvWup,
                         .length      = 100,
                         .window      = stationWindow}),
                  TimePoint{10ms});
    for(auto const& one : after) { audit.offered(stationPort, frame(one), TimePoint{11ms}); }
    audit.delivered(peerPort, peer, TimePoint{20ms});
    // Counted once, in the last of the passes at `refusedAt`.
    std::size_t refusedIn = passes.size();
    for(std::size_t pass = 0; pass != passes.size(); ++pass) {
        if(passes[pass] == refusedAt) { refusedIn = pass; }
    }
    for(std::size_t pass = 0; pass != passes.size(); ++pass) {
        if(pass == refusedIn) { ++station.host.stats.tcpRxEmptyOutOfWindow; }
        audit.passBeside(station, 0, wire, TimePoint{passes[pass]});
    }
    station.tcp.conns[0].retries = 1;
    audit.passBeside(station, 0, wire, TimePoint{300ms});
    if(audit.timeouts() != 1) {
        check(false, "the audit counts the one timeout");
        return false;
    }
    return audit.finding().has_value();
}

using Stats = decltype(Station{}.host.stats);

// The station sends 100 octets from SND.UNA at 10 ms, its peer acknowledges them all at 20 ms in a segment the station
// reads; its counter `stall` moves at `movedAt`, or its peer's, and the timer runs out at 300 ms with nothing lost on
// the wire. Whether the audit calls that timeout unexplained.
[[nodiscard]] bool unexplainedBeside(std::uint64_t Stats::*    stall,
                                     std::chrono::milliseconds movedAt,
                                     bool                      atThePeer) {
    NetSim::RtoAudit audit{stationPort};
    Station          station;
    Station          peer;
    QuietWire const  wire;
    audit.pass(station, peer, wire, TimePoint{0ms});
    auto const move = [&](std::chrono::milliseconds at) {
        if(at == movedAt) { ++((atThePeer ? peer : station).host.stats.*stall); }
        audit.pass(station, peer, wire, TimePoint{at});
    };
    move(5ms);
    audit.offered(stationPort,
                  frame({.fromStation = true, .seq = stationIss + 1, .ack = rcvWup, .length = 100}),
                  TimePoint{10ms});
    audit.delivered(peerPort, frame({.seq = rcvWup, .ack = stationIss + 1 + 100}), TimePoint{20ms});
    move(21ms);
    station.tcp.conns[0].retries = 1;
    audit.pass(station, peer, wire, TimePoint{300ms});
    if(audit.timeouts() != 1) {
        check(false, "the audit counts the one timeout");
        return false;
    }
    return audit.finding().has_value();
}

// What a station drops, holds back or cannot take is in its counters and not on the wire (RtoAudit::stallsOf): each
// that moved at either end since the octets left explains the timeout; before, it explains nothing. Asked of every
// counter, as no seed of the simulation reaches each: a receiver that held its acknowledgement back (tcpRxHeldBack)
// was the last cause of a timeout in one seed of a few hundred, a different one after each change to the arena.
// A peer that held a challenge ACK back at `skipped`, its connection counting the limit from `limited`, a handshake of
// it from `handshake`, an acknowledgement alone of the connection on the wire at `answered`: whether that is a finding
// 60 ms later, no timer having run out. With `parked` a frame waits for its next hop's address before `skipped`, and
// with `renewed` the limit counts from there on after it.
struct HeldBack {
    using Time = std::chrono::milliseconds;

    std::optional<Time> limited{2};
    std::optional<Time> answered{2};
    std::optional<Time> handshake{};
    Time                skipped{100};
    bool                parked{false};
    std::optional<Time> renewed{};
};

[[nodiscard]] bool silentPeer(HeldBack const& how) {
    NetSim::RtoAudit audit{stationPort};
    Station          station;
    Station          peer;
    QuietWire const  wire;
    TimePoint const  skipped{how.skipped};
    auto const       answer = [&](bool late) {
        if(how.answered && (*how.answered > how.skipped) == late) {
            audit.offered(peerPort,
                          frame({.seq = 70000, .ack = stationIss}),
                          TimePoint{*how.answered});
        }
    };
    auto& connection      = peer.tcp.conns[0];
    connection.localPort  = peerTcp;
    connection.remotePort = stationTcp;
    if(how.limited) { connection.outOfWindowAckAt.last = TimePoint{*how.limited}; }
    if(how.handshake) { peer.tcp.backlog.entries[0].answeredAt.last = TimePoint{*how.handshake}; }
    answer(false);
    peer.l3.parked = how.parked;
    audit.pass(station, peer, wire, skipped - 1ms);
    peer.l3.parked = false;
    if(how.renewed) { connection.outOfWindowAckAt.last = TimePoint{*how.renewed}; }
    ++peer.host.stats.tcpChallengeAcksSkipped;
    audit.pass(station, peer, wire, skipped);
    answer(true);
    audit.pass(station, peer, wire, skipped + 60ms);
    return audit.finding().has_value();
}

void heldBackBehindAnAnswer() {
    std::printf("a limit that holds back only behind an answer it gave (RFC 5961 section 7)\n");
    check(!silentPeer({}), "held back 98 ms after an answer: right");
    check(silentPeer({.limited = std::nullopt, .answered = std::nullopt}),
          "held back with none given: a finding");
    check(!silentPeer({.limited = std::nullopt, .answered = std::nullopt, .handshake = 2ms}),
          "held back after a handshake's answer: right");
    check(silentPeer({.skipped = 503ms}), "held back 501 ms after the last answer: a finding");
    check(!silentPeer({.skipped = 502ms}), "held back up to 500 ms after it: right");
    check(silentPeer({.limited = 90ms}), "the limit renewed with no answer on the wire: a finding");
    check(!silentPeer({.limited = 90ms, .answered = 110ms}),
          "its answer on the wire 20 ms later, a pass in between: right");
    check(!silentPeer({.limited = 90ms, .parked = true}),
          "the limit renewed by an answer that waits for the next hop's address: right");
    check(silentPeer({.limited = 90ms, .parked = true, .renewed = 100ms}),
          "renewed again, and nothing waits for an address then: a finding");
}

void stalledAtAnEnd() {
    std::printf("a counter of a stall that moved at either end\n");
    constexpr std::array<std::pair<char const*, std::uint64_t Stats::*>, 12> stalls{
      {{"tcpConnectionsRefused", &Stats::tcpConnectionsRefused},
       {"tcpSynsBacklogFull", &Stats::tcpSynsBacklogFull},
       {"tcpSynAckDropped", &Stats::tcpSynAckDropped},
       {"tcpOutOfOrderDropped", &Stats::tcpOutOfOrderDropped},
       {"tcpOutOfOrderEvicted", &Stats::tcpOutOfOrderEvicted},
       {"tcpRxNoChunk", &Stats::tcpRxNoChunk},
       {"tcpRxShortAccept", &Stats::tcpRxShortAccept},
       {"neighborParkedDropped", &Stats::neighborParkedDropped},
       {"tcpRetransmitsStillParked", &Stats::tcpRetransmitsStillParked},
       {"neighborResolutionFailed", &Stats::neighborResolutionFailed},
       {"tcpPawsDropped", &Stats::tcpPawsDropped},
       {"tcpRxHeldBack", &Stats::tcpRxHeldBack}}
    };
    for(auto const& [name, stall] : stalls) {
        for(bool const atThePeer : {false, true}) {
            std::string const what = std::string{name} + (atThePeer ? " at the peer" : "");
            check(!unexplainedBeside(stall, 21ms, atThePeer),
                  what + ", moved since the octets left: explains it");
            check(unexplainedBeside(stall, 5ms, atThePeer),
                  what + ", moved before they left: explains nothing");
        }
    }
    check(unexplainedBeside(&Stats::tcpRxOutOfWindow, 21ms, false),
          "control: another counter (tcpRxOutOfWindow) explains nothing");
}

using HardwareAddress = std::array<std::uint8_t, 6>;

constexpr HardwareAddress stationMac{0x02, 0, 0, 0, 0, 0x0a};
constexpr HardwareAddress peerMac{0x02, 0, 0, 0, 0, 0x0b};

// A frame from `from` to `to`.
[[nodiscard]] std::vector<std::byte> addressed(std::vector<std::byte> frame,
                                               HardwareAddress const& from,
                                               HardwareAddress const& to) {
    for(std::size_t i = 0; i < 6; ++i) {
        frame[i]     = std::byte{to[i]};
        frame[6 + i] = std::byte{from[i]};
    }
    return frame;
}

// An ARP reply from peerMac whose sender hardware address is `named` (RFC 826 over Ethernet and IPv4: hardware type
// 1, protocol 0x0800, lengths 6 and 4, operation 2).
[[nodiscard]] std::vector<std::byte> arpReply(HardwareAddress const& named) {
    std::vector<std::byte> frame(14 + 28);
    auto const             put = [&](std::size_t at, std::initializer_list<std::uint8_t> octets) {
        for(auto const octet : octets) { frame[at++] = std::byte{octet}; }
    };
    put(0,
        {stationMac[0], stationMac[1], stationMac[2], stationMac[3], stationMac[4], stationMac[5]});
    put(6, {peerMac[0], peerMac[1], peerMac[2], peerMac[3], peerMac[4], peerMac[5]});
    put(12, {0x08, 0x06, 0x00, 0x01, 0x08, 0x00, 0x06, 0x04, 0x00, 0x02});
    put(22, {named[0], named[1], named[2], named[3], named[4], named[5]});
    return frame;
}

// Through a real wire of two ports: the peer's first frame, from peerMac to every station, and an ARP reply of its
// that names `named`; then the station's 100 octets from SND.UNA, to `to`; the timer runs out at 300 ms with nothing
// lost, damaged, doubled or held back. Whether the audit calls that timeout unexplained.
[[nodiscard]] bool unexplainedTo(HardwareAddress const& to,
                                 HardwareAddress const& named = peerMac) {
    NetSim::Wire<WireClock, NetSim::MemoryIo> wire{std::uint64_t{1}};
    auto const                                station = wire.addPort();
    auto const                                peer    = wire.addPort();
    NetSim::RtoAudit                          audit{station};
    wire.onOffered([&](std::size_t port, std::span<std::byte const> sent, TimePoint at) {
        audit.offered(port, sent, at);
    });
    Station stack;
    audit.passBeside(stack, 0, wire, TimePoint{0ms});
    constexpr HardwareAddress everyone{0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    auto const hello = addressed(frame({.seq = rcvWup, .ack = stationIss + 1}), peerMac, everyone);
    (void)NetSim::MemoryIo::write(wire.stationEnd(peer), hello);
    (void)NetSim::MemoryIo::write(wire.stationEnd(peer), arpReply(named));
    wire.pass(TimePoint{1ms});
    auto const data
      = addressed(frame({.fromStation = true, .seq = stationIss + 1, .ack = rcvWup, .length = 100}),
                  stationMac,
                  to);
    (void)NetSim::MemoryIo::write(wire.stationEnd(station), data);
    wire.pass(TimePoint{10ms});
    wire.pass(TimePoint{20ms});
    stack.tcp.conns[0].retries = 1;
    audit.passBeside(stack, 0, wire, TimePoint{300ms});
    if(audit.timeouts() != 1) {
        check(false, "the audit counts the one timeout");
        return false;
    }
    return audit.finding().has_value();
}

void sentToNobody() {
    std::printf("a segment to a hardware address no port sends from\n");
    check(unexplainedTo(peerMac),
          "control: to the peer's address, the source of a frame it sent - taken, the timeout a "
          "finding");
    HardwareAddress flipped = peerMac;
    flipped[1] ^= 0x10U;   // the bit fuzz_sim's ARP answer had flipped
    check(
      !unexplainedTo(flipped, flipped),
      "to the peer's address with a bit flipped, named by a damaged ARP answer: taken by nobody, "
      "explains it");
    check(
      unexplainedTo(flipped),
      "to the same address, which no ARP packet named: the station's own wrong address - explains "
      "nothing");
    check(
      !unexplainedTo(stationMac, stationMac),
      "to the station's own address, named by a damaged ARP answer: no other port's, explains it");
    check(unexplainedTo(stationMac),
          "to the station's own address, which no ARP packet named - explains nothing");
    constexpr HardwareAddress group{0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb};
    check(
      unexplainedTo(group, group),
      "to a group address, even one an ARP packet named: handed to every port, a member may take "
      "it - explains nothing");
}

void refusedPastTheRightEdge() {
    std::printf("an acknowledgement in a segment refused past the right edge (RCV.WUP %u + %u)\n",
                static_cast<unsigned>(rcvWup),
                static_cast<unsigned>(window));
    std::uint32_t const acked = stationIss + 1 + 100;
    check(
      unexplainedBeyond(frame({.seq = rightEdge, .ack = acked}), 21ms),
      "control: an acknowledgement alone at the right edge is acceptable - the station read it");
    check(!unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = acked}), 21ms),
          "one past the right edge, refused: explains it");
    check(!unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = acked, .length = 100}), 21ms),
          "100 octets past the right edge, refused: explains it");
    check(!unexplainedBeyond(frame({.seq = rightEdge, .ack = acked, .length = 100}), 21ms),
          "100 octets from the right edge on, none inside the window, refused: explains it");
    check(
      !unexplainedBeyond(frame({.flags = ackFlag | finFlag, .seq = rightEdge, .ack = acked}), 21ms),
      "a FIN at the right edge, refused: explains it");
    check(
      unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = acked}), std::nullopt),
      "one past the edge on the wire that the station took (its window larger): explains nothing");
    check(
      !unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = acked}), 21ms, {}, {}, {21ms, 21ms}),
      "counted in the second pass of the step that handed it over: explains it");
    check(
      !unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = acked}), 21ms, {}, {}, {21ms, 22ms}),
      "counted in the first pass of the step that handed it over: explains it");
    check(unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = acked}), 22ms),
          "counted only in the step after: another segment's, explains nothing");
    check(unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = stationIss + 1}), 21ms),
          "refused past the edge, acknowledging nothing past SND.UNA: explains nothing");
    // The station drew its edge back (FlowCheck's shrunkWindow): a segment between the two edges explains nothing.
    std::vector<Segment> const shrunk{
      {.fromStation = true, .seq = stationIss + 101, .ack = rcvWup, .window = 1000}
    };
    check(unexplainedBeyond(frame({.seq = rcvWup + 2000, .ack = acked}), 21ms, {}, shrunk),
          "past an edge the station drew back, inside the farthest it offered: explains nothing");
    check(!unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = acked}), 21ms, {}, shrunk),
          "past the farthest edge it offered: explains it");
    // Window scale, as both SYNs offered it (RFC 7323 section 2.3): the station's 1024 is 4096.
    std::vector<Segment> const scaled{
      {.fromStation = true, .flags = synFlag, .seq = stationIss, .ack = 0, .scale = 2},
      {.flags = synFlag | ackFlag, .seq = rcvWup - 1, .ack = stationIss + 1, .scale = 0}
    };
    std::uint16_t const                          quarter = window / 4;
    std::vector<std::chrono::milliseconds> const steps{21ms, 21ms, 22ms};
    check(
      unexplainedBeyond(frame({.seq = rightEdge, .ack = acked}), 21ms, scaled, {}, steps, quarter),
      "scaled by both SYNs: at the edge (1024 << 2) is acceptable");
    check(!unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = acked}),
                             21ms,
                             scaled,
                             {},
                             steps,
                             quarter),
          "scaled by both SYNs: one past the edge (1024 << 2) explains it");
    std::vector<Segment> const passive{
      {.flags = synFlag, .seq = rcvWup - 1, .ack = 0, .scale = 0},
      {.fromStation = true,
       .flags       = synFlag | ackFlag,
       .seq         = stationIss,
       .ack         = rcvWup,
       .scale       = 2}
    };
    check(!unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = acked}),
                             21ms,
                             passive,
                             {},
                             steps,
                             quarter),
          "the station's SYN-ACK: its window (4096) not scaled, one past it explains it");
    std::vector<Segment> again = scaled;
    again.insert(again.begin(),
                 {.fromStation = true, .seq = stationIss - 50000, .ack = rcvWup, .window = 60000});
    check(!unexplainedBeyond(frame({.seq = rightEdge + 1, .ack = acked}),
                             21ms,
                             again,
                             {},
                             steps,
                             quarter),
          "a new handshake on the ports: the edge an earlier connection was offered is forgotten");
    std::vector<Segment> onlyOurs = scaled;
    onlyOurs[1].scale.reset();
    check(unexplainedBeyond(frame({.seq = rcvWup + quarter, .ack = acked}),
                            21ms,
                            onlyOurs,
                            {},
                            steps,
                            quarter),
          "the peer's SYN offered no scale: at the edge (1024) is acceptable");
    check(!unexplainedBeyond(frame({.seq = rcvWup + quarter + 1, .ack = acked}),
                             21ms,
                             onlyOurs,
                             {},
                             steps,
                             quarter),
          "the peer's SYN offered no scale: one past it (1024) explains it");
}

// The station's 100 octets from SND.UNA, sent at 10 ms, reach its peer at 20 ms behind the 100 after them, whose
// acknowledgement - 5000 octets further on, a window (4096) and more - the peer read; and it counts one it discarded
// for its acknowledgement in the step at `countedAt`. The timer runs out at 300 ms with nothing lost on the wire.
// Whether the audit calls that timeout unexplained.
struct Discarded {
    std::optional<std::chrono::milliseconds> countedAt{21ms};
    std::uint32_t                            behind{5000};
    bool theOther{false};   // the peer had to discard the 100 after them instead
    bool again{false};      // sent again at 30 ms, and taken
};

[[nodiscard]] bool unexplainedDiscard(Discarded const& how) {
    auto const& [countedAt, behind, theOther, again] = how;
    NetSim::RtoAudit audit{stationPort};
    Station          station;
    Station          peer;
    QuietWire const  wire;
    auto const       pass = [&](std::chrono::milliseconds at) {
        if(at == countedAt) { ++peer.host.stats.tcpBadAckDropped; }
        audit.pass(station, peer, wire, TimePoint{at});
    };
    auto const first  = frame({.fromStation = true,
                               .seq         = stationIss + 1,
                               .ack         = theOther ? rcvWup + behind : rcvWup,
                               .length      = 100});
    auto const second = frame({.fromStation = true,
                               .seq         = stationIss + 101,
                               .ack         = theOther ? rcvWup : rcvWup + behind,
                               .length      = 100});
    pass(5ms);
    audit.offered(stationPort, first, TimePoint{10ms});
    audit.offered(stationPort, second, TimePoint{10ms});
    audit.delivered(stationPort, theOther ? first : second, TimePoint{20ms});
    audit.delivered(stationPort, theOther ? second : first, TimePoint{20ms});
    pass(21ms);
    if(again) {
        auto const repeat = frame(
          {.fromStation = true, .seq = stationIss + 1, .ack = rcvWup + behind, .length = 100});
        audit.offered(stationPort, repeat, TimePoint{30ms});
        audit.delivered(stationPort, repeat, TimePoint{40ms});
    }
    pass(41ms);
    station.tcp.conns[0].retries = 1;
    pass(300ms);
    if(audit.timeouts() != 1) {
        check(false, "the audit counts the one timeout");
        return false;
    }
    return audit.finding().has_value();
}

void discardedForTheirAcknowledgement() {
    std::printf("octets the peer discarded for their acknowledgement (RFC 5961 section 5.2)\n");
    check(!unexplainedDiscard({}),
          "more than a window behind what the peer had read, discarded: explains it");
    check(unexplainedDiscard({.countedAt = std::nullopt}),
          "the peer counted none: it took them, explains nothing");
    check(unexplainedDiscard({.countedAt = 5ms}), "counted before they arrived: explains nothing");
    check(unexplainedDiscard({.countedAt = 41ms}),
          "counted only in a step after: another's, explains nothing");
    check(unexplainedDiscard({.behind = window}),
          "one window behind, not more: acceptable, explains nothing");
    check(unexplainedDiscard({.theOther = true}),
          "the 100 octets after them discarded: explains nothing");
    check(unexplainedDiscard({.again = true}), "sent again and taken: explains nothing");
}

// The station's SYN at 10 ms meets the connection before it on the ports, which the peer holds in LAST-ACK: it answers
// with its own numbers at 20 ms, the station resets that connection and sends the SYN again.
struct OldConnection {
    enum class Loss : std::uint8_t {
        none,
        lastAck,
        anotherAck,
        reset,
        overtaken,
        anotherOvertaken
    };

    Loss lost{
      Loss::
        lastAck};   // before the SYN - the reset: in answer at 21 ms; overtaken: arrived behind the SYN
    bool answered{true};   // the peer's answer arrived
    bool later{false};     // the finding of the second timeout, at 900 ms
    bool twice{
      false};   // another copy of what was lost or late arrived before the SYN it should have come before
    // The station's reset in answer to that: its number behind the ISS, nothing where none leaves.
    std::optional<std::uint32_t> reset{500};
};

[[nodiscard]] bool unexplainedSyn(OldConnection const& how) {
    using Loss                                        = OldConnection::Loss;
    auto const& [lost, answered, later, twice, reset] = how;
    constexpr std::uint32_t oldSeq                    = 70000;   // the peer's next, its FIN taken
    constexpr std::uint32_t oldAck = stationIss - 500;   // what it acknowledged of the station's
    NetSim::RtoAudit        audit{stationPort};
    Station                 station;
    QuietWire               wire;
    auto const              lose = [&](Segment const& segment, std::chrono::milliseconds at) {
        wire.entries.push_back({.at      = TimePoint{at},
                                .port    = stationPort,
                                .fate    = QuietWire::Fate::lost,
                                .segment = WireCheck::FlowCheck::read(frame(segment))});
    };
    if(lost == Loss::lastAck || lost == Loss::anotherAck) {
        lose(
          {.fromStation = true, .seq = oldAck, .ack = lost == Loss::lastAck ? oldSeq : oldSeq - 1},
          1ms);
    }
    auto& connection  = station.tcp.conns[0];
    connection.state  = Kvasir::Net::TcpState::synSent;
    connection.sndUna = {stationIss};
    auto const opening
      = frame({.fromStation = true, .flags = synFlag, .seq = stationIss, .ack = 0});
    auto const answer = frame({.seq = oldSeq, .ack = oldAck});
    audit.passBeside(station, 0, wire, TimePoint{5ms});
    audit.delivered(stationPort,
                    frame({.fromStation = true, .seq = oldAck, .ack = oldSeq - 1}),
                    TimePoint{1ms});   // not the last one
    audit.offered(stationPort, opening, TimePoint{10ms});
    // The last acknowledgement arrives at 12 ms or 14 ms, the SYN at 13 ms.
    bool const behind = lost == Loss::overtaken || lost == Loss::anotherOvertaken;
    auto const last   = frame({.fromStation = true,
                               .seq         = oldAck,
                               .ack         = lost == Loss::anotherOvertaken ? oldSeq - 1 : oldSeq});
    if(lost == Loss::none || (twice && lost != Loss::reset)) {
        audit.delivered(stationPort, last, TimePoint{12ms});
    }
    audit.delivered(stationPort, opening, TimePoint{13ms});
    if(behind) { audit.delivered(stationPort, last, TimePoint{14ms}); }
    if(answered) { audit.delivered(peerPort, answer, TimePoint{20ms}); }
    if(answered && reset) {
        audit.offered(
          stationPort,
          frame({.fromStation = true, .flags = rstFlag, .seq = stationIss - *reset, .ack = 0}),
          TimePoint{21ms});
    }
    if(lost == Loss::reset) {
        Segment const lostReset{.fromStation = true, .flags = rstFlag, .seq = oldAck, .ack = 0};
        lose(lostReset, 21ms);
        if(twice) { audit.delivered(stationPort, frame(lostReset), TimePoint{24ms}); }
    }
    audit.passBeside(station, 0, wire, TimePoint{21ms});
    connection.retries = 1;
    audit.passBeside(station, 0, wire, TimePoint{210ms});
    if(!later) { return audit.finding().has_value(); }
    if(audit.finding()) {
        check(false, "the audit explains the first timeout");
        return false;
    }
    audit.offered(stationPort, opening, TimePoint{210ms});
    audit.delivered(stationPort, opening, TimePoint{213ms});
    audit.delivered(peerPort, answer, TimePoint{220ms});
    auto const again = frame({.fromStation = true, .flags = rstFlag, .seq = oldAck, .ack = 0});
    audit.offered(stationPort, again, TimePoint{221ms});
    audit.delivered(stationPort, again, TimePoint{227ms});
    connection.retries = 2;
    audit.passBeside(station, 0, wire, TimePoint{900ms});
    return audit.finding().has_value();
}

// The same met at each of `sendings` of the SYN, 3 ms later, by a peer whose limit holds the answer back: whether the
// timeout of the last of them is a finding.
struct SilencedSyn {
    OldConnection::Loss                    lost{OldConnection::Loss::overtaken};
    std::vector<std::chrono::milliseconds> sendings{10ms};
    bool                                   counted{true};   // the peer says so
    std::optional<TimePoint> limited{2ms};       // its last answer of the limited kind, it says
    std::optional<TimePoint> answered{2ms};      // and when one left it
    bool                     heardLast{false};   // the last one was answered
    bool forgotten{false};   // the connection before was gone for a pass before the SYN's was there
    bool twice{false};       // another copy of the last acknowledgement arrived before the SYN
};

[[nodiscard]] bool unexplainedSilence(SilencedSyn const& how) {
    using Loss = OldConnection::Loss;
    auto const& [lost, sendings, counted, limited, answered, heardLast, forgotten, twice] = how;
    constexpr std::uint32_t oldSeq                                                        = 70000;
    constexpr std::uint32_t oldAck = stationIss - 500;
    NetSim::RtoAudit        audit{stationPort};
    Station                 station;
    Station                 peer;
    QuietWire               wire;
    auto const              last = frame({.fromStation = true, .seq = oldAck, .ack = oldSeq});
    auto const              late = frame(
      {.fromStation = true, .seq = oldAck, .ack = lost == Loss::overtaken ? oldSeq : oldSeq - 1});
    auto const opening
      = frame({.fromStation = true, .flags = synFlag, .seq = stationIss, .ack = 0});
    audit.delivered(stationPort,
                    frame({.fromStation = true, .seq = oldAck, .ack = oldSeq - 1}),
                    TimePoint{1ms});   // not the last one
    audit.offered(stationPort, last, TimePoint{1ms});
    if(lost == Loss::lastAck) {
        wire.entries.push_back({.at      = TimePoint{1ms},
                                .port    = stationPort,
                                .fate    = QuietWire::Fate::lost,
                                .segment = WireCheck::FlowCheck::read(last)});
    }
    if(answered) { audit.offered(peerPort, frame({.seq = oldSeq, .ack = oldAck}), *answered); }
    if(twice) { audit.delivered(stationPort, last, TimePoint{2ms}); }
    auto& connection = station.tcp.conns[0];
    if(forgotten) {
        connection.state = Kvasir::Net::TcpState::closed;
        audit.pass(station, peer, wire, TimePoint{4ms});
    }
    connection.state        = Kvasir::Net::TcpState::synSent;
    connection.sndUna       = {stationIss};
    auto& before            = peer.tcp.conns[0];
    before.localPort        = peerTcp;
    before.remotePort       = stationTcp;
    before.outOfWindowAckAt = {limited};
    audit.pass(station, peer, wire, TimePoint{5ms});
    for(auto const at : sendings) {
        if(audit.finding()) {
            check(false, "the audit explains every timeout before the last");
            return false;
        }
        TimePoint const now{at};
        audit.offered(stationPort, opening, now);
        audit.delivered(stationPort, opening, now + 3ms);
        peer.tcp.backlog.entries[0].answeredAt
          = {now + 2ms};   // another's, no answer on these ports
        if(at == sendings.front() && lost != Loss::lastAck) {
            audit.delivered(stationPort, late, now + 4ms);
        }
        if(heardLast && at == sendings.back()) {
            audit.delivered(peerPort, frame({.seq = oldSeq, .ack = oldAck}), now + 10ms);
            audit.offered(stationPort,
                          frame({.fromStation = true, .flags = rstFlag, .seq = oldAck, .ack = 0}),
                          now + 11ms);
        } else if(counted) {
            ++peer.host.stats.tcpChallengeAcksSkipped;
        }
        audit.pass(station, peer, wire, now + 11ms);
        ++connection.retries;
        audit.pass(station, peer, wire, now + 190ms);
    }
    return audit.finding().has_value();
}

void silencedByTheConnectionBefore() {
    using Loss = OldConnection::Loss;
    std::printf("a SYN whose answer the limit held back (RFC 5961 section 7)\n");
    check(!unexplainedSilence({}), "the last acknowledgement arrived behind the SYN: explains it");
    check(!unexplainedSilence({.lost = Loss::lastAck}), "it was lost: explains it");
    check(unexplainedSilence({.counted = false}), "the peer held no answer back: explains nothing");
    check(unexplainedSilence({.lost = Loss::anotherOvertaken}),
          "an acknowledgement short of the peer's FIN arrived behind the SYN: explains nothing");
    check(!unexplainedSilence({
            .lost     = Loss::lastAck,
            .sendings = {10ms, 210ms}
    }),
          "a second answer held back within the limit: explains it");
    check(unexplainedSilence({
            .lost     = Loss::lastAck,
            .sendings = {10ms, 210ms, 610ms}
    }),
          "a third held back 611 ms after the last answer, the limit 500 ms: explains nothing");
    check(unexplainedSilence({.answered = std::nullopt}),
          "held back after an answer that never left the peer: explains nothing");
    check(!unexplainedSilence({.lost = Loss::lastAck, .forgotten = true}),
          "lost long before the SYN, its connection gone since: explains it");
    check(unexplainedSilence({.lost = Loss::lastAck, .twice = true}),
          "another copy of it arrived before the SYN: explains nothing");
    check(unexplainedSilence({.twice = true}),
          "one copy arrived before the SYN, one behind it: explains nothing");
    check(unexplainedSilence({.limited = std::nullopt}),
          "held back by a peer that had answered nothing before: explains nothing");
    check(unexplainedSilence({
            .sendings = {10ms, 210ms}
    }),
          "held back again after the last acknowledgement arrived: explains nothing");
    check(!unexplainedSilence({
            .lost      = Loss::lastAck,
            .sendings  = {10ms, 210ms},
            .heardLast = true
    }),
          "the second answered: explains it, the station resets the old connection only now");
}

// The station's SYN-ACK arrives at 11 ms, and the peer's answer at 12 ms, from which its limit of challenge ACKs
// counts, is lost. The SYN-ACK comes once more at `again`; the peer, established, owes that one a challenge ACK (RFC
// 9293 section 3.10.7.4, fourth) and holds it back (RFC 5961 section 7). The timer runs out a second later, nothing
// lost since: whether the audit calls that timeout unexplained.
struct RepeatedSynAck {
    std::chrono::milliseconds                again{16};
    std::optional<std::chrono::milliseconds> lostAt{12};   // an answer of the peer's
    bool acknowledges{true};                               // and it acknowledges the SYN-ACK
    bool counted{true};   // the peer held its answer to the second copy back
    bool third{false};    // one more copy after it, its answer not held back
    bool ofOctets{
      false};   // the station waits for 100 octets behind its SYN, sent before the second copy
};

[[nodiscard]] bool unexplainedSynAck(RepeatedSynAck const& how) {
    NetSim::RtoAudit audit{stationPort};
    Station          station;
    Station          peer;
    QuietWire        wire;
    auto const       synAck
      = frame({.fromStation = true, .flags = synFlag | ackFlag, .seq = stationIss, .ack = rcvWup});
    auto const answer
      = frame({.seq = rcvWup, .ack = how.acknowledges ? stationIss + 1 + 100 : stationIss});
    auto const copy = [&](TimePoint at) {
        audit.offered(stationPort, synAck, at - 1ms);
        audit.delivered(stationPort, synAck, at);
    };
    auto& whole = station.tcp.conns[0];
    auto& half  = station.tcp.backlog.entries[0];
    whole.state = how.ofOctets ? Kvasir::Net::TcpState::established : Kvasir::Net::TcpState::closed;
    half.active = !how.ofOctets;
    half.iss    = {stationIss};
    half.localPort  = stationTcp;
    half.remotePort = peerTcp;
    audit.pass(station, peer, wire, TimePoint{5ms});
    copy(TimePoint{11ms});

    auto& connection                 = peer.tcp.conns[0];
    connection.localPort             = peerTcp;
    connection.remotePort            = stationTcp;
    connection.outOfWindowAckAt.last = TimePoint{12ms};
    audit.offered(peerPort, answer, TimePoint{12ms});
    if(how.lostAt) {
        wire.entries.push_back({.at      = TimePoint{*how.lostAt},
                                .port    = peerPort,
                                .fate    = QuietWire::Fate::lost,
                                .segment = WireCheck::FlowCheck::read(answer)});
    }
    audit.pass(station, peer, wire, TimePoint{13ms});

    TimePoint const again{how.again};
    if(how.ofOctets) {
        audit.offered(
          stationPort,
          frame({.fromStation = true, .seq = stationIss + 1, .ack = rcvWup, .length = 100}),
          again - 2ms);
    }
    copy(again);
    // Another connection's answer, given lately: the limit may hold back (answersGiven), only not this one's.
    peer.tcp.backlog.entries[0].answeredAt = {again - 2ms};
    audit.pass(station, peer, wire, again);
    if(how.counted) { ++peer.host.stats.tcpChallengeAcksSkipped; }
    audit.pass(station, peer, wire, again + 1ms);
    if(how.third) {
        copy(again + 4ms);
        audit.pass(station, peer, wire, again + 5ms);
    }
    (how.ofOctets ? whole.retries : half.retries) = 1;
    audit.pass(station, peer, wire, again + 1s);
    if(audit.timeouts() != 1) {
        check(false, "the audit counts the one timeout");
        return false;
    }
    return audit.finding().has_value();
}

void repeatedSynAckHeldBack() {
    std::printf("a SYN-ACK come again whose answer the limit held back (RFC 5961 section 7)\n");
    check(!unexplainedSynAck({}), "the answer the limit counts from was lost: explains it");
    check(unexplainedSynAck({.lostAt = std::nullopt}), "it was not lost: explains nothing");
    check(unexplainedSynAck({.lostAt = 11ms}),
          "one before it was lost, and it was not: explains nothing");
    check(unexplainedSynAck({.acknowledges = false}),
          "the one lost acknowledges nothing of the SYN-ACK: explains nothing");
    check(unexplainedSynAck({.counted = false}), "the peer held no answer back: explains nothing");
    check(!unexplainedSynAck({.again = 511ms}), "held back 499 ms after its answer: explains it");
    check(unexplainedSynAck({.again = 512ms}),
          "held back 500 ms after its answer, when one was owed: explains nothing");
    check(unexplainedSynAck({.third = true}),
          "the SYN-ACK came once more, and no answer to that one was held back: explains nothing");
    check(unexplainedSynAck({.ofOctets = true}),
          "the station waits for octets behind its SYN: explains nothing");
}

// The station resolves its peer's address from 5 ms on, for another connection; the question at `lostAt` is lost. A
// handshake begins at 20 ms, its SYN-ACK waits behind that resolution, leaves as it ends at 1000 ms and arrives; its
// timer, a second from 20 ms on, runs out at 1020 ms, nothing lost since the handshake began. Whether the audit calls
// that timeout unexplained.
struct ParkedSynAck {
    std::optional<std::chrono::milliseconds> lostAt{6};
    std::optional<std::chrono::milliseconds>
                              pausedAt{};   // no frame waits for an address in this pass
    std::chrono::milliseconds endedAt{1000};
    std::optional<std::chrono::milliseconds> again{};   // the SYN-ACK once more
};

[[nodiscard]] bool unexplainedParked(ParkedSynAck const& how) {
    NetSim::RtoAudit audit{stationPort};
    Station          station;
    Station          peer;
    QuietWire        wire;
    auto const       synAck
      = frame({.fromStation = true, .flags = synFlag | ackFlag, .seq = stationIss, .ack = rcvWup});
    auto& other      = station.tcp.conns[0];
    other.state      = Kvasir::Net::TcpState::synSent;
    other.remotePort = peerTcp + 1;
    auto& half       = station.tcp.backlog.entries[0];
    half.iss         = {stationIss};
    half.localPort   = stationTcp;
    half.remotePort  = peerTcp;
    if(how.lostAt) {
        wire.entries.push_back(
          {.at = TimePoint{*how.lostAt}, .port = stationPort, .fate = QuietWire::Fate::lost});
    }
    for(auto at = 1ms; at <= 1020ms; at += 1ms) {
        TimePoint const now{at};
        half.active       = at >= 20ms;
        station.l3.parked = at >= 5ms && at < how.endedAt && how.pausedAt != at;
        if(at == 1000ms || how.again == at) {
            audit.offered(stationPort, synAck, now);
            audit.delivered(stationPort, synAck, now);
        }
        if(at == 1020ms) { half.retries = 1; }
        audit.pass(station, peer, wire, now);
    }
    if(audit.timeouts() != 1) {
        check(false, "the audit counts the one timeout");
        return false;
    }
    return audit.finding().has_value();
}

void synAckParkedBehindAnEarlierResolution() {
    std::printf("a SYN-ACK that waited behind a resolution begun for another connection\n");
    check(!unexplainedParked({}), "the question lost before the handshake began: explains it");
    check(!unexplainedParked({.lostAt = 5ms}), "the first question of the resolution: explains it");
    check(unexplainedParked({.lostAt = std::nullopt}), "nothing lost: explains nothing");
    check(unexplainedParked({.lostAt = 3ms}),
          "a frame lost before the resolution began: explains nothing");
    check(unexplainedParked({.pausedAt = 10ms}),
          "one lost in a resolution that had ended before: explains nothing");
    check(unexplainedParked({.endedAt = 900ms}),
          "the resolution ended long before the SYN-ACK left: explains nothing");
    check(unexplainedParked({.again = 1010ms}),
          "the SYN-ACK went again since, waiting for nothing: explains nothing");
}

// The station's 100 octets arrive at 11 ms. The peer no longer has the station's address: its acknowledgement waits from
// `from` to `until`, and its question at `lostAt` is lost. The station's timer runs out at 300 ms, the octets go again
// and arrive, and it runs out at 900 ms once more, nothing lost since the first. Whether the audit calls the second
// timeout unexplained.
struct ParkedAnswer {
    std::optional<std::chrono::milliseconds> lostAt{20};
    std::chrono::milliseconds                from{20};
    std::chrono::milliseconds                until{1000};
};

[[nodiscard]] bool unexplainedBehindThePeer(ParkedAnswer const& how) {
    NetSim::RtoAudit audit{stationPort};
    Station          station;
    Station          peer;
    QuietWire        wire;
    auto const       data
      = frame({.fromStation = true, .seq = stationIss + 1, .ack = rcvWup, .length = 100});
    peer.tcp.conns[0].localPort  = peerTcp;
    peer.tcp.conns[0].remotePort = stationTcp;
    // The first timeout: a loss of its own.
    wire.entries.push_back({.at      = TimePoint{10ms},
                            .port    = stationPort,
                            .fate    = QuietWire::Fate::lost,
                            .segment = WireCheck::FlowCheck::read(data)});
    if(how.lostAt) {
        wire.entries.push_back(
          {.at = TimePoint{*how.lostAt}, .port = peerPort, .fate = QuietWire::Fate::lost});
    }
    for(auto at = 1ms; at <= 900ms; at += 1ms) {
        TimePoint const now{at};
        peer.l3.parked = at >= how.from && at < how.until;
        if(at == 300ms || at == 900ms) { ++station.tcp.conns[0].retries; }
        audit.pass(station, peer, wire, now);
        if(at == 10ms || at == 300ms) {
            audit.offered(stationPort, data, now);
            audit.delivered(stationPort, data, now + 1ms);
        }
    }
    if(audit.timeouts() != 2) {
        check(false, "the audit counts both timeouts");
        return false;
    }
    return audit.finding().has_value();
}

void answerParkedAtThePeer() {
    std::printf("an acknowledgement that waits at the peer for the station's address\n");
    check(!unexplainedBehindThePeer({}), "its question lost before the last timeout: explains it");
    check(unexplainedBehindThePeer({.lostAt = std::nullopt}), "nothing lost: explains nothing");
    check(unexplainedBehindThePeer({.lostAt = 15ms}),
          "a frame lost before that resolution began: explains nothing");
    check(unexplainedBehindThePeer({.until = 250ms}),
          "the resolution ended before the octets went again: explains nothing");
    check(!unexplainedBehindThePeer({.until = 700ms}),
          "it ended after they went again: explains it");
}

void synAtTheConnectionBefore() {
    using Loss = OldConnection::Loss;
    std::printf("a SYN that meets the connection before it (RFC 9293 section 3.5.1, figure 9)\n");
    check(!unexplainedSyn({}),
          "its last acknowledgement lost, the peer's answer read: explains it");
    check(unexplainedSyn({.lost = Loss::none}),
          "nothing of it lost, all before the SYN: the peer should not hold it still, explains "
          "nothing");
    check(!unexplainedSyn({.lost = Loss::overtaken}),
          "its last acknowledgement arrived behind the SYN: explains it");
    check(unexplainedSyn({.lost = Loss::anotherOvertaken}),
          "an acknowledgement short of the peer's FIN arrived behind the SYN: explains nothing");
    check(unexplainedSyn({.lost = Loss::overtaken, .later = true}),
          "answered so again after the first timeout: explains nothing");
    check(unexplainedSyn({.lost = Loss::anotherAck}),
          "an acknowledgement short of the peer's FIN lost: explains nothing");
    check(unexplainedSyn({.answered = false}),
          "no answer of the connection before arrived: explains nothing");
    check(!unexplainedSyn({.lost = Loss::reset}), "the reset lost: explains it");
    check(unexplainedSyn({.later = true}),
          "answered so again after the first timeout, no reset lost: explains nothing");
    check(!unexplainedSyn({.lost = Loss::reset, .later = true}),
          "answered so again after the reset was lost: explains it");
    check(unexplainedSyn({.reset = std::nullopt}),
          "answered so, and no reset of the station's follows: explains nothing");
    check(unexplainedSyn({.reset = 499}),
          "answered so, and the station's reset has another number: explains nothing");
    check(unexplainedSyn({.twice = true}),
          "one copy of it lost, one arrived before the SYN: explains nothing");
    check(unexplainedSyn({.lost = Loss::overtaken, .twice = true}),
          "one copy of it behind the SYN, one before: explains nothing");
    check(unexplainedSyn({.lost = Loss::reset, .later = true, .twice = true}),
          "one copy of the reset lost, one arrived before the SYN went again: explains nothing");
}

// What ProbeCrossings counts: the peer's segments in order as the station's stack reads them, and the count after.
// A segment of the station's is its acknowledgement leaving: RCV.WUP becomes what it acknowledges (Tcp::emit), on the
// station's connection `conns[0]` - which `station` may have set up otherwise. The crossings counted, and of them the
// refusable ones.
[[nodiscard]] std::pair<std::uint32_t,
                        std::uint32_t>
counted(std::initializer_list<Segment> given,
        Station                        station = {}) {
    NetSim::ProbeCrossings crossing;
    for(auto const& one : given) {
        if(one.fromStation) {
            if((one.flags & ackFlag) != 0) { station.tcp.conns[0].rcvWup = {one.ack}; }
            continue;
        }
        crossing.received(frame(one), station);
    }
    return {crossing.count(), crossing.refusable()};
}

[[nodiscard]] std::uint32_t crossings(std::initializer_list<Segment> given) {
    return counted(given).first;
}

[[nodiscard]] std::uint32_t refusable(std::initializer_list<Segment> given,
                                      Station                        station = {}) {
    return counted(given, station).second;
}

void acknowledgementsBehindAProbe() {
    std::printf(
      "an acknowledgement alone at the zero-window probe octet before it (ProbeCrossings)\n");
    constexpr std::uint32_t octet = rcvWup;   // the probe's
    constexpr std::uint32_t acked = stationIss + 1;
    constexpr Segment       probe{.seq = octet, .ack = acked, .length = 1};
    check(crossings({
            probe,
            {.seq = octet, .ack = acked}
    })
            == 1,
          "the probe octet, then an acknowledgement at it: one");
    check(crossings({
            probe,
            {.seq = octet,      .ack = acked},
            {.seq = octet, .ack = acked + 10}
    })
            == 2,
          "two acknowledgements at it: two");
    check(crossings({
            probe,
            {.flags = 0, .seq = octet, .ack = acked}
    })
            == 0,
          "a segment without the ACK bit counts nothing");
    check(crossings({
            {.seq = octet - 99, .ack = acked, .length = 100},
            {.seq = octet, .ack = acked}
    })
            == 0,
          "an acknowledgement behind data of 100 octets: a sender's bug, not counted");
    check(crossings({
            {.seq = octet, .ack = acked, .length = 100},
            {.seq = octet, .ack = acked}
    })
            == 0,
          "nor one at the first of 100 octets");
    check(crossings({
            probe,
            {.seq = octet - 1, .ack = acked}
    })
            == 0,
          "an acknowledgement one before the probe octet (a keepalive's place) is not counted");
    check(crossings({
            probe,
            {.seq = octet + 1, .ack = acked}
    })
            == 0,
          "nor one past it (SND.NXT over the octet)");
    check(crossings({
            probe,
            {.seq = octet + 1, .ack = acked, .length = 100},
            {.seq = octet, .ack = acked}
    })
            == 0,
          "nor one after data that followed the probe");
    check(crossings({
            {.flags = ackFlag | finFlag, .seq = octet, .ack = acked, .length = 1},
            {.seq = octet, .ack = acked}
    })
            == 0,
          "an octet with a FIN is no probe");
    check(crossings({
            probe,
            {.flags = ackFlag | finFlag, .seq = octet, .ack = acked}
    })
            == 0,
          "a FIN alone at the probe octet is not counted");
    check(crossings({
            probe,
            {.flags = ackFlag | rstFlag, .seq = octet, .ack = acked}
    })
            == 0,
          "nor a reset there");
    check(crossings({
            {.fromStation = true, .seq = octet, .ack = acked, .length = 1},
            {.fromStation = true, .seq = octet, .ack = acked}
    })
            == 0,
          "the station's own probe and acknowledgement are the peer's to count");
    constexpr Segment tookIt{.fromStation = true, .seq = acked, .ack = octet + 1};
    check(refusable({
            probe,
            tookIt,
            {.seq = octet, .ack = acked}
    })
            == 1,
          "the station acknowledged the octet, then read the acknowledgement at it: refusable");
    check(refusable({
            probe,
            tookIt,
            {.seq = octet,      .ack = acked},
            {.seq = octet, .ack = acked + 10}
    })
            == 2,
          "and the next one at it too");
    check(
      refusable({
        probe,
        {.seq = octet, .ack = acked},
        tookIt
    })
        == 0,
      "read before its acknowledgement of the octet left (the two handed over in one pass, or that "
      "acknowledgement held back): at RCV.WUP, taken");
    check(refusable({
            probe,
            {.seq = octet,      .ack = acked},
            tookIt,
            {.seq = octet, .ack = acked + 10}
    })
            == 1,
          "of two crossings around it, the one read after it");
    check(refusable({
            probe,
            {.fromStation = true, .seq = acked, .ack = octet},
            {.seq = octet, .ack = acked}
    })
            == 0,
          "the station's acknowledgement up to the octet only (window still shut): not refusable");
    check(refusable({
            probe,
            tookIt,
            {.seq = octet - 1, .ack = acked}
    })
            == 0,
          "an acknowledgement one before the octet is no crossing, refusable or not");
    Station closed;
    closed.tcp.conns[0].state = Kvasir::Net::TcpState::closed;
    check(refusable(
            {
              probe,
              tookIt,
              {.seq = octet, .ack = acked}
    },
            closed)
            == 0,
          "the station's connection closed: nothing to refuse it by");
    Station elsewhere;
    elsewhere.tcp.conns[0].remotePort = peerTcp + 1;
    check(refusable(
            {
              probe,
              tookIt,
              {.seq = octet, .ack = acked}
    },
            elsewhere)
            == 0,
          "nor a connection with another peer's port: RCV.WUP is the connection's own");
}

// ----- the stack itself --------------------------------------------------------------------------------------------
//
// The rules asked of the stack's own frames instead of a station written by hand: a board of one connection
// (TcpLossBoard.hpp) whose frames reach the audit as the simulation's wire hands them on (Wire::onOffered,
// Wire::onDelivered), the peer's segments built here, a pass of the audit after every millisecond, and a ledger the
// test writes: the station's segments it says the peer never had. The simulation found both cases below (test_sim_tcp,
// 'small writes, burst, scarce' with reordering and with loss); its draws move with every change of the stack, so
// that a seed that showed one once no longer does.

// The sizes of test_tcp_window_recovery: a send buffer of twenty segments and more.
struct Plain : NetFuzz::FuzzSizing {
    static constexpr Kvasir::Net::TcpSizing    tcp{.connections = 4,
                                                   .listeners   = 2,
                                                   .rxBytes     = 8192,
                                                   .txBytes     = 16384,
                                                   .oooBlocks   = 8};
    static constexpr Kvasir::Net::PacketSizing packets{.count = 64, .largeSlots = 2};
};

using Clock = NetFuzz::FuzzClock;

// The ledger of the wire between the board and its peer (NetSim::Wire::ledger): what the test says it lost.
struct LedgerWire {
    using time_point = Clock::time_point;

    enum class Fate : std::uint8_t { lost, duplicated, reordered };

    struct Entry {
        time_point                                   at{};
        std::size_t                                  port{};
        Fate                                         fate{};
        std::optional<WireCheck::FlowCheck::Segment> segment{};
    };

    std::vector<Entry> entries{};

    [[nodiscard]] std::span<Entry const> ledger() const { return entries; }
};

// A TCP segment of the peer's (KvasirTcpTest::segment) as the wire carries it: in an Ethernet frame of IPv4 (RFC 791
// section 3.1; FlowCheck::read takes no checksum and no address).
[[nodiscard]] std::vector<std::byte> onTheWire(std::span<std::byte const> tcp) {
    std::size_t const      total = 20 + tcp.size();
    std::vector<std::byte> out(14 + total);
    out[12]     = std::byte{0x08};
    out[14]     = std::byte{0x45};   // version 4, five words of header
    out[14 + 2] = static_cast<std::byte>(total >> 8U);
    out[14 + 3] = static_cast<std::byte>(total & 0xffU);
    out[14 + 8] = std::byte{64};
    out[14 + 9] = std::byte{6};   // TCP
    std::ranges::copy(tcp, out.begin() + 34);
    return out;
}

// The board, the audit of its station and the ledger: each frame the station sends is offered to the audit in the
// millisecond it left, and the first copy of a segment of the station's whose SEG.SEQ is in `lose` is lost.
struct Audited {
    KvasirTcpTest::LossBoard<Plain> board;
    NetSim::RtoAudit                audit{stationPort};
    LedgerWire                      wire;
    std::vector<std::uint32_t>      lose{};
    std::size_t                     read{0};   // of board.frames, offered to the audit

    Audited() {
        board.keepFrames = true;
        pass();
    }

    // The audit's pass, then the wire's: what the station sent in this millisecond reaches the audit after the
    // audit looked at the station (SimTransfer's pass and SimNet's run, in that order).
    void pass() {
        auto const now = Clock::now();
        audit.passBeside(board.stack, 0, wire, now);
        for(; read < board.frames.size(); ++read) {
            std::span<std::byte const> const sent{board.frames[read]};
            audit.offered(stationPort, sent, now);
            auto const segment = WireCheck::FlowCheck::read(sent);
            if(!segment || segment->length == 0) { continue; }
            if(auto const first = std::ranges::find(lose, segment->seq); first != lose.end()) {
                wire.entries.push_back({.at      = now,
                                        .port    = stationPort,
                                        .fate    = LedgerWire::Fate::lost,
                                        .segment = segment});
                lose.erase(first);
            }
        }
    }

    void run(std::chrono::milliseconds time) {
        for(auto left = time; left > 0ms; left -= 1ms) {
            board.run(1ms);
            pass();
        }
    }

    // The peer's `length` octets from `at` octets into its stream (none: an acknowledgement alone numbered there),
    // acknowledging `ack`.
    [[nodiscard]] static auto ofPeer(std::uint32_t at,
                                     std::uint32_t ack,
                                     std::size_t   length) {
        std::vector<std::byte> const payload(length, std::byte{0x62});
        return KvasirTcpTest::segment(KvasirTcpTest::peerPort,
                                      KvasirTcpTest::listening,
                                      1001 + at,
                                      ack,
                                      Kvasir::Net::tcp_flag::ack,
                                      65535,
                                      payload);
    }

    // They arrive at the station.
    void fromPeer(std::uint32_t at,
                  std::uint32_t ack,
                  std::size_t   length) {
        auto arriving = ofPeer(at, ack, length);
        audit.delivered(peerPort, onTheWire(arriving), Clock::now());
        KvasirTcpTest::deliver(board.stack, arriving);
        board.stack.tcp.service(Clock::now());
        pass();
    }

    // The peer's segments the station did not take (Tcp::refuse): all of it received before, or outside the window.
    [[nodiscard]] std::uint64_t refusedByTheStation() const {
        auto const& stats = board.stats();
        return std::uint64_t{stats.tcpRxDuplicateSegments} + stats.tcpRxOutOfWindow
             + stats.tcpRxEmptyOutOfWindow;
    }
};

// What a case of the stack came to.
struct Ending {
    bool refused{false};       // the station counted the peer's segment outside its window
    bool timedOut{false};      // its retransmission timer ran out (once)
    bool unexplained{false};   // the audit's finding
    bool read{
      false};   // the station took the peer's acknowledgement: SND.UNA moved past its 300 octets
};

// The peer sends 600 octets (RCV.WUP 600 octets into its stream); the station answers with 300 of its own, its
// acknowledgement of the 600 on them; then the peer's acknowledgement of those 300 arrives, in `length` octets
// numbered `at` octets into its stream, and nothing else of the peer's does. Up to three seconds, or the station's
// first timeout. `overtaken`: that segment left the peer between its two of 300 octets.
[[nodiscard]] Ending refusedByTheStack(std::uint32_t at,
                                       std::size_t   length,
                                       bool          overtaken = false) {
    Audited a;
    auto*   c = a.board.accepted();
    a.pass();
    auto const una = a.board.measured(c);
    a.pass();
    if(overtaken) {
        for(auto const& [left, ack, size] :
            {
              std::tuple{  0U,       una, std::size_t{300}},
              std::tuple{  at, una + 300,           length},
              std::tuple{300U,       una, std::size_t{300}}
        })
        {
            a.audit.offered(peerPort, onTheWire(a.ofPeer(left, ack, size)), Clock::now());
        }
    }
    a.fromPeer(0, una, 300);
    a.fromPeer(300, una, 300);
    a.board.send(c, 300);
    a.pass();
    a.run(5ms);
    bool const carried = std::ranges::any_of(a.board.sent, [](auto const& one) {
        return one.payload == 300 && one.ack == 600;
    });
    auto const before  = a.refusedByTheStation();
    a.fromPeer(at, una + 300, length);
    Ending ending{.refused = a.refusedByTheStation() != before};
    for(auto left = 3000ms; left > 0ms && a.audit.timeouts() == 0; left -= 1ms) { a.run(1ms); }
    ending.timedOut
      = carried && a.audit.timeouts() == 1 && a.board.stats().tcpRetransmitTimeouts == 1;
    ending.unexplained = a.audit.finding().has_value();
    ending.read        = c->sndUna.value() == una + 300;
    return ending;
}

void stackRefusesAsOld() {
    std::printf(
      "the stack: an acknowledgement in a segment it refuses as old (RCV.WUP 600 octets on)\n");
    auto const taken = refusedByTheStack(600, 0);
    check(!taken.refused && taken.read && !taken.timedOut && !taken.unexplained,
          "control: an acknowledgement alone at RCV.WUP - taken, read, no timeout");
    auto const repeat = refusedByTheStack(0, 300);
    check(repeat.refused && !repeat.read && repeat.timedOut,
          "a repeat of its first 300 octets: refused, and the timer runs out");
    check(!repeat.unexplained,
          "explained: what the timer waited for arrived in a segment refused as old");
    auto const probe = refusedByTheStack(599, 0);
    check(probe.refused && !probe.read && probe.timedOut,
          "an acknowledgement alone at RCV.WUP - 1 (BSD's persist rule): refused, and the timer "
          "runs out");
    check(!probe.unexplained, "explained the same way");
    auto const behind = refusedByTheStack(598, 0);
    check(behind.refused && !behind.read && behind.timedOut && behind.unexplained,
          "an acknowledgement alone at RCV.WUP - 2: refused, and a finding - a sender's bug "
          "explains nothing");
    auto const overtaken = refusedByTheStack(300, 0, true);
    check(overtaken.refused && !overtaken.read && overtaken.timedOut,
          "an acknowledgement alone its last 300 octets overtook: refused, and the timer runs out");
    check(!overtaken.unexplained, "explained: it was numbered as it had to be when it left");
}

// A SACK recovery's repair of the hole at SND.UNA, a millisecond before the timer a partial acknowledgement restarted
// runs out (test_tcp_window_recovery's case, with the ledger and the audit). Restarted as the repair leaves (Linux
// v6.12 tcp_output.c, tcp_xmit_retransmit_queue: "skb == rtx_head"), it waits for that repair; left running, it ran
// out a millisecond later, the repair on its way: a timeout the audit finds unexplained (nothing lost since SND.UNA
// was sent again), slow start from one segment (RFC 5681 section 3.1, LW), and the hole sent twice.
void stackRestartsTheTimerAtTheRepair() {
    std::printf(
      "the stack: SACK recovery sends the hole at SND.UNA again just before the timer runs out\n");
    Audited    a;
    auto*      c = a.board.accepted();
    auto const segment
      = [](std::uint32_t count) { return count * std::uint32_t{KvasirTcpTest::segment_}; };
    a.pass();
    auto const una = a.board.measured(c);
    a.pass();
    c->cwnd     = segment(8);
    c->ssthresh = c->cwnd;
    // The first, the sixth and the seventh are lost; the eighth arrives late, after the others.
    a.lose = {una, una + segment(5), una + segment(6)};
    a.board.send(c, segment(8));
    a.pass();
    auto const sendsOf = [&](std::uint32_t place) {
        return std::ranges::count_if(a.board.sent, [&](auto const& one) {
            return one.payload != 0 && one.seq == una + segment(place);
        });
    };
    check(a.board.sent.size() == 8 && a.lose.empty(),
          "precondition: eight segments in flight, three lost");
    a.board.sent.clear();
    for(std::uint32_t held = 1; held <= 3; ++held) {
        a.board.acknowledge(una,
                            {
                              {una + segment(1), una + segment(1 + held)}
        });
        a.pass();
    }
    check(c->fastRecovery && sendsOf(0) == 1,
          "precondition: a recovery, the first segment sent again");
    a.run(20ms);
    a.board.acknowledge(una + segment(5));
    a.pass();
    auto const restarted = c->rtoDeadline;
    check(c->fastRecovery && restarted == Clock::now() + c->rto,
          "precondition: the partial acknowledgement restarts the timer");
    a.run(std::chrono::duration_cast<std::chrono::milliseconds>(c->rto) - 1ms);
    a.board.sent.clear();
    // The repair itself is lost too: the timer that waits for it runs out one RTO after it left, and that timeout
    // the ledger explains.
    a.lose = {una + segment(5)};
    a.board.acknowledge(una + segment(5),
                        {
                          {una + segment(7), una + segment(8)}
    });
    a.pass();
    check(sendsOf(5) == 1 && restarted == Clock::now() + 1ms,
          "precondition: the hole at SND.UNA sent again a millisecond before that timer runs out");
    a.run(20ms);
    check(a.board.stats().tcpRetransmitTimeouts == 0 && a.audit.timeouts() == 0,
          "no timeout in the 20 ms after the repair");
    check(c->cwnd > c->mss, "no slow start from one segment");
    check(sendsOf(5) == 1, "the repair sent once");
    check(!a.audit.finding().has_value(),
          "the audit, as the simulation asks it: nothing unexplained");
    auto const repaired = restarted - 1ms;
    auto const rto      = std::chrono::duration_cast<std::chrono::milliseconds>(c->rto);
    a.run(rto - 21ms);
    check(Clock::now() == repaired + rto - 1ms && a.audit.timeouts() == 0,
          "no timeout until an RTO after the repair left");
    a.run(1ms);
    check(a.board.stats().tcpRetransmitTimeouts == 1 && a.audit.timeouts() == 1,
          "the repair lost as well: the timer runs out an RTO after it left");
    check(!a.audit.finding().has_value(), "explained: the repair it waited for was lost");
}

}   // namespace

int main() {
    refusedAsOld();
    overtakenByLaterData();
    refusedPastTheRightEdge();
    discardedForTheirAcknowledgement();
    synAtTheConnectionBefore();
    silencedByTheConnectionBefore();
    repeatedSynAckHeldBack();
    synAckParkedBehindAnEarlierResolution();
    answerParkedAtThePeer();
    heldBackBehindAnAnswer();
    stalledAtAnEnd();
    sentToNobody();
    acknowledgementsBehindAProbe();
    stackRefusesAsOld();
    stackRestartsTheTimerAtTheRepair();
    std::printf("%d checks\n%s\n", checks, failures == 0 ? "all checks passed" : "FAILURES");
    return failures == 0 ? 0 : 1;
}
