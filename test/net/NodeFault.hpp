#pragma once
// One fault of a node, made on its wire: what a stack with that bug would send. net_bridge's --b-fault puts it between
// an honest node and the kernel, so that each rule the kernel's counters are judged by (live_matrix.py, KERNEL_RULES)
// is seen failing - a rule no broken node has moved is not known to work.
//
// A fault is a name and a deed (`deeds`, below): the deed is shown each frame of the node, taken apart if it is a TCP
// segment, and says what goes onto the wire in its place - the frame, a changed one, one more before or behind it. The
// checksums and lengths of what it changed are made right again (FrameRepair.hpp), so a fault is the one thing its
// name says and nothing else. One is of another kind (window-ignored): the node is told something untrue (`hears`:
// the window of its peer) and does the rest itself.
//
// A deed is done once a connection, in the middle of a transfer: when the node has sent `midway` octets on it. The
// short connections beside a transfer (a line server's) are left alone. Deeds of the handshake or the close are done
// there, to every connection. Datagrams and echo replies: every second one of a family, the first UDP one included.
//
// The time is the caller's, and std only; nothing of the stack.

#include "FlowCheck.hpp"
#include "FrameRepair.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace NetSim {

class NodeFault {
public:
    using Frame = std::vector<std::byte>;
    using Time  = std::chrono::microseconds;   // since the epoch of the caller's clock

    // The fault of that name; nothing for a name that is none.
    [[nodiscard]] static std::optional<NodeFault> named(std::string_view name) {
        auto const found = std::ranges::find(deeds, name, &Deed::name);
        if(found == deeds.end()) { return std::nullopt; }
        return NodeFault{*found};
    }

    // Every name there is, separated by blanks.
    [[nodiscard]] static std::string names() {
        std::string text;
        for(auto const& deed : deeds) {
            if(!text.empty()) { text += ' '; }
            text += deed.name;
        }
        return text;
    }

    // A frame the node sent: next() then gives what the broken one would have put on the wire.
    void sends(std::span<std::byte const> frame,
               Time                       now) {
        now_         = now;
        auto segment = Tcp::apart(frame);
        if(!segment) {
            Frame copy{frame.begin(), frame.end()};
            if(deed_.datagram != nullptr) { (this->*deed_.datagram)(copy); }
            put(std::move(copy));
            return;
        }
        auto&      connection = connectionOf(segment->key);
        auto const size       = static_cast<std::uint32_t>(segment->data.size());
        connection.sent += size;
        if(deed_.segment != nullptr) {
            (this->*deed_.segment)(connection, *segment);
        } else {
            put(*segment);
        }
        connection.acknowledged = segment->ack;
    }

    // A frame on its way to the node, changed in place (never its length).
    void hears(std::span<std::byte> frame) {
        auto segment = Tcp::apart(frame);
        if(!segment) { return; }
        auto& connection = connectionOf(segment->key);
        connection.largest
          = std::max(connection.largest, static_cast<std::uint32_t>(segment->data.size()));
        if(!deed_.windowOpen || (segment->flags & Tcp::syn) != 0) { return; }
        segment->window    = 0xffff;
        auto const changed = segment->together();
        std::ranges::copy(changed, frame.begin());
        ++done_;
    }

    // The next frame to go onto the wire by `now`, moved into `into`; false when there is none.
    [[nodiscard]] bool next(Time   now,
                            Frame& into) {
        auto const due
          = std::ranges::find_if(waiting_, [&](Waiting const& w) { return w.at <= now; });
        if(due == waiting_.end()) { return false; }
        into = std::move(due->frame);
        waiting_.erase(due);
        return true;
    }

    // Deeds done so far: a run in which there was none proves nothing.
    [[nodiscard]] std::uint32_t done() const { return done_; }

    // Octets the node has sent on a connection when a deed in the middle of a transfer is done.
    static constexpr std::uint32_t midway = 64 * 1024;

private:
    // A TCP segment taken apart, in host order.
    struct Tcp {
        static constexpr std::uint8_t fin     = 0x01;
        static constexpr std::uint8_t syn     = 0x02;
        static constexpr std::uint8_t rst     = 0x04;
        static constexpr std::uint8_t ackFlag = 0x10;

        // A place in the sequence space, and a range of it (a SACK block, RFC 2018 section 3).
        struct Range {
            std::uint32_t left{};
            std::uint32_t right{};
        };

        Frame         head{};   // Ethernet and IP header, and the two ports
        std::uint32_t seq{};
        std::uint32_t ack{};
        std::uint8_t  flags{};
        std::uint16_t window{};
        Frame         options{};
        Frame         data{};
        Frame key{};   // its connection: the two ends sorted, so that both ways have one key

        [[nodiscard]] static std::optional<Tcp> apart(std::span<std::byte const> frame) {
            auto const read = WireCheck::FlowCheck::read(frame);
            if(!read) { return std::nullopt; }
            std::size_t const header
              = read->v6 ? 40 : (std::to_integer<std::size_t>(frame[14]) & 0x0fU) * 4;
            std::size_t const at      = 14 + header;
            std::size_t const options = (std::to_integer<std::size_t>(frame[at + 12]) >> 4U) * 4;
            auto const        copy    = [&](std::size_t from, std::size_t count) {
                auto const part = frame.subspan(from, count);
                return Frame{part.begin(), part.end()};
            };
            Tcp   segment{.head    = copy(0, at + 4),
                          .seq     = read->seq,
                          .ack     = read->ack,
                          .flags   = std::to_integer<std::uint8_t>(frame[at + 13]),
                          .window  = read->window,
                          .options = copy(at + 20, options - 20),
                          .data    = copy(at + options, read->length)};
            Frame one = copy(read->v6 ? 14 + 8 : 14 + 12, read->v6 ? 16 : 4);
            Frame two = copy(read->v6 ? 14 + 24 : 14 + 16, read->v6 ? 16 : 4);
            one.insert(one.end(), {frame[at], frame[at + 1]});
            two.insert(two.end(), {frame[at + 2], frame[at + 3]});
            if(std::ranges::lexicographical_compare(two, one)) { std::swap(one, two); }
            segment.key = std::move(one);
            segment.key.insert(segment.key.end(), two.begin(), two.end());
            return segment;
        }

        // The frame, its lengths and checksums made for what is in it.
        [[nodiscard]] Frame together() const {
            Frame frame = head;
            for(std::uint32_t const number : {seq, ack}) { frame.append_range(octets(number)); }
            frame.push_back(static_cast<std::byte>(((20 + options.size()) / 4) << 4U));
            frame.push_back(std::byte{flags});
            frame.push_back(static_cast<std::byte>(window >> 8U));
            frame.push_back(static_cast<std::byte>(window & 0xffU));
            frame.insert(frame.end(),
                         4,
                         std::byte{0});   // the checksum, repaired below; no urgent data
            frame.insert(frame.end(), options.begin(), options.end());
            frame.insert(frame.end(), data.begin(), data.end());
            (void)FrameRepair::repair(frame);
            return frame;
        }

        // The timestamps option (RFC 7323 section 3.2: kind 8, length 10, TSval, TSecr): where it begins.
        [[nodiscard]] std::optional<std::size_t> stamps() const {
            for(std::size_t at = 0; at + 1 < options.size();) {
                auto const kind = std::to_integer<unsigned>(options[at]);
                if(kind == 0) { break; }
                if(kind == 1) {
                    ++at;
                    continue;
                }
                auto const length = std::to_integer<std::size_t>(options[at + 1]);
                if(length < 2 || at + length > options.size()) { break; }
                if(kind == 8 && length == 10) { return at; }
                at += length;
            }
            return std::nullopt;
        }

        // TSval (offset 2 in the option) or TSecr (offset 6) moved by `by`; nothing without the option.
        void moveStamp(std::size_t   offset,
                       std::uint32_t by) {
            auto const at = stamps();
            if(!at) { return; }
            std::uint32_t value = 0;
            for(std::size_t i = 0; i < 4; ++i) {
                value = (value << 8U) | std::to_integer<std::uint32_t>(options[*at + offset + i]);
            }
            value += by;
            std::ranges::copy(octets(value),
                              options.begin() + static_cast<std::ptrdiff_t>(*at + offset));
        }

        // A pure acknowledgement of `number` from the same connection, with these SACK blocks (RFC 2018 section 3).
        [[nodiscard]] Tcp acknowledging(std::uint32_t                number,
                                        std::initializer_list<Range> blocks = {}) const {
            Tcp pure   = *this;
            pure.ack   = number;
            pure.flags = ackFlag;
            pure.data.clear();
            pure.options.clear();
            if(auto const at = stamps()) {
                pure.options.insert(pure.options.end(), 2, std::byte{1});
                auto const own = std::span{options}.subspan(*at, 10);
                pure.options.insert(pure.options.end(), own.begin(), own.end());
            }
            if(blocks.size() != 0) {
                pure.options.insert(pure.options.end(), 2, std::byte{1});
                pure.options.push_back(std::byte{5});
                pure.options.push_back(static_cast<std::byte>(2 + 8 * blocks.size()));
                for(auto const& block : blocks) {
                    pure.options.append_range(octets(block.left));
                    pure.options.append_range(octets(block.right));
                }
            }
            return pure;
        }

        [[nodiscard]] static std::array<std::byte,
                                        4>
        octets(std::uint32_t value) {
            return {static_cast<std::byte>(value >> 24U),
                    static_cast<std::byte>((value >> 16U) & 0xffU),
                    static_cast<std::byte>((value >> 8U) & 0xffU),
                    static_cast<std::byte>(value & 0xffU)};
        }
    };

    enum class Phase : std::uint8_t { before, during, after };

    struct Connection {
        Frame              key{};
        std::uint32_t      sent{};           // octets of data the node sent
        std::uint32_t      acknowledged{};   // by its last segment
        std::uint32_t      largest{};        // the most data in a segment it was sent
        Phase              phase{Phase::before};
        std::uint32_t      held{};   // the acknowledgement a deed holds at
        Time               until{};
        std::optional<Tcp> kept{};
    };

    struct Waiting {
        Time  at{};
        Frame frame{};
    };

    // A fault: its deed on each TCP segment, on each other frame, or on what the node hears.
    struct Deed {
        std::string_view name;
        void (NodeFault::*segment)(Connection&,
                                   Tcp&){nullptr};
        void (NodeFault::*datagram)(Frame&){nullptr};
        bool windowOpen{false};
    };

    explicit NodeFault(Deed const& deed) : deed_{deed} {}

    void put(Frame frame) { waiting_.push_back({.at = now_, .frame = std::move(frame)}); }

    void put(Tcp const& segment) { put(segment.together()); }

    // Once a connection: the first segment with data past the middle of a transfer.
    [[nodiscard]] bool midwayOnce(Connection& connection,
                                  Tcp const&  segment) {
        if(connection.phase != Phase::before || connection.sent < midway || segment.data.empty()) {
            return false;
        }
        connection.phase = Phase::after;
        ++done_;
        return true;
    }

    // ---- what is wrong with one frame ------------------------------------------------------------------------------

    void badHeader4(Connection& connection,
                    Tcp&        segment) {
        Frame frame = segment.together();
        if(frame[12] == std::byte{0x08} && midwayOnce(connection, segment)) {
            frame[14 + 10] ^= std::byte{0x55};   // the header checksum, RFC 791 section 3.1
        }
        put(std::move(frame));
    }

    void badHeader6(Connection& connection,
                    Tcp&        segment) {
        Frame frame = segment.together();
        if(frame[12] == std::byte{0x86} && midwayOnce(connection, segment)) {
            frame[14] ^= std::byte{
              0x30};   // version 5 for 6, RFC 8200 section 3 (IPv6 has no checksum of its own)
        }
        put(std::move(frame));
    }

    void badTcpChecksum(Connection& connection,
                        Tcp&        segment) {
        Frame frame = segment.together();
        if(midwayOnce(connection, segment)) {
            frame[segment.head.size() - 4 + 16] ^= std::byte{0x55};   // RFC 9293 section 3.1
        }
        put(std::move(frame));
    }

    // The protocol behind the IP header of a frame that is no piece and has no extension header, and where it is.
    [[nodiscard]] static std::pair<unsigned,
                                   std::size_t>
    transportOf(Frame const& frame) {
        auto const octet = [&](std::size_t at) { return std::to_integer<unsigned>(frame[at]); };
        if(frame.size() < 14 + 20) { return {0, 0}; }
        if(octet(12) == 0x08 && octet(13) == 0x00) {
            return {octet(14 + 9), 14 + std::size_t{octet(14) & 0x0fU} * 4};
        }
        if(octet(12) == 0x86 && octet(13) == 0xdd && frame.size() >= 14 + 40) {
            return {octet(14 + 6), 14 + 40};
        }
        return {0, 0};
    }

    void badUdpChecksum(Frame& frame) {
        auto const [protocol, at] = transportOf(frame);
        if(protocol != 17 || at + 8 > frame.size()) { return; }
        if(datagrams_[at == 14 + 40 ? 1 : 0]++ % 2 != 0) { return; }
        // RFC 768: zero would be "no checksum"
        std::byte const flip = frame[at + 7] == std::byte{0x55} ? std::byte{0xaa} : std::byte{0x55};
        frame[at + 7] ^= flip;
        ++done_;
    }

    void badIcmpChecksum(Frame& frame) {
        auto const [protocol, at] = transportOf(frame);
        // an echo reply: type 0 (RFC 792) or 129 (RFC 4443 section 4.2)
        if((protocol != 1 && protocol != 58) || at + 8 > frame.size()
           || frame[at] != (protocol == 1 ? std::byte{0} : std::byte{129}))
        {
            return;
        }
        if(datagrams_[protocol == 1 ? 0 : 1]++ % 2 == 0) { return; }
        frame[at + 2] ^= std::byte{0x55};
        ++done_;
    }

    // ---- segments that do not belong there -------------------------------------------------------------------------

    // A SYN on the synchronized connection, twice (RFC 5961 section 4).
    void synAgain(Connection& connection,
                  Tcp&        segment) {
        if(midwayOnce(connection, segment)) {
            Tcp stray   = segment.acknowledging(0);
            stray.flags = Tcp::syn;
            stray.options.clear();
            put(stray);
            put(stray);
        }
        put(segment);
    }

    // An acknowledgement from a megabyte ago, twice: not acceptable (RFC 9293 section 3.10.7.4). The two differ by an
    // octet, and those of old-stamp by a tick: a busy Linux joins two that are the same before it looks at them.
    void strayAck(Connection& connection,
                  Tcp&        segment) {
        if(midwayOnce(connection, segment)) {
            Tcp stray = segment.acknowledging(segment.ack);
            stray.seq -= 1U << 20U;
            put(stray);
            --stray.seq;
            put(stray);
        }
        put(segment);
    }

    // An acknowledgement with a timestamp from the past, twice (RFC 7323 section 5).
    void oldStamp(Connection& connection,
                  Tcp&        segment) {
        if(midwayOnce(connection, segment)) {
            Tcp stray = segment.acknowledging(segment.ack);
            stray.moveStamp(2, 0U - (1U << 20U));
            put(stray);
            stray.moveStamp(2, 0U - 1U);
            put(stray);
        }
        put(segment);
    }

    // The same in TIME-WAIT: the FIN again, behind the one that closed the connection - at once, and later, when a
    // kernel that was busy has closed too.
    void oldStampAtTheEnd(Connection& connection,
                          Tcp&        segment) {
        put(segment);
        if((segment.flags & Tcp::fin) == 0 || connection.phase != Phase::before) { return; }
        connection.phase = Phase::after;
        segment.moveStamp(2, 0U - (1U << 20U));
        put(segment);
        waiting_.push_back(
          {.at = now_ + std::chrono::milliseconds{20}, .frame = segment.together()});
        ++done_;
    }

    // A SYN-ACK that echoes a timestamp the SYN never had (RFC 7323 section 3.2), the first of each connection.
    void wrongEcho(Connection& connection,
                   Tcp&        segment) {
        if((segment.flags & Tcp::syn) != 0 && connection.phase == Phase::before) {
            connection.phase = Phase::after;
            segment.moveStamp(6, 1U << 30U);
            ++done_;
        }
        put(segment);
    }

    void reset(Connection& connection,
               Tcp&        segment) {
        if(midwayOnce(connection, segment)) {
            segment.flags = Tcp::rst;
            segment.data.clear();
            segment.options.clear();
        }
        put(segment);
    }

    // The first connection of each family refused: a reset for its SYN (RFC 9293 section 3.10.7.1).
    void refuse(Connection& connection,
                Tcp&        segment) {
        bool&      refused = refused_[segment.head[12] == std::byte{0x86} ? 1 : 0];
        bool const synAck  = (segment.flags & Tcp::syn) != 0;
        if(synAck && !refused) {
            refused          = true;
            connection.phase = Phase::after;
            ++done_;
        }
        if(connection.phase == Phase::after && synAck) {
            segment.seq   = 0;
            segment.flags = Tcp::rst | Tcp::ackFlag;
            segment.options.clear();
        }
        put(segment);
    }

    // One octet more than there was to send, on the FIN and late: its peer has closed.
    void oneMore(Connection& connection,
                 Tcp&        segment) {
        if((segment.flags & Tcp::fin) != 0 && connection.sent >= midway) {
            segment.data.push_back(std::byte{0x55});
            waiting_.push_back(
              {.at = now_ + std::chrono::milliseconds{200}, .frame = segment.together()});
            ++done_;
            return;
        }
        put(segment);
    }

    // ---- data twice ------------------------------------------------------------------------------------------------

    void dataTwice(Connection& connection,
                   Tcp&        segment) {
        put(segment);
        if(midwayOnce(connection, segment)) { put(segment); }
    }

    // The segment behind a hole twice, then the hole's.
    void dataTwiceAhead(Connection& connection,
                        Tcp&        segment) {
        if(connection.kept && !segment.data.empty()) {
            put(segment);
            put(segment);
            put(*connection.kept);
            connection.kept.reset();
        } else if(midwayOnce(connection, segment)) {
            connection.kept = segment;
        } else {
            put(segment);
        }
    }

    // ---- what it says of the data it was sent ----------------------------------------------------------------------

    // Data nobody has sent yet, acknowledged selectively (RFC 2018 section 4).
    void sackBeyond(Connection& connection,
                    Tcp&        segment) {
        if(midwayOnce(connection, segment)) {
            std::uint32_t const far = segment.ack + (1U << 28U);
            put(segment.acknowledging(segment.ack,
                                      {
                                        {far, far + 1000}
            }));
        }
        put(segment);
    }

    // A D-SACK (RFC 2883 section 4) for data that came once.
    void falseDsack(Connection& connection,
                    Tcp&        segment) {
        if(midwayOnce(connection, segment)) {
            put(segment.acknowledging(segment.ack,
                                      {
                                        {segment.ack - 1000, segment.ack}
            }));
        }
        put(segment);
    }

    // From the middle of a transfer on its acknowledgements stand still - until it has five segments behind the one
    // it says it lacks: true then, once, and false as long as they stand still.
    [[nodiscard]] bool holeOfFive(Connection& connection,
                                  Tcp const&  segment) {
        if(connection.phase == Phase::before && connection.sent >= midway
           && connection.largest != 0)
        {
            connection.phase = Phase::during;
            connection.held  = connection.acknowledged;
        }
        return connection.phase == Phase::during
            && static_cast<std::int32_t>(segment.ack - connection.held)
                 >= static_cast<std::int32_t>(6 * connection.largest);
    }

    // The five: all but the first segment of what is not acknowledged yet.
    [[nodiscard]] static Tcp::Range behindTheHole(Connection const& connection,
                                                  Tcp const&        segment) {
        return {connection.held + connection.largest, segment.ack};
    }

    // The five acknowledged selectively - the peer sends the one again (RFC 6675 section 5) - and then a D-SACK for
    // data acknowledged long before.
    void oldDsack(Connection& connection,
                  Tcp&        segment) {
        if(holeOfFive(connection, segment)) {
            std::uint32_t const held = connection.held;
            Tcp::Range const    old{held - 2000, held - 1000};
            Tcp::Range const    five = behindTheHole(connection, segment);
            put(segment.acknowledging(held, {five}));
            put(segment.acknowledging(held, {old, five}));
            connection.phase = Phase::after;
            ++done_;
        } else if(connection.phase == Phase::during) {
            segment = holding(connection, segment);
        }
        put(segment);
    }

    // The five acknowledged selectively - the peer sends the one again - and, when as much again is sent, a D-SACK for
    // data that came once. The acknowledgement that ends the repair echoes a timestamp from before it: a Linux then
    // takes the repair back and forgets it (RFC 4015), and the D-SACK is of none.
    void lateDsack(Connection& connection,
                   Tcp&        segment) {
        if(holeOfFive(connection, segment)) {
            put(segment.acknowledging(connection.held, {behindTheHole(connection, segment)}));
            segment.moveStamp(6, 0U - 10U);
            connection.phase = Phase::after;
        } else if(connection.phase == Phase::during) {
            segment = holding(connection, segment);
        } else if(connection.phase == Phase::after && connection.sent >= 2 * midway
                  && connection.held != 0)
        {
            put(segment.acknowledging(segment.ack,
                                      {
                                        {segment.ack - 1000, segment.ack}
            }));
            connection.held = 0;
            ++done_;
        }
        put(segment);
    }

    // The five acknowledged selectively, then the one it lacked - and of the five it says nothing any more, for a
    // tenth of a second (RFC 2018 section 8: reneging).
    void renege(Connection& connection,
                Tcp&        segment) {
        bool const standing = connection.until != Time{};
        if(standing && now_ >= connection.until) { connection.phase = Phase::after; }
        if(!standing && holeOfFive(connection, segment)) {
            put(segment.acknowledging(connection.held, {behindTheHole(connection, segment)}));
            connection.held += connection.largest;
            connection.until = now_ + std::chrono::milliseconds{100};
            ++done_;
            put(segment.acknowledging(connection.held));
        }
        if(connection.phase == Phase::during) { segment = holding(connection, segment); }
        put(segment);
    }

    // The segment with the acknowledgement held where it stands.
    [[nodiscard]] static Tcp holding(Connection const& connection,
                                     Tcp const&        segment) {
        Tcp changed   = segment.acknowledging(connection.held);
        changed.flags = segment.flags;
        changed.data  = segment.data;
        return changed;
    }

    // Its window shut for a second, with nothing read slower.
    void windowShut(Connection& connection,
                    Tcp&        segment) {
        if(midwayOnce(connection, segment)) { connection.until = now_ + std::chrono::seconds{1}; }
        if(now_ < connection.until) { segment.window = 0; }
        put(segment);
    }

    [[nodiscard]] Connection& connectionOf(Frame const& key) {
        auto const found = std::ranges::find(connections_, key, &Connection::key);
        return found != connections_.end() ? *found
                                           : connections_.emplace_back(Connection{.key = key});
    }

    static std::array<Deed, 22> const deeds;

    Deed                         deed_;
    Time                         now_{};
    std::vector<Waiting>         waiting_{};
    std::vector<Connection>      connections_{};
    std::array<std::uint32_t, 2> datagrams_{};   // IPv4, IPv6
    std::array<bool, 2>          refused_{};
    std::uint32_t                done_{0};
};

inline constexpr std::array<NodeFault::Deed, 22> NodeFault::deeds{
  {{.name = "ip4-header", .segment = &NodeFault::badHeader4},
   {.name = "ip6-header", .segment = &NodeFault::badHeader6},
   {.name = "tcp-checksum", .segment = &NodeFault::badTcpChecksum},
   {.name = "udp-checksum", .datagram = &NodeFault::badUdpChecksum},
   {.name = "icmp-checksum", .datagram = &NodeFault::badIcmpChecksum},
   {.name = "syn-again", .segment = &NodeFault::synAgain},
   {.name = "stray-ack", .segment = &NodeFault::strayAck},
   {.name = "old-stamp", .segment = &NodeFault::oldStamp},
   {.name = "old-stamp-at-end", .segment = &NodeFault::oldStampAtTheEnd},
   {.name = "wrong-echo", .segment = &NodeFault::wrongEcho},
   {.name = "reset", .segment = &NodeFault::reset},
   {.name = "refuse", .segment = &NodeFault::refuse},
   {.name = "one-more", .segment = &NodeFault::oneMore},
   {.name = "data-twice", .segment = &NodeFault::dataTwice},
   {.name = "data-twice-ahead", .segment = &NodeFault::dataTwiceAhead},
   {.name = "sack-beyond", .segment = &NodeFault::sackBeyond},
   {.name = "false-dsack", .segment = &NodeFault::falseDsack},
   {.name = "old-dsack", .segment = &NodeFault::oldDsack},
   {.name = "late-dsack", .segment = &NodeFault::lateDsack},
   {.name = "renege", .segment = &NodeFault::renege},
   {.name = "window-shut", .segment = &NodeFault::windowShut},
   {.name = "window-ignored", .windowOpen = true}}
};

}   // namespace NetSim
