#pragma once
// The simulation's wire: a hub whose ports are descriptors that carry whole Ethernet frames - one end of a socket
// pair each for a station's link driver, or a device somebody else opened (a TAP). What a port sends goes through
// that port's Impairment (Impairment.hpp) and then to every other port.
//
// Apart from the stations (SimNet.hpp) so that a program on a real device can put it between its link driver and
// that device: host_node's --impair-in / --impair-out. std and POSIX only; the time is the caller's.
//
// A port's impairment may be kept to some kinds of frame (select, FrameKind.hpp): the window updates of a direction
// lost and nothing else. The other frames go through the same queue and delay without the chances - loss, damage,
// doubling, holding back - and the same six values are drawn for each (Impairment::offer), so a selection changes
// the fate of the frames it leaves out and of no other.
//
// Two captures: every frame as it arrives at the far side (capture, classic pcap), and every frame a station offered
// with what the wire did to it (captureOffered, pcapng: an interface per port, the fate as each frame's comment) -
// the one that shows a frame the wire lost.
//
// The ledger: every frame the wire did something to - lost, dropped from a full queue or for its size, a bit
// flipped, doubled, held back for others to overtake, not taken by the port it was handed to, sent to a hardware
// address an ARP packet named that no other port's frames came from - with when, from which port and, for a TCP
// segment, what it was (FlowCheck::read). What a test holds a retransmission timeout against (RtoAudit.hpp): it has
// to follow something the ledger shows.
//
// A frame to such an address is handed to every port and taken by none: lost as surely as one the wire dropped. A
// station sends there when it learned a neighbour's address from a damaged answer - ARP carries no checksum of its
// own (RFC 826), and the wire's damage passes the frame check sequence - and keeps sending there while the entry
// lives (how long it may: NeighborCheck.hpp). A port's addresses are the source addresses of the frames it put on
// the wire, as it sent them; the addresses ARP named are the sender hardware addresses of the ARP packets the wire
// handed over, as they arrived. A frame to any other address nobody has is no fate of the wire's but the station's
// own doing - a cache that wrote a wrong or stale address - and stays unexplained.

#include "FlowCheck.hpp"
#include "FrameKind.hpp"
#include "Impairment.hpp"
#include "PcapFile.hpp"
#include "PcapNgFile.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <sys/socket.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace NetSim {

// What a port of the wire is made of. SocketIo: descriptors of the kernel's - one end of a socket pair that keeps
// frame boundaries, or a device somebody opened. MemoryIo (MemoryFrames.hpp): the same contract inside the
// process, without a system call.
struct SocketIo {
    static int pair(std::array<int,
                               2>& ends) {
        return ::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0, ends.data());
    }

    static auto read(int                  descriptor,
                     std::span<std::byte> into) {
        return ::read(descriptor, into.data(), into.size());
    }

    static auto write(int                        descriptor,
                      std::span<std::byte const> from) {
        return ::write(descriptor, from.data(), from.size());
    }

    static void close(int descriptor) { (void)::close(descriptor); }
};

template<typename Clock, typename Io = SocketIo>
class Wire {
public:
    using time_point = typename Clock::time_point;

    struct PortTally {
        std::uint32_t sent{};       // frames the station put on the wire
        std::uint32_t received{};   // frames handed to the station
        std::uint32_t refused{};    // frames the station's end did not take: its queue was full
    };

    // What the wire did to a frame.
    enum class Fate : std::uint8_t {
        lost,
        queueDrop,
        oversize,
        corrupted,
        duplicated,
        reordered,
        refused,
        misaddressed   // to an individual hardware address an ARP packet named, no other port's frames came from
    };

    struct Entry {
        time_point  at{};
        std::size_t port{};   // the port that sent it
        Fate        fate{};
        std::optional<WireCheck::FlowCheck::Segment>
          segment{};   // a TCP segment's numbers; none: another frame
    };

    explicit Wire(std::uint64_t seed) : dice_{seed} {}

    // The fate of each frame from the bytes of a fuzzer's input (Dice).
    explicit Wire(std::span<std::byte const> script) : dice_{script} {}

    Wire(Wire const&)            = delete;
    Wire& operator=(Wire const&) = delete;

    ~Wire() {
        for(auto const& port : ports_) {
            if(port.owned && port.wireEnd >= 0) { Io::close(port.wireEnd); }
            if(port.stationEnd >= 0) { Io::close(port.stationEnd); }
        }
    }

    // A new port for a station; its number. stationEnd() of it is the descriptor the station's link driver
    // attaches to. Both ends are the wire's, and closed with it.
    [[nodiscard]] std::size_t addPort() {
        std::array<int, 2> ends{-1, -1};
        (void)Io::pair(ends);
        ports_.push_back(Port{.wireEnd = ends[0], .stationEnd = ends[1], .owned = true});
        return ports_.size() - 1;
    }

    // A descriptor that carries whole frames and is somebody else's - a TAP device - as a port. Not closed here.
    [[nodiscard]] std::size_t adoptPort(int descriptor) {
        ports_.push_back(Port{.wireEnd = descriptor, .stationEnd = -1, .owned = false});
        return ports_.size() - 1;
    }

    [[nodiscard]] int stationEnd(std::size_t port) const { return ports_[port].stationEnd; }

    // What `port` sends goes through this, from its next frame on.
    void impair(std::size_t           port,
                ImpairmentSpec const& spec) {
        ports_[port].spec = spec;
        ports_[port].egress.set(spec);
    }

    // The chances of `port`'s impairment for frames of these kinds only (FrameKind.hpp), from its next frame on; the
    // rest goes through its queue and delay untouched. Kinds that are none (`FrameKinds{}`): every frame again.
    void select(std::size_t port,
                FrameKinds  kinds) {
        ports_[port].selected = kinds;
        ports_[port].egress.set(ports_[port].spec);
    }

    [[nodiscard]] auto const& impairment(std::size_t port) const {
        return ports_[port].egress.tally();
    }

    [[nodiscard]] PortTally const& tally(std::size_t port) const { return ports_[port].tally; }

    // Every frame spoiled, doubled or held back so far, in the order the wire did it.
    [[nodiscard]] std::span<Entry const> ledger() const { return ledger_; }

    // Every frame as it arrives at the far side of the wire - after loss, with its delay - into a capture file.
    [[nodiscard]] bool capture(char const* path) { return capture_.open(path); }

    // Every frame a station puts on the wire from now on, as it sent it, with its fate as the frame's comment - the
    // words of fateText(), "passed" for one handed on as it was; one interface per port there is now, named as
    // given (the port's number where no name is).
    [[nodiscard]] bool captureOffered(char const*                       path,
                                      std::span<std::string_view const> names = {}) {
        std::vector<std::string>      numbers;
        std::vector<std::string_view> interfaces;
        numbers.reserve(ports_.size());
        for(std::size_t port = 0; port < ports_.size(); ++port) {
            numbers.push_back("port " + std::to_string(port));
            interfaces.push_back(port < names.size() ? names[port]
                                                     : std::string_view{numbers.back()});
        }
        return offered_.open(path, interfaces);
    }

    // Told of every frame the wire spoils, as the station sent it: lost, dropped from a full queue or for its size
    // (`damaged` false), or handed on with a bit flipped (true). What a capture cannot show - it has only what
    // arrived - for a test that has to tell a loss the wire made from one the stack made.
    using Spoiled = std::function<void(std::span<std::byte const> frame, bool damaged)>;

    void onSpoiled(Spoiled observer) { onSpoiled_ = std::move(observer); }

    // Told of every frame a station puts on the wire, as it sent it, with its port and the time: what a check that
    // holds a frame's fate against its sender's next steps needs beside the ledger (RtoAudit.hpp).
    using Offered
      = std::function<void(std::size_t port, std::span<std::byte const> frame, time_point at)>;

    void onOffered(Offered observer) { onOffered_ = std::move(observer); }

    // Told of every frame as the wire hands it to the other stations, with the port that sent it and the time: when
    // it arrived, against what its receiver had sent until then (RtoAudit.hpp: a segment refused as old).
    void onDelivered(Offered observer) { onDelivered_ = std::move(observer); }

    // A fault the test makes itself, where and when it chooses: shown every frame a station sends, with the number
    // of its port, before that port's impairment - it may change the frame's bytes (not its length). The wire's
    // dice see nothing of it, so a run with it is the same run up to the frame it changes.
    using Tamper = std::function<void(std::size_t port, std::span<std::byte> frame)>;

    void tamper(Tamper hook) { tamper_ = std::move(hook); }

    // Frames taken from a station or handed to one, so far: a pass that leaves it as it was moved nothing.
    [[nodiscard]] std::uint64_t moved() const { return moved_; }

    // Nothing is under way.
    [[nodiscard]] bool quiet() const {
        for(auto const& port : ports_) {
            if(port.egress.inFlight() != 0) { return false; }
        }
        return true;
    }

    // One pass: what the stations have written goes onto the wire, what has arrived by `now` is handed over.
    void pass(time_point now) {
        for(std::size_t port = 0; port < ports_.size(); ++port) {
            auto& from = ports_[port];
            for(;;) {
                auto const count = Io::read(from.wireEnd, std::span<std::byte>{buffer_});
                if(count <= 0) { break; }
                ++from.tally.sent;
                ++moved_;
                if(tamper_) {
                    tamper_(port,
                            std::span<std::byte>{buffer_}.first(static_cast<std::size_t>(count)));
                }
                auto const frame
                  = std::span<std::byte const>{buffer_}.first(static_cast<std::size_t>(count));
                learnSource(port, frame);
                bool const nobodys = addressedToNobody(port, frame);
                if(onOffered_) { onOffered_(port, frame, now); }
                bool const chosen
                  = from.selected.bits == 0 || from.classifier.of(frame).meets(from.selected);
                if(from.selected.bits != 0) {
                    from.egress.set(chosen ? from.spec : withoutChances(from.spec));
                }
                auto const before = from.egress.tally();
                from.egress.offer(frame, now, dice_);
                record(frame, port, now, before, from.egress.tally(), nobodys);
                if(onSpoiled_) { tellSpoiled(frame, before, from.egress.tally()); }
                if(offered_.isOpen()) {
                    offered_.frame(
                      port,
                      frame,
                      std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()),
                      fateText(before, from.egress.tally(), chosen, nobodys));
                }
            }
        }
        if(!scriptEndedAt_ && dice_.exhausted()) { scriptEndedAt_ = now; }
        auto const stamp
          = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch());
        for(std::size_t port = 0; port < ports_.size(); ++port) {
            auto& from = ports_[port];
            from.egress.deliver(now, [&](std::span<std::byte const> frame) {
                capture_.frame(frame, stamp);
                learnNamed(frame);
                if(onDelivered_) { onDelivered_(port, frame, now); }
                for(auto& to : ports_) {
                    if(&to == &from) { continue; }
                    auto const written = Io::write(to.wireEnd, frame);
                    ++moved_;
                    if(written == static_cast<ssize_t>(frame.size())) {
                        ++to.tally.received;
                    } else {
                        ++to.tally.refused;
                        note(frame, port, now, Fate::refused);
                    }
                }
            });
        }
    }

    void flush() {
        capture_.flush();
        offered_.flush();
    }

    // What the wire did to a frame, from the tally of its port before and after it was offered: "passed", or what
    // befell it - dropped (the loss chance), queue-dropped, too-long, corrupted, duplicated, delayed (held back for
    // others to overtake), misaddressed (to an address ARP named that no other port's frames came from),
    // comma-separated; ", unselected" behind a frame the port's selection left out.
    [[nodiscard]] static std::string fateText(typename Impairment<Clock>::Tally const& before,
                                              typename Impairment<Clock>::Tally const& after,
                                              bool                                     chosen,
                                              bool misaddressed = false) {
        std::string text;
        auto const  add = [&](std::uint32_t was, std::uint32_t is, std::string_view word) {
            if(was == is) { return; }
            if(!text.empty()) { text += ','; }
            text += word;
        };
        add(before.lost, after.lost, "dropped");
        add(before.queueDrops, after.queueDrops, "queue-dropped");
        add(before.oversize, after.oversize, "too-long");
        add(before.corrupted, after.corrupted, "corrupted");
        add(before.duplicated, after.duplicated, "duplicated");
        add(before.reordered, after.reordered, "delayed");
        if(misaddressed) {
            if(!text.empty()) { text += ','; }
            text += "misaddressed";
        }
        if(text.empty()) { text = "passed"; }
        if(!chosen) { text += ", unselected"; }
        return text;
    }

    // With a scripted wire: when the script ran out - from then on the wire is clean. Nothing while it has not
    // (and never on a seeded wire).
    [[nodiscard]] std::optional<time_point> scriptEndedAt() const { return scriptEndedAt_; }

private:
    using Tally = typename Impairment<Clock>::Tally;

    // The spec without its chances: what a frame the port's selection leaves out goes through.
    [[nodiscard]] static ImpairmentSpec withoutChances(ImpairmentSpec spec) {
        spec.loss      = Chance::never();
        spec.corrupt   = Chance::never();
        spec.duplicate = Chance::never();
        spec.reorder   = Chance::never();
        return spec;
    }

    // Into the ledger, by what the port's tally says the impairment did to the frame: a frame lost is that alone, a
    // frame handed on may be damaged, doubled and held back at once - and, sent to an address nobody's (`nobodys`),
    // is taken by no port all the same.
    void record(std::span<std::byte const> frame,
                std::size_t                port,
                time_point                 now,
                Tally const&               before,
                Tally const&               after,
                bool                       nobodys) {
        bool const gone = after.lost != before.lost || after.queueDrops != before.queueDrops
                       || after.oversize != before.oversize;
        if(after.lost != before.lost) { note(frame, port, now, Fate::lost); }
        if(after.queueDrops != before.queueDrops) { note(frame, port, now, Fate::queueDrop); }
        if(after.oversize != before.oversize) { note(frame, port, now, Fate::oversize); }
        if(after.corrupted != before.corrupted) { note(frame, port, now, Fate::corrupted); }
        if(after.duplicated != before.duplicated) { note(frame, port, now, Fate::duplicated); }
        if(after.reordered != before.reordered) { note(frame, port, now, Fate::reordered); }
        if(nobodys && !gone) { note(frame, port, now, Fate::misaddressed); }
    }

    using HardwareAddress = std::array<std::byte, 6>;

    // A port's own address: the source of a frame it sent, an individual one (the first octet's low bit clear, IEEE
    // 802 - a group address is nobody's source).
    void learnSource(std::size_t                port,
                     std::span<std::byte const> frame) {
        if(frame.size() < 14 || (frame[6] & std::byte{1}) != std::byte{0}) { return; }
        HardwareAddress source{};
        std::ranges::copy(frame.subspan(6, 6), source.begin());
        auto& sources = ports_[port].sources;
        if(std::ranges::find(sources, source) == sources.end()) { sources.push_back(source); }
    }

    // An address an ARP packet handed over named as its sender's (RFC 826 over Ethernet and IPv4: EtherType 0x0806,
    // hardware type 1, protocol 0x0800, lengths 6 and 4; the sender hardware address at octet 8 of the packet).
    void learnNamed(std::span<std::byte const> frame) {
        constexpr std::size_t arp = 14;
        constexpr std::array  shape{std::byte{0x08},
                                    std::byte{0x06},
                                    std::byte{0x00},
                                    std::byte{0x01},
                                    std::byte{0x08},
                                    std::byte{0x00},
                                    std::byte{0x06},
                                    std::byte{0x04}};
        if(frame.size() < arp + 14 || !std::ranges::equal(frame.subspan(12, shape.size()), shape)) {
            return;
        }
        HardwareAddress sender{};
        std::ranges::copy(frame.subspan(arp + 8, 6), sender.begin());
        if(std::ranges::find(named_, sender) == named_.end()) { named_.push_back(sender); }
    }

    // A frame to an individual address an ARP packet named and no port but its sender has sent from: every other
    // port is handed it, and none takes it.
    [[nodiscard]] bool addressedToNobody(std::size_t                sender,
                                         std::span<std::byte const> frame) const {
        if(frame.size() < 14 || (frame[0] & std::byte{1}) != std::byte{0}) { return false; }
        HardwareAddress destination{};
        std::ranges::copy(frame.first(6), destination.begin());
        if(std::ranges::find(named_, destination) == named_.end()) { return false; }
        for(std::size_t port = 0; port < ports_.size(); ++port) {
            if(port != sender
               && std::ranges::find(ports_[port].sources, destination)
                    != ports_[port].sources.end())
            {
                return false;
            }
        }
        return true;
    }

    void note(std::span<std::byte const> frame,
              std::size_t                port,
              time_point                 now,
              Fate                       fate) {
        ledger_.push_back(Entry{.at      = now,
                                .port    = port,
                                .fate    = fate,
                                .segment = WireCheck::FlowCheck::read(frame)});
    }

    void tellSpoiled(std::span<std::byte const> frame,
                     Tally const&               before,
                     Tally const&               after) const {
        if(after.lost != before.lost || after.queueDrops != before.queueDrops
           || after.oversize != before.oversize)
        {
            onSpoiled_(frame, false);
        } else if(after.corrupted != before.corrupted) {
            onSpoiled_(frame, true);
        }
    }

    struct Port {
        int               wireEnd{-1};
        int               stationEnd{-1};
        bool              owned{false};
        Impairment<Clock> egress{};
        ImpairmentSpec    spec{};       // what impair() asked for
        FrameKinds        selected{};   // none: every frame
        FrameClassifier   classifier{};
        PortTally         tally{};
        // The source addresses of the frames it sent (learnSource).
        std::vector<std::array<std::byte, 6>> sources{};
    };

    Dice                      dice_;
    std::uint64_t             moved_{0};
    std::vector<Port>         ports_{};
    PcapFile                  capture_{};
    PcapNgFile                offered_{};
    std::optional<time_point> scriptEndedAt_{};
    Spoiled                   onSpoiled_{};
    Offered                   onOffered_{};
    Offered                   onDelivered_{};
    std::vector<Entry>        ledger_{};
    std::vector<HardwareAddress>
           named_{};   // the sender hardware addresses of the ARP packets handed over
    Tamper tamper_{};
    std::array<std::byte, 2048> buffer_{};
};

}   // namespace NetSim
