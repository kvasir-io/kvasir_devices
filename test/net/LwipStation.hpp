#pragma once
// LwipStation: lwIP 2.2.1 as a station of the simulation's wire (SimWire.hpp) - a TCP/IP stack that is not ours, on
// the same seeded wire and the same clock as our stations, so that our stack meets peer behaviour it never produces
// itself: acknowledgements delayed up to 250 ms (lwIP's fast timer), out-of-order data thrown away after SACK blocks
// reported it (tcp_in.c, tcp_receive: TCP_OOSEQ_PBUFS_LIMIT; tcp.c, tcp_slowtmr: TCP_OOSEQ_TIMEOUT), keepalives at
// SND.NXT - 1 (tcp_out.c, tcp_keepalive), its own congestion control and timers. Deterministic like the rest of the
// simulation: lwIP's clock is the run's (sys_now), its random numbers and initial sequence numbers come from the
// run's seed (lwip/kvasir_lwip_port.h).
//
// lwIP without an operating system (NO_SYS, lwip/lwipopts.h): the raw API, called from the simulation's loop - pass()
// takes the frames the wire handed to the station's port, gives them to lwIP, and runs lwIP's timers. lwIP keeps all
// of its state in globals: one station a process, and a run that wants a fresh lwIP runs in a process of its own
// (test_sim_lwip forks for each). Every frame lwIP sends is held against WireCheck (what a host may send) as it leaves;
// what it does wrong there is lwIP's, kept apart from our stack's findings (wireFinding()).
//
// The applications are lwIP's raw API: LwipClient connects, sends a stream, reads what comes back and closes; LwipEcho
// listens and sends back what it receives. Both check every byte against the stream of the run's seed (streamByte).

#include "MemoryFrames.hpp"
#include "SimTransfer.hpp"
#include "WireCheck.hpp"
#include "lwip/err.h"
#include "lwip/etharp.h"
#include "lwip/ethip6.h"
#include "lwip/init.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/priv/tcp_priv.h"
#include "lwip/stats.h"
#include "lwip/tcp.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace NetSim {

// What lwIP did that a run asks about: from lwip_stats and from the frames it sent.
struct LwipCounts {
    std::uint32_t tcpDropped{};   // segments lwIP dropped (no connection, a bad one, an old one)
    std::uint32_t tcpMemoryErrors{};   // segments or pbufs it had no memory for
    std::uint32_t noPbuf{};   // frames the station had no pbuf for: dropped before lwIP saw them
    std::uint32_t retransmissions{};   // segments it sent again (sequence space it had sent before)
    std::uint32_t keepalives{};        // zero-length segments at SND.NXT - 1 (tcp_keepalive)
    std::uint32_t
      ooseqDiscards{};   // out-of-order queues cut at the limit: reneging, where SACK reported them
    // Acknowledgements lwIP owed and did not send: its fast timer cleared TF_ACK_DELAY and sent nothing, or
    // TF_ACK_NOW stayed set after a pass - Nagle's test in tcp_output stopped both.
    std::uint32_t acksSwallowed{};
};

template<typename Io>
class LwipStation {
public:
    static constexpr std::array<std::uint8_t, 6> mac{0x02, 0x00, 0x00, 0x00, 0x00, 0x0c};
    static constexpr std::array<std::uint8_t, 4> ipv4{192, 0, 2, 30};

    // On a new port of `wire`; lwIP's random numbers from `seed`. `ooseqPbufs`: how many pbufs a connection keeps out
    // of order (none past that, SACKed or not); 0xFFFF: as many as there is memory for.
    LwipStation(Wire<FuzzClock,
                     Io>&     wire,
                std::uint64_t seed,
                std::uint16_t ooseqPbufs = 0xFFFF)
      : port{wire.addPort()}
      , end_{wire.stationEnd(port)} {
        kvasir_lwip_random_state
          = static_cast<std::uint32_t>(seed * 0x9E3779B97F4A7C15ULL >> 32U) | 1U;
        kvasir_lwip_ooseq_pbufs = ooseqPbufs;
        tick();
        lwip_init();
        ip4_addr_t address{};
        ip4_addr_t mask{};
        ip4_addr_t gateway{};
        std::memcpy(&address.addr, ipv4.data(), 4);
        std::memcpy(&mask.addr, std::array<std::uint8_t, 4>{255, 255, 255, 0}.data(), 4);
        (void)
          netif_add(&netif_, &address, &mask, &gateway, this, &LwipStation::init, &ethernet_input);
        netif_create_ip6_linklocal_address(&netif_, 1);
        netif_set_default(&netif_);
        netif_set_up(&netif_);
        netif_set_link_up(&netif_);
    }

    LwipStation(LwipStation const&)            = delete;
    LwipStation& operator=(LwipStation const&) = delete;
    ~LwipStation()                             = default;

    std::size_t port;

    // One pass: lwIP's clock to the run's, every frame the wire handed to the station into lwIP (at most `batch`),
    // then lwIP's timers.
    void pass(std::size_t batch = 64) {
        tick();
        std::array<std::byte, 2048> frame{};
        for(std::size_t i = 0; i < batch; ++i) {
            auto const got = Io::read(end_, frame);
            if(got <= 0) { break; }
            auto const  length = static_cast<std::uint16_t>(got);
            pbuf* const packet = pbuf_alloc(PBUF_RAW, length, PBUF_POOL);
            if(packet == nullptr) {
                ++counts_.noPbuf;
                continue;
            }
            (void)pbuf_take(packet, frame.data(), length);
            auto const repeat = repeatedSyn(std::span<std::byte const>{frame}.first(length));
            if(netif_.input(packet, &netif_) != ERR_OK) { (void)pbuf_free(packet); }
            if(repeat) { tsRecentKept_ = tsRecentKept_ || keptTsRecent(*repeat); }
        }
        // Which connections hold an acknowledgement back now: before the timers, whose fast one sends it.
        std::vector<std::uint32_t> owing;
        for(tcp_pcb const* pcb = tcp_active_pcbs; pcb != nullptr; pcb = pcb->next) {
            if((pcb->flags & TF_ACK_DELAY) != 0) {
                owing.push_back(keyOf(*pcb));
                heldAt_[keyOf(*pcb)] = FuzzClock::now();
            }
        }
        sentInTimers_.clear();
        timers_ = true;
        sys_check_timeouts();
        timers_ = false;
        // lwIP's fast timer sends a delayed acknowledgement with tcp_output (tcp.c, tcp_fasttmr) and clears
        // TF_ACK_DELAY | TF_ACK_NOW after it, sent or not. tcp_output sends no empty ACK when there is unsent data
        // the window takes but Nagle holds back - one small segment behind unacknowledged data (tcp_out.c,
        // tcp_output: the tcp_do_output_nagle break; the TF_ACK_NOW shortcuts only test for no data or no window):
        // the acknowledgement is lost, and the peer's data waits for its retransmission timer.
        // The same test stops an acknowledgement owed at once (TF_ACK_NOW: a segment out of order, the second full
        // one): tcp_output leaves the flag set and sends nothing (tcp_out.c, output_done clears TF_NAGLEMEMERR only),
        // until data or a timer sends something.
        for(tcp_pcb const* pcb = tcp_active_pcbs; pcb != nullptr; pcb = pcb->next) {
            auto const key  = keyOf(*pcb);
            bool const lost = (pcb->flags & TF_ACK_DELAY) == 0 && std::ranges::contains(owing, key)
                           && !std::ranges::contains(sentInTimers_, key);
            if((lost || (pcb->flags & TF_ACK_NOW) != 0) && !std::ranges::contains(swallowed_, key))
            {
                ++counts_.acksSwallowed;
                swallowed_.push_back(key);
            }
            if(pcb->unacked != nullptr && pcb->keep_cnt_sent != 0) { probedBesideData_ = true; }
            if(pcb->persist_backoff != 0 && pcb->unsent != nullptr
               && lwip_ntohl(pcb->unsent->tcphdr->seqno) != pcb->lastack)
            {
                persistPastUna_ = true;
            }
        }
    }

    // The station's IPv4 address, and its link-local IPv6 address, as our stack writes them.
    [[nodiscard]] static Kvasir::Net::IpAddr address4() {
        Kvasir::Net::IpAddr address{};
        address.family = Kvasir::Net::IpFamily::v4;
        for(std::size_t i = 0; i < 4; ++i) { address.bytes[i] = std::byte{ipv4[i]}; }
        return address;
    }

    [[nodiscard]] Kvasir::Net::IpAddr address6() const {
        Kvasir::Net::IpAddr address{};
        address.family = Kvasir::Net::IpFamily::v6;
        std::memcpy(address.bytes.data(), netif_ip6_addr(&netif_, 0)->addr, 16);
        return address;
    }

    // The link-local address has passed duplicate address detection (lwIP sends nothing from it before).
    [[nodiscard]] bool address6Valid() const {
        return ip6_addr_isvalid(netif_ip6_addr_state(&netif_, 0)) != 0;
    }

    [[nodiscard]] netif& interface() { return netif_; }

    // The first frame lwIP sent that WireCheck refused, and the rule it broke.
    [[nodiscard]] std::optional<std::string> const& wireFinding() const { return finding_; }

    // A station of the wire, by its hardware address: lwIP's unicast frames are to go to one of them.
    void knows(WireCheck::Mac const& station) { stations_.push_back(station); }

    // lwIP sent a unicast frame to a hardware address no station has: it took a damaged address resolution answer
    // (a flipped bit the wire let through) and keeps it - lwIP's ARP entry lives ARP_MAXAGE, five minutes
    // (etharp.c), and nothing asks again before; RFC 1122 section 2.3.2.1 leaves the check of an entry in use to
    // the host. Until then no frame of lwIP's reaches that station.
    [[nodiscard]] bool strayed() const { return strayed_; }

    // lwIP sent keepalives while data of its own was unacknowledged: its slow timer probes a connection idle for
    // keep_idle whatever is in flight and aborts it after keep_cnt probes without an answer (tcp.c, tcp_slowtmr), where
    // RFC 1122 section 4.2.3.6 probes a connection that is otherwise idle and takes no probe's silence for a dead
    // connection; Linux does not probe while it has data out (tcp_timer.c, tcp_keepalive_timer). With lwIP's last
    // segment lost the probe at SND.NXT - 1 lies beyond our RCV.NXT, a segment without data that we do not answer -
    // an ACK for a segment in the window but not at its left edge is a MAY (RFC 9293 section 3.10.7.4, the seventh
    // step, MAY-13), and Linux sends none either (tcp_input.c, tcp_data_queue) - and lwIP gives up before its
    // backed-off retransmission gets through.
    [[nodiscard]] bool probedBesideData() const { return probedBesideData_; }

    // lwIP's persist timer ran with the head of its unsent queue past SND.UNA: lwIP sends nothing and gives up on
    // nothing until our window opens past that head. The chain, in lwIP 2.2.1: a fast retransmission puts the segment
    // at SND.UNA back on the unsent queue, in order (tcp_out.c, tcp_rexmit); bigger than the window we offer, it does
    // not leave - tcp_output sends no segment past the window and cuts none to it (tcp_out.c, tcp_output: "Handle the
    // current segment not fitting within the window"), where Linux cuts a retransmission to the window (tcp_output.c,
    // __tcp_retransmit_skb). The retransmission timer then puts the segments still unacknowledged, numbered after it,
    // in front of it (tcp_rexmit_rto_prepare: "concatenate unsent queue after unacked queue"), and with nothing in
    // flight tcp_output starts the persist timer. That cuts the head to the window (tcp.c, tcp_slowtmr:
    // tcp_split_unsent_seg) and calls tcp_output, which sends nothing and returns ERR_OK: the timer stays in its slot,
    // counts no probe (persist_probe moves in tcp_zero_window_probe only, for a window of zero) and keeps the
    // retransmission timer (rtime) stopped. Our window does not open: lwIP's acknowledgements are numbered SND.NXT
    // (tcp_send_empty_ack), past the right edge it overran when our acknowledgement came in a retransmission of ours
    // numbered before SND.WL1 (RFC 9293 section 3.10.7.4; tcp_in.c, tcp_receive), and are refused (the same section;
    // Linux's tcp_sequence) - Linux numbers such an acknowledgement at the window's end (tcp_output.c,
    // tcp_acceptable_seq) - so our echo never learns that its data arrived, and has no room to read more.
    [[nodiscard]] bool persistPastUna() const { return persistPastUna_; }

    // lwIP took a SYN of ours again on a synchronized connection - our SYN-ACK repeated because its acknowledgement
    // was lost - and kept TS.Recent where it was, where RFC 7323 section 4.3 rule (2) has the segment's TSval become
    // TS.Recent (SEG.TSval >= TS.Recent and SEG.SEQ <= Last.ACK.sent; Appendix H (f)(1) names the retransmission
    // after a lost <ACK>). lwIP 2.2.1's tcp_process answers a SYN outside SYN-SENT and SYN-RECEIVED and returns
    // (tcp_in.c: "Cope with new connection attempt after remote end crashed") before tcp_parseopt, the only place
    // that writes ts_recent. Its acknowledgements then echo the first SYN-ACK's TSval, and an RTT sample our end
    // takes from that TSecr spans every retransmission of the SYN-ACK (RFC 7323 section 4.1 allows it). Appendix D,
    // the event processing, saves the TSval before the acceptability test and echoes it in the acknowledgement of the
    // unacceptable segment; only section 5.3 lists the window check (R2) before the timestamp's record (R3). Linux
    // v6.12 does as lwIP: tcp_validate_incoming answers a SYN with a challenge ACK and drops it (step 4, RFC 5961
    // section 4.2) before tcp_ack's tcp_replace_ts_recent (net/ipv4/tcp_input.c).
    [[nodiscard]] bool tsRecentKept() const { return tsRecentKept_; }

    [[nodiscard]] LwipCounts counts() const {
        LwipCounts counts      = counts_;
        counts.tcpDropped      = lwip_stats.tcp.drop;
        counts.tcpMemoryErrors = lwip_stats.tcp.memerr;
        counts.ooseqDiscards   = kvasir_lwip_ooseq_discards;
        return counts;
    }

    // What lwIP dropped that the wire delivered: for RtoAudit, a stall of the peer's (RtoAudit::passBeside).
    [[nodiscard]] std::uint64_t stalls() const {
        auto const counted = counts();
        return std::uint64_t{counted.tcpDropped} + counted.tcpMemoryErrors + counted.noPbuf
             + counted.ooseqDiscards;
    }

    // Whether lwIP held a delayed acknowledgement (TF_ACK_DELAY, sent by tcp_fasttmr) for the connection whose ports
    // are these on our side - `ourPort` ours, `lwipPort` lwIP's - now, or `within` ago: one it sent since may still
    // be on the wire; or dropped one and has sent no acknowledgement since (LwipCounts::acksSwallowed), or sent the
    // first one since `within` ago.
    [[nodiscard]] bool heldAck(std::uint16_t             ourPort,
                               std::uint16_t             lwipPort,
                               std::chrono::milliseconds within) const {
        auto const key  = (std::uint32_t{lwipPort} << 16U) | ourPort;
        auto const held = heldAt_.find(key);
        return (held != heldAt_.end() && FuzzClock::now() - held->second <= within)
            || std::ranges::contains(swallowed_, key);
    }

    // The connections whose acknowledgement lwIP dropped and has not sent since: their ports, lwIP's in the upper half.
    [[nodiscard]] std::vector<std::uint32_t> const& owedAcks() const { return swallowed_; }

    // No connection is left but in TIME-WAIT (lwIP keeps that for two minutes: 2 x TCP_MSL).
    [[nodiscard]] static bool settled() { return tcp_active_pcbs == nullptr; }

    // How the run's time reads on lwIP's clock.
    static void tick() {
        kvasir_lwip_now_ms = static_cast<std::uint32_t>(
          std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now().time_since_epoch())
            .count());
    }

private:
    static err_t init(netif* interface) {
        interface->hwaddr_len = 6;
        std::memcpy(interface->hwaddr, mac.data(), mac.size());
        interface->mtu  = 1500;
        interface->mtu6 = 1500;
        interface->flags
          = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET | NETIF_FLAG_MLD6;
        interface->output     = &etharp_output;
        interface->output_ip6 = &ethip6_output;
        interface->linkoutput = &LwipStation::send;
        interface->name[0]    = 'l';
        interface->name[1]    = 'w';
        return ERR_OK;
    }

    static err_t send(netif*      interface,
                      pbuf* const packet) {
        auto&                       self = *static_cast<LwipStation*>(interface->state);
        std::array<std::byte, 2048> frame{};
        auto const                  length
          = pbuf_copy_partial(packet, frame.data(), static_cast<std::uint16_t>(frame.size()), 0);
        auto const bytes = std::span<std::byte const>{frame}.first(length);
        self.note(bytes);
        (void)Io::write(self.end_, bytes);
        return ERR_OK;
    }

    // Each frame lwIP sends: WireCheck's verdict, and what it was (a retransmission, a keepalive).
    void note(std::span<std::byte const> bytes) {
        if(!finding_) {
            if(auto const rule = WireCheck::broken(bytes, mac)) { finding_ = std::string{*rule}; }
        }
        // A unicast destination (group bit clear, IEEE 802.3 clause 3.2.3) no station has.
        if(bytes.size() >= 6 && (std::to_integer<unsigned>(bytes[0]) & 1U) == 0
           && std::ranges::none_of(
             stations_,
             [&](WireCheck::Mac const& station) {
                 return std::ranges::equal(station, bytes.first(6), {}, {}, [](std::byte octet) {
                     return std::to_integer<std::uint8_t>(octet);
                 });
             }))
        {
            strayed_ = true;
        }
        auto const segment = WireCheck::FlowCheck::read(bytes);
        if(!segment) { return; }
        auto const key = (std::uint32_t{segment->sourcePort} << 16U) | segment->destinationPort;
        if(timers_) { sentInTimers_.push_back(key); }
        // An acknowledgement on the wire at last: the one lost is owed no more - held back until now, and on the wire
        // for a trip (heldAck's `within`): a retransmission of lwIP's that carries it can arrive after our timer ran
        // out.
        if(segment->ackFlag && std::erase(swallowed_, key) != 0) {
            heldAt_[key] = FuzzClock::now();
        }
        auto const span = segment->span();
        if(segment->syn) { highest_.erase(key); }
        auto const known = highest_.find(key);
        if(span == 0) {
            // tcp_keepalive: no data, one octet below what it sent last.
            if(known != highest_.end() && segment->seq + 1 == known->second && !segment->rst) {
                ++counts_.keepalives;
            }
            return;
        }
        auto const end = segment->seq + span;
        if(known == highest_.end()) {
            highest_[key] = end;
            return;
        }
        if(static_cast<std::int32_t>(segment->seq - known->second) < 0) {
            ++counts_.retransmissions;
        }
        if(static_cast<std::int32_t>(end - known->second) > 0) { known->second = end; }
    }

    int                         end_;
    netif                       netif_{};
    std::optional<std::string>  finding_{};
    std::vector<WireCheck::Mac> stations_{};
    bool                        probedBesideData_{false};
    bool                        strayed_{false};
    bool                        persistPastUna_{false};
    bool                        tsRecentKept_{false};
    LwipCounts                  counts_{};
    std::map<std::uint32_t, std::uint32_t>
      highest_{};   // the end of what each flow sent, by its ports
    std::map<std::uint32_t, FuzzClock::time_point>
         heldAt_{};        // when each connection last held an ACK back
    bool timers_{false};   // within sys_check_timeouts
    std::vector<std::uint32_t>
      sentInTimers_{};   // connections that sent a segment in this pass's timers
    std::vector<std::uint32_t>
      swallowed_{};   // connections whose delayed ACK lwIP dropped, none sent since

    [[nodiscard]] static std::uint32_t keyOf(tcp_pcb const& pcb) {
        return (std::uint32_t{pcb.local_port} << 16U) | pcb.remote_port;
    }

    // A SYN to lwIP whose TSval RFC 7323 section 4.3 rule (2) makes TS.Recent, on a connection lwIP holds
    // synchronized (tsRecentKept): the connection, by lwIP's ports, and the TSval.
    struct RepeatedSyn {
        std::uint32_t key;
        std::uint32_t tsVal;
    };

    [[nodiscard]] static tcp_pcb const* connection(std::uint32_t key) {
        for(tcp_pcb const* pcb = tcp_active_pcbs; pcb != nullptr; pcb = pcb->next) {
            if(keyOf(*pcb) == key) { return pcb; }
        }
        return nullptr;
    }

    // Of a frame lwIP is about to take: to its hardware address, its checksums right - what lwIP takes.
    [[nodiscard]] static std::optional<RepeatedSyn> repeatedSyn(std::span<std::byte const> bytes) {
        auto const segment = WireCheck::FlowCheck::read(bytes);
        if(!segment || !segment->syn || !segment->tsVal || !WireCheck::FlowCheck::intact(bytes)
           || !std::ranges::equal(
             bytes.first(6),
             mac,
             {},
             [](std::byte octet) { return std::to_integer<std::uint8_t>(octet); }))
        {
            return std::nullopt;
        }
        auto const     key = (std::uint32_t{segment->destinationPort} << 16U) | segment->sourcePort;
        tcp_pcb const* pcb = connection(key);
        if(pcb == nullptr || pcb->state < ESTABLISHED || (pcb->flags & TF_TIMESTAMP) == 0
           || static_cast<std::int32_t>(*segment->tsVal - pcb->ts_recent) < 0
           || static_cast<std::int32_t>(segment->seq - pcb->ts_lastacksent) > 0)
        {
            return std::nullopt;
        }
        return RepeatedSyn{.key = key, .tsVal = *segment->tsVal};
    }

    // After lwIP took it: TS.Recent is not the SYN's TSval.
    [[nodiscard]] static bool keptTsRecent(RepeatedSyn const& repeat) {
        tcp_pcb const* pcb = connection(repeat.key);
        return pcb != nullptr && pcb->ts_recent != repeat.tsVal;
    }
};

// An address of our stack's for lwIP: IPv4, or an IPv6 link-local one in the zone of lwIP's interface.
[[nodiscard]] inline ip_addr_t lwipAddress(Kvasir::Net::IpAddr const& address,
                                           netif const&               interface) {
    ip_addr_t lwip{};
    if(address.family == Kvasir::Net::IpFamily::v4) {
        IP_SET_TYPE_VAL(lwip, IPADDR_TYPE_V4);
        std::memcpy(&ip_2_ip4(&lwip)->addr, address.bytes.data(), 4);
    } else {
        IP_SET_TYPE_VAL(lwip, IPADDR_TYPE_V6);
        std::memcpy(ip_2_ip6(&lwip)->addr, address.bytes.data(), 16);
        ip6_addr_set_zone(ip_2_ip6(&lwip), static_cast<std::uint8_t>(interface.num + 1U));
    }
    return lwip;
}

// What an lwIP connection was asked to do and how far it got.
struct LwipJob {
    std::size_t toSend{0};      // octets of the stream lwIP sends
    std::size_t toReceive{0};   // octets of the stream it expects back
    // Keepalive (SOF_KEEPALIVE) with these times, none: off. lwIP sends its first probe `idle` after the last
    // segment it received, then one every `interval`; `count` unanswered ones end the connection (tcp_slowtmr).
    std::optional<std::chrono::milliseconds> keepIdle{};
    std::chrono::milliseconds                keepInterval{1000};
    std::uint32_t                            keepCount{3};
    // lwIP writes nothing before this: the connection stays idle that long after its handshake.
    std::chrono::milliseconds quietFirst{0};
};

// An lwIP client: connects, sends `toSend` octets of the stream, reads `toReceive` back, then closes - once all is
// back and the peer has closed (a reader), or once all is back (a sender that hears its echo: the peer closes after).
class LwipClient {
public:
    LwipClient(netif&           interface,
               ip_addr_t const& server,
               std::uint16_t    serverPort,
               LwipJob const&   job,
               std::uint64_t    seed)
      : job_{job}
      , seed_{seed}
      , pcb_{tcp_new_ip_type(IPADDR_TYPE_ANY)} {
        if(pcb_ == nullptr) {
            failure_ = "no pcb";
            return;
        }
        tcp_bind_netif(pcb_, &interface);
        tcp_arg(pcb_, this);
        tcp_recv(pcb_, &LwipClient::received);
        tcp_sent(pcb_, &LwipClient::sentSome);
        tcp_err(pcb_, &LwipClient::failed);
        tcp_poll(pcb_, &LwipClient::polled, 1);
        if(job_.keepIdle) {
            pcb_->so_options |= SOF_KEEPALIVE;
            pcb_->keep_idle  = static_cast<std::uint32_t>(job_.keepIdle->count());
            pcb_->keep_intvl = static_cast<std::uint32_t>(job_.keepInterval.count());
            pcb_->keep_cnt   = job_.keepCount;
        }
        if(auto const refused = tcp_connect(pcb_, &server, serverPort, &LwipClient::connected);
           refused != ERR_OK)
        {
            failure_ = "tcp_connect refused: error " + std::to_string(refused);
            // Not failed(): tcp_abort reports ERR_ABRT, as lwIP's timers do.
            tcp_err(pcb_, nullptr);
            tcp_abort(pcb_);
            pcb_ = nullptr;
        }
    }

    LwipClient(LwipClient const&)            = delete;
    LwipClient& operator=(LwipClient const&) = delete;

    ~LwipClient() {
        if(pcb_ != nullptr) {
            tcp_arg(pcb_, nullptr);
            tcp_abort(pcb_);
        }
    }

    // Writes what is due; asked every pass (lwIP calls back only on its own events).
    void service() {
        if(pcb_ == nullptr || !established_) { return; }
        if(FuzzClock::now() < establishedAt_ + job_.quietFirst) { return; }
        bool wrote = false;
        while(sent_ < job_.toSend) {
            std::array<std::byte, 1024> chunk{};
            std::size_t const           room
              = std::min({std::size_t{tcp_sndbuf(pcb_)}, chunk.size(), job_.toSend - sent_});
            if(room == 0) { break; }
            for(std::size_t i = 0; i < room; ++i) { chunk[i] = streamByte(seed_, sent_ + i); }
            if(tcp_write(pcb_, chunk.data(), static_cast<std::uint16_t>(room), TCP_WRITE_FLAG_COPY)
               != ERR_OK)
            {
                break;
            }
            sent_ += room;
            wrote = true;
        }
        if(wrote) { (void)tcp_output(pcb_); }
        bool const allBack = received_ >= job_.toReceive;
        if(allBack && !allBackAt_) { allBackAt_ = FuzzClock::now(); }
        // A reader closes after the peer; a sender once its echo is back.
        bool const done = sent_ == job_.toSend && allBack && (job_.toSend != 0 || peerClosed_);
        if(done && !closing_) {
            if(tcp_close(pcb_) == ERR_OK) {
                closing_ = true;
                tcp_arg(pcb_, nullptr);
                pcb_ = nullptr;
            }
        }
    }

    [[nodiscard]] bool exact() const {
        return closing_ && received_ == job_.toReceive && !wrongAt_;
    }

    [[nodiscard]] bool ended() const { return closing_ || failure_.has_value(); }

    [[nodiscard]] std::optional<FuzzClock::time_point> allBackAt() const { return allBackAt_; }

    [[nodiscard]] std::optional<std::string> const& failure() const { return failure_; }

    // lwIP gave the connection up by a timer of its own (ERR_ABRT: retransmissions or keepalives unanswered), not
    // reset by the peer.
    [[nodiscard]] bool aborted() const { return aborted_; }

    [[nodiscard]] std::string describe() const {
        std::string text = "lwIP sent " + std::to_string(sent_) + " of "
                         + std::to_string(job_.toSend) + ", received " + std::to_string(received_)
                         + " of " + std::to_string(job_.toReceive);
        if(wrongAt_) { text += ", FIRST WRONG BYTE at " + std::to_string(*wrongAt_); }
        if(failure_) { text += ", failed: " + *failure_; }
        return text;
    }

private:
    static err_t connected(void* arg,
                           tcp_pcb* /* pcb */,
                           err_t error) {
        auto* const self = static_cast<LwipClient*>(arg);
        if(self == nullptr) { return ERR_OK; }
        if(error != ERR_OK) {
            self->failure_ = "connect: error " + std::to_string(error);
            return ERR_OK;
        }
        self->established_   = true;
        self->establishedAt_ = FuzzClock::now();
        self->service();
        return ERR_OK;
    }

    static err_t received(void*    arg,
                          tcp_pcb* pcb,
                          pbuf*    packet,
                          err_t /* error */) {
        auto* const self = static_cast<LwipClient*>(arg);
        if(packet == nullptr) {
            if(self != nullptr) {
                self->peerClosed_ = true;
                self->service();
            }
            return ERR_OK;
        }
        if(self != nullptr) {
            for(pbuf const* part = packet; part != nullptr; part = part->next) {
                auto const* const bytes = static_cast<std::byte const*>(part->payload);
                for(std::size_t i = 0; i < part->len; ++i) {
                    if(self->received_ >= self->job_.toReceive
                       || bytes[i] != streamByte(self->seed_, self->received_))
                    {
                        if(!self->wrongAt_) { self->wrongAt_ = self->received_; }
                    }
                    ++self->received_;
                }
            }
        }
        tcp_recved(pcb, packet->tot_len);
        (void)pbuf_free(packet);
        if(self != nullptr) { self->service(); }
        return ERR_OK;
    }

    static err_t sentSome(void* arg,
                          tcp_pcb* /* pcb */,
                          std::uint16_t /* length */) {
        if(auto* const self = static_cast<LwipClient*>(arg)) { self->service(); }
        return ERR_OK;
    }

    static err_t polled(void* arg,
                        tcp_pcb* /* pcb */) {
        if(auto* const self = static_cast<LwipClient*>(arg)) { self->service(); }
        return ERR_OK;
    }

    // The pcb is gone (lwIP freed it): a reset, a timeout, keepalives unanswered.
    static void failed(void* arg,
                       err_t error) {
        auto* const self = static_cast<LwipClient*>(arg);
        if(self == nullptr) { return; }
        self->pcb_     = nullptr;
        self->aborted_ = error == ERR_ABRT;
        self->failure_ = error == ERR_ABRT
                         ? "aborted (a timer: retransmissions or keepalives unanswered)"
                       : error == ERR_RST ? "reset by the peer"
                                          : "error " + std::to_string(error);
    }

    LwipJob                              job_;
    std::uint64_t                        seed_;
    tcp_pcb*                             pcb_;
    bool                                 established_{false};
    FuzzClock::time_point                establishedAt_{};
    bool                                 peerClosed_{false};
    bool                                 closing_{false};
    std::size_t                          sent_{0};
    std::size_t                          received_{0};
    std::optional<std::size_t>           wrongAt_{};
    std::optional<FuzzClock::time_point> allBackAt_{};
    std::optional<std::string>           failure_{};
    bool                                 aborted_{false};
};

// An lwIP echo server: what a connection receives goes back; it reads only as fast as it can send (tcp_recved for
// what it wrote), and closes once the peer has closed and everything went back.
class LwipEcho {
public:
    explicit LwipEcho(std::uint16_t port) {
        tcp_pcb* const pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
        if(pcb == nullptr || tcp_bind(pcb, IP_ANY_TYPE, port) != ERR_OK) { return; }
        listener_ = tcp_listen_with_backlog(pcb, 4);
        if(listener_ == nullptr) { return; }
        tcp_arg(listener_, this);
        tcp_accept(listener_, &LwipEcho::accepted);
    }

    LwipEcho(LwipEcho const&)            = delete;
    LwipEcho& operator=(LwipEcho const&) = delete;

    ~LwipEcho() {
        for(auto& one : connections_) {
            if(one->pcb != nullptr) {
                tcp_arg(one->pcb, nullptr);
                tcp_abort(one->pcb);
            }
        }
        if(listener_ != nullptr) { (void)tcp_close(listener_); }
    }

    [[nodiscard]] bool listening() const { return listener_ != nullptr; }

    void service() {
        for(auto& one : connections_) { pump(*one); }
    }

    // Connections that ended by an error of lwIP's (a reset, a timer), not by a close.
    [[nodiscard]] std::uint32_t failures() const { return failures_; }

private:
    struct Connection {
        LwipEcho*              owner{};
        tcp_pcb*               pcb{};
        std::vector<std::byte> pending{};
        bool                   peerClosed{false};
    };

    static err_t accepted(void*    arg,
                          tcp_pcb* pcb,
                          err_t    error) {
        auto* const self = static_cast<LwipEcho*>(arg);
        if(self == nullptr || error != ERR_OK || pcb == nullptr) { return ERR_VAL; }
        auto& one = *self->connections_.emplace_back(
          std::make_unique<Connection>(Connection{.owner = self, .pcb = pcb}));
        tcp_arg(pcb, &one);
        tcp_recv(pcb, &LwipEcho::received);
        tcp_sent(pcb, &LwipEcho::sentSome);
        tcp_err(pcb, &LwipEcho::failed);
        return ERR_OK;
    }

    static err_t received(void*    arg,
                          tcp_pcb* pcb,
                          pbuf*    packet,
                          err_t /* error */) {
        auto* const one = static_cast<Connection*>(arg);
        if(packet == nullptr) {
            if(one != nullptr) {
                one->peerClosed = true;
                pump(*one);
            }
            return ERR_OK;
        }
        if(one == nullptr) {
            tcp_recved(pcb, packet->tot_len);
            (void)pbuf_free(packet);
            return ERR_OK;
        }
        for(pbuf const* part = packet; part != nullptr; part = part->next) {
            auto const* const bytes = static_cast<std::byte const*>(part->payload);
            one->pending.insert(one->pending.end(), bytes, bytes + part->len);
        }
        (void)pbuf_free(packet);
        pump(*one);
        return ERR_OK;
    }

    static err_t sentSome(void* arg,
                          tcp_pcb* /* pcb */,
                          std::uint16_t /* length */) {
        if(auto* const one = static_cast<Connection*>(arg)) { pump(*one); }
        return ERR_OK;
    }

    static void failed(void* arg,
                       err_t /* error */) {
        auto* const one = static_cast<Connection*>(arg);
        if(one == nullptr) { return; }
        one->pcb = nullptr;
        ++one->owner->failures_;
    }

    static void pump(Connection& one) {
        if(one.pcb == nullptr) { return; }
        std::size_t written = 0;
        while(written < one.pending.size()) {
            std::size_t const room = std::min(
              {std::size_t{tcp_sndbuf(one.pcb)}, std::size_t{1024}, one.pending.size() - written});
            if(room == 0) { break; }
            if(tcp_write(one.pcb,
                         one.pending.data() + written,
                         static_cast<std::uint16_t>(room),
                         TCP_WRITE_FLAG_COPY)
               != ERR_OK)
            {
                break;
            }
            written += room;
        }
        if(written != 0) {
            one.pending.erase(one.pending.begin(),
                              one.pending.begin() + static_cast<std::ptrdiff_t>(written));
            tcp_recved(one.pcb, static_cast<std::uint16_t>(written));
            (void)tcp_output(one.pcb);
        }
        if(one.peerClosed && one.pending.empty() && tcp_close(one.pcb) == ERR_OK) {
            tcp_arg(one.pcb, nullptr);
            one.pcb = nullptr;
        }
    }

    tcp_pcb*                                 listener_{nullptr};
    std::vector<std::unique_ptr<Connection>> connections_{};
    std::uint32_t                            failures_{0};
};

}   // namespace NetSim
