#pragma once
// Minimal stateful DHCPv6 client (RFC 8415). Requests a single IA_NA address and
// installs it as host->v6Dhcp. Flow:
//
//   SOLICIT (Rapid Commit) --> REPLY                 (rapid-commit servers)
//   SOLICIT --> ADVERTISE --> REQUEST --> REPLY      (two-message servers)
//   ... RENEW at T1 to keep the lease; unanswered renewals fall back to a
//   fresh SOLICIT at T2, and the address is released when the valid lifetime
//   runs out.
//
// Messages go to the All_DHCP_Relay_Agents_and_Servers multicast ff02::1:2 on
// UDP 547 from the link-local address on UDP 546; replies are unicast back to
// 546 and delivered through the normal UDP demux. Hardware-agnostic: it only
// uses a bound UdpSocket and the shared HostContext<Traits>. The wire-format
// constants live in Net/Dhcpv6Message.hpp, shared with the server.

#include "kvasir/Net/Dhcpv6Message.hpp"
#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/LeaseTimers.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Tlv.hpp"
#include "kvasir/Net/Udp.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

namespace Kvasir::Net {

// Used when the config never asks for DHCPv6 (no Config::enableDhcpv6, or set
// false) - the mirror of EmptyDhcpClient in Dhcp.hpp, selected by the same
// std::conditional_t in NetStack. The member set is exactly what call sites
// touch without an `if constexpr(wantDhcpv6)` guard: drivers and test
// harnesses clear `enabled` unconditionally (Cyw43Raw when it brings up an
// access point, NullLink/HostEnvironment because there is no server to talk
// to), so the empty type must accept that with the same no-op semantics.
struct EmptyDhcpv6Client {
    template<typename Driver>
    explicit EmptyDhcpv6Client(Driver&) {}

    [[nodiscard]] bool ready() const { return true; }

    bool enabled{true};

    void restart() {}

    template<typename TimePoint>
    void confirm(TimePoint) {}

    template<typename TimePoint>
    void service(TimePoint) {}
};

template<typename Driver>
struct Dhcpv6Client {
    using Clock      = typename Driver::Clock;
    using Traits     = typename Driver::Traits;
    using time_point = typename Clock::time_point;
    using Socket     = UdpSocketSlot<Clock, Traits>;

    static constexpr std::uint16_t clientPort = 546;
    static constexpr std::uint16_t serverPort = 547;

    static constexpr std::uint32_t iaid = 0x6b766e64;   // "kvnd"

    // RFC 8415 section 15: retransmission is randomized exponential backoff -
    // double the timeout, add a random factor - and section 7.6 names the
    // envelope for SOLICIT: SOL_TIMEOUT 1 s, SOL_MAX_RT 3600 s. What this had
    // was a raw millisecond integer doubling to a hardcoded 16 s with no
    // jitter, so a fleet that reboots together solicits in lockstep for as
    // long as the server is down - the same failure the v4 client's
    // RetryMin/RetryMax comment records. The floor is the RFC's SOL_TIMEOUT;
    // the ceiling is the v4 client's own 64 s rather than SOL_MAX_RT, because
    // an hour between attempts turns a short server outage into up to an hour
    // without an address, and this stack serves LANs where the device may be
    // the only client. Named so the trade stays tunable.
    static constexpr std::chrono::seconds retryMin{1};
    static constexpr std::chrono::seconds retryMax{64};
    // RFC 8415 section 7.6: REN_TIMEOUT, the wait before a RENEW is sent again. This client sends it again from
    // retryMin on; a T2 it takes itself gives the renewal the RFC's interval after T1 all the same, where the lease
    // allows (install, LeaseTimers.hpp).
    static constexpr std::chrono::seconds renewTimeout{10};
    // RFC 8415 section 7.6: CNF_MAX_RT and CNF_MAX_RD, the longest wait between two CONFIRMs and how long the
    // question is asked at all (CNF_TIMEOUT, a second, is the first interval: retryMin).
    static constexpr std::chrono::seconds confirmMaxInterval{4};
    static constexpr std::chrono::seconds confirmMaxDuration{10};

    Driver& drv;

    explicit Dhcpv6Client(Driver& driver) : drv{driver} {}

    enum class State { start, soliciting, requesting, bound, declining, confirming };

    State             state{State::start};
    UdpSocket<Driver> sock{};
    std::uint32_t     txid{};            // only the low 24 bits go on the wire
    bool              renewing{false};   // requesting-phase variant: RENEW vs REQUEST
    time_point        resendAt{};        // next (re)transmit
    time_point        exchangeBegan{};   // for the Elapsed Time option
    std::uint8_t      attempts{0};       // transmissions in this exchange (MRC), 255 for all beyond
    // RFC 8415 section 7.6: REQ_MAX_RC - give up on a server that does not
    // answer ten REQUESTs and solicit again. There was no such limit: the
    // escape from `requesting` was gated on `renewing`, so the REQUEST after
    // an ADVERTISE retransmitted at the maximum interval for ever.
    static constexpr std::uint8_t requestMaxRetransmits = 10;
    // RFC 8415 section 7.6: DEC_MAX_RC - a Decline is sent four times at most (DEC_TIMEOUT, a second, is the
    // first interval: retryMin).
    static constexpr std::uint8_t declineMaxTransmits = 4;
    // The address a DECLINE or a RELEASE names: the host no longer has it when the message goes out (RFC 8415
    // sections 18.2.7 and 18.2.8). And until when a freshly assigned address is tested (section 18.2.10.1).
    Ipv6Address    givenUp{};
    Instant<Clock> dadUntil{};
    std::uint8_t   probesLeft{0};   // of that test, not sent yet
    time_point     renewAt{};       // T1
    // T2. Past this point an unanswered renewal stops being retransmitted and
    // the client falls back to soliciting - see the check in `requesting`.
    Instant<Clock> rebindAt{};
    // When the valid lifetime runs out. RFC 4862 section 5.5.4: an address
    // whose valid lifetime has expired MUST NOT be used any longer. Without
    // this the device kept `v6Dhcp` for ever once the server stopped
    // answering renewals - the exact keep-an-address-that-is-no-longer-ours
    // failure the v4 client's leaseExpiresAt was added for.
    Instant<Clock>       leaseExpiresAt{};   // not set: no lease
    std::chrono::seconds retry{retryMin};
    // RFC 8415 section 14.1: "a DHCP client MUST limit the rate of DHCP messages it transmits or retransmits" -
    // and the loop it names is a client that "reverts back to the Solicit procedure, discovers the same (sole)
    // server" again and again. Here: a server that advertises and then refuses the Request (NoAddrsAvail and
    // friends), and an address that is granted, found held by another node and declined, granted again. Each
    // went back to soliciting at once, the back-off at its floor: a SOLICIT and a REQUEST every pass, thousands in
    // ten seconds. How many such exchanges ended in a row without an address that became ours: the next SOLICIT
    // waits retryMin doubled that many times, retryMax at most; an address that passes its test (or needs none)
    // starts it from the floor again.
    std::uint8_t refusals{0};
    bool         notOnLink{false};   // a server answered the CONFIRM under way with that status

    // The Server Identifier captured from an ADVERTISE/REPLY, echoed verbatim
    // in REQUEST and RENEW (RFC 8415 section 18.2.2). Stored raw: a DUID is
    // opaque (section 11.1) and is only ever copied back, never interpreted.
    struct ServerIdentifier {
        std::array<std::byte, maxDuidOctets> duid{};
        std::uint16_t                        length{0};

        [[nodiscard]] bool present() const { return length != 0; }

        [[nodiscard]] std::span<std::byte const> bytes() const {
            return std::span<std::byte const>{duid}.first(length);
        }

        // An over-long DUID is truncated, so the echoed Server Identifier can
        // never match and such a server is unusable - a documented limitation
        // (the cap is the RFC's own, so only a nonconforming server hits it).
        void assign(std::span<std::byte const> value) {
            length = static_cast<std::uint16_t>(std::min(value.size(), duid.size()));
            std::copy_n(value.begin(), length, duid.begin());
        }

        void clear() { length = 0; }
    };

    ServerIdentifier serverIdentifier{};

    [[nodiscard]] bool ready() const { return state == State::bound; }

    // runtime off-switch (the DHCPv6 *server* role must not solicit)
    bool enabled{true};

    // Forget the lease and solicit again - see DhcpClient::restart.
    //
    // A lease that is being given up is RELEASEd first (RFC 8415 section
    // 18.2.7), best effort: on a link that just went down it goes nowhere,
    // on a deliberate stop it lets the server reuse the address at once
    // instead of after the valid lifetime.
    void restart() {
        //
        // "The client MUST stop using all of the leases being released before the client begins the Release
        // message exchange process. For an address, this means the address MUST have been removed from the
        // interface" (same section). The address used to stay in the host after its RELEASE - a source of
        // ours, answered for, and with no lease timer left that would ever end it. And a lease is one while it
        // is being renewed too, not only in `bound`; what the RELEASE needs is the server's identifier.
        if(drv.host.v6HasDhcp) {
            givenUp = drv.host.v6Dhcp;
            drv.host.clearV6Dhcp();
            if(sock && serverIdentifier.present()) {
                sendMsg(Clock::now(),
                        Dhcpv6MessageType::release,
                        /*with_server*/ true,
                        /*rapid*/ false);
            }
        }
        dadUntil.clear();
        state = State::start;
        sock  = UdpSocket<Driver>{};
        serverIdentifier.clear();
        renewing = false;
        retry    = retryMin;
        refusals = 0;
        resendAt = time_point{};
        renewAt  = time_point{};
        rebindAt.clear();
        // Forget the old expiry too: it is now in the past, and the check at
        // the top of service() would otherwise restart the client on every
        // poll - the same trap DhcpClient::restart documents.
        leaseExpiresAt.clear();
    }

    // The point of attachment changed and the address was kept (a roam): is it still right for the link? RFC 8415
    // section 18.2.12: a client that "may have moved to a new link ... SHOULD initiate a Confirm/Reply message
    // exchange" - with any server, the one that granted the lease may be out of reach here. The address stays in
    // use meanwhile, and its timers run on: a renewal under way, or due while this asks, goes on afterwards. The
    // first CONFIRM waits a random part of a second (section 18.2.3: CNF_MAX_DELAY), so that the stations an
    // access point lets go do not ask together. Without an address held there is nothing to ask about: the
    // exchange under way goes to every server on the link as it is.
    void confirm(time_point now) {
        bool const renewal = state == State::requesting && renewing;
        if(!enabled || !drv.host.v6HasDhcp
           || (state != State::bound && state != State::confirming && !renewal))
        {
            return;
        }
        beginExchange(State::confirming, /*renewal*/ false, now);
        resendAt = now + firstQuestion(entropy(now));
        // confirmMaxDuration counts from the first CONFIRM the link takes (sendMsg); until then not from the
        // exchange before.
        exchangeBegan = resendAt;
        notOnLink     = false;
    }

    // NET_COLD: as DhcpClient::service - called from the RAM-resident NetStack::serviceSlow, due rarely.
    [[NET_COLD]] void service(time_point now) {
        if(!enabled) { return; }

        // The valid lifetime running out is checked HERE, before the state
        // machine, because it can run out in any state - by the time it
        // matters the client is typically in `requesting`, retransmitting
        // renewals nobody answers. The v4 client learned this the hard way:
        // testing expiry only inside `bound` made it unreachable exactly when
        // renewal had begun. At expiry the address is no longer ours (RFC 4862
        // section 5.5.4) and is dropped from the host before anything else can
        // source a packet from it.
        if(leaseExpiresAt.reached(now)) {
            NET_LOG_E("dhcpv6: lease expired - releasing address and soliciting again");
            drv.host.clearV6Dhcp();
            drv.host.dropStagedFromGoneSource();
            restart();
            return;
        }

        // RFC 8415 section 18.2.10.1: the address is not used "for any traffic" before duplicate address detection
        // has passed - and "if any of the addresses are found to be in use on the link, the client sends a
        // Decline message to the server".
        if(drv.host.v6HasDhcp && drv.host.v6DhcpTentative) {
            if(drv.host.v6DhcpConflict) {
                decline(now);
            } else if(probed(now) && dadUntil.reached(now)) {
                drv.host.v6DhcpTentative = false;
                refusals                 = 0;
                NET_LOG_D("dhcpv6: {} passed duplicate address detection", drv.host.v6Dhcp);
            }
        }

        switch(state) {
        case State::start:
            if(!drv.host.hasV6()) { return; }   // need a link-local source first
            sock = drv.openUdp(clientPort, PortClass::service);
            if(!sock) { return; }
            beginExchange(State::soliciting, /*renewal*/ false, now);
            resendAt = now + firstQuestion(entropy(now));
            break;

        case State::soliciting:
            drain(now);
            if(state == State::soliciting && now >= resendAt) {
                if(sendMsg(now,
                           Dhcpv6MessageType::solicit,
                           /*with_server*/ false,
                           /*rapid*/ true))
                {
                    NET_LOG_D("dhcpv6: solicit (xid {:#x})", txid);
                }
            }
            break;

        case State::requesting:
            drain(now);
            // Renewal starvation. The v4 client backs an unanswered renewal
            // off into a fresh broadcast DISCOVER rather than unicasting a
            // dead server for ever; here the rebind point plays that role.
            // RFC 8415 section 18.2.4: at T2 the client stops talking to the
            // granting server alone and multicasts to any server that will
            // answer. This stack has no REBIND message, so the equivalent
            // any-server recovery is a fresh SOLICIT - likewise multicast.
            // The address itself is kept until the valid lifetime runs out
            // (checked above), exactly as v4 keeps `host.ip` until
            // leaseExpiresAt.
            if(state == State::requesting && renewing && rebindAt.reached(now)) {
                NET_LOG_D("dhcpv6: renewals unanswered past T2 - soliciting again");
                serverIdentifier.clear();   // refilled by the next ADVERTISE/REPLY
                beginExchange(State::soliciting, /*renewal*/ false, now);
                break;
            }
            // REQ_MAX_RC (section 7.6): a server that advertised and then
            // never replies is abandoned for a fresh SOLICIT.
            if(state == State::requesting && !renewing && attempts >= requestMaxRetransmits
               && now >= resendAt)
            {
                NET_LOG_D("dhcpv6: {} requests unanswered - soliciting again", attempts);
                serverIdentifier.clear();
                beginExchange(State::soliciting, /*renewal*/ false, now);
                break;
            }
            if(state == State::requesting && now >= resendAt) {
                if(!sendMsg(now,
                            renewing ? Dhcpv6MessageType::renew : Dhcpv6MessageType::request,
                            /*with_server*/ true,
                            /*rapid*/ false))
                {
                    break;
                }
                if(renewing) {
                    NET_LOG_D("dhcpv6: renew (xid {:#x})", txid);
                } else {
                    NET_LOG_D("dhcpv6: request (xid {:#x})", txid);
                }
            }
            break;

        case State::bound:
            drain(now);
            if(now >= renewAt) { beginExchange(State::requesting, /*renewal*/ true, now); }
            break;

        case State::confirming:
            drain(now);
            if(state != State::confirming) { break; }
            // One NotOnLink leaves the other servers the time until the next CONFIRM would go.
            if(now - exchangeBegan >= confirmMaxDuration || (notOnLink && now >= resendAt)) {
                if(notOnLink) {
                    // Section 18.2.10.3: "only receives one or more Reply messages with the NotOnLink status":
                    // discovery. The address is not one of this link, nothing leaves from it any more.
                    NET_LOG_W("dhcpv6: {} is not right for this link - soliciting again",
                              drv.host.v6Dhcp);
                    loseAddress(now);
                } else {
                    // Section 18.2.3: with no response the client "SHOULD continue to use any leases, using the
                    // last known lifetimes".
                    NET_LOG_D("dhcpv6: confirm unanswered - the lease goes on");
                    state = State::bound;
                }
                break;
            }
            if(now >= resendAt
               && sendMsg(now, Dhcpv6MessageType::confirm, /*with_server*/ false, /*rapid*/ false))
            {
                NET_LOG_D("dhcpv6: confirm {} (xid {:#x})", drv.host.v6Dhcp, txid);
            }
            break;

        case State::declining:
            // RFC 8415 section 18.2.8: IRT DEC_TIMEOUT, MRC DEC_MAX_RC. A Reply ends it (onMessage); so does
            // the last transmission going unanswered - either way another address is asked for.
            drain(now);
            if(state == State::declining && now >= resendAt) {
                if(attempts >= declineMaxTransmits) {
                    NET_LOG_D("dhcpv6: decline unanswered - soliciting again");
                    solicitAfterRefusal(now);
                    break;
                }
                if(sendMsg(now, Dhcpv6MessageType::decline, /*with_server*/ true, /*rapid*/ false))
                {
                    if(attempts == 1) { ++drv.host.stats.dhcpv6DeclinesSent; }
                    NET_LOG_D("dhcpv6: decline {} (xid {:#x})", givenUp, txid);
                }
            }
            break;
        }
    }

private:
    // The PRF every unguessable value in this stack is drawn from: the
    // stack's key over the clock, SipHash-2-4 (Isn.hpp). The salt only
    // separates this consumer from the v4 client's, so ids the two draw in
    // the same tick do not correlate.
    [[nodiscard]] std::uint64_t entropy(time_point now) const {
        return keyedDraw(drv.host.secret, now, 0xB6D1'84A5ULL);
    }

    // A transaction id an off-path attacker cannot guess.
    //
    // This used to be the raw clock, which is exactly what an attacker who
    // watched one SOLICIT (or who can force a reboot) knows. RFC 8415 section
    // 16.1 requires a transaction id with some degree of randomness, and it is
    // the only thing tying a REPLY to our exchange - the gate between the
    // device and a forged lease - so it gets the same treatment as the v4
    // xid, DNS and SNTP: the ISN secret mixed with the clock. The shift takes
    // the mixer's top 24 bits, which is all that goes on the wire (and all
    // that on_message compares against).
    void newTxid(time_point now) { txid = static_cast<std::uint32_t>(entropy(now) >> 40); }

    // Somebody else has the address we were given: give it up at once, tell the server (section 18.2.8), and
    // ask again when that is done. The lease's timers go with the address.
    void decline(time_point now) {
        givenUp = drv.host.v6Dhcp;
        drv.host.clearV6Dhcp();
        drv.host.dropStagedFromGoneSource();
        dadUntil.clear();
        renewAt = time_point{};
        rebindAt.clear();
        leaseExpiresAt.clear();
        beginExchange(State::declining, /*renewal*/ false, now);
    }

    // Randomized exponential backoff, capped. The jitter is what stops a
    // fleet from retrying in lockstep; it comes from the same mixer as the
    // txid so it costs nothing extra. The v4 client uses a fixed +-1 s
    // because its floor is 4 s; here the floor is RetryMin = 1 s, so the
    // jitter scales with the interval instead - +-10 % of it, which is
    // exactly RFC 8415 section 15's RAND in [-0.1, +0.1].
    void scheduleRetransmit(time_point now) {
        std::chrono::seconds const most
          = state == State::confirming ? confirmMaxInterval : retryMax;
        resendAt = now + jittered(retry, now);
        retry    = (retry * 2 > most) ? most : retry * 2;
    }

    [[nodiscard]] std::chrono::milliseconds jittered(std::chrono::seconds interval,
                                                     time_point           now) const {
        auto const width = std::chrono::duration_cast<std::chrono::milliseconds>(interval) / 5;
        std::chrono::milliseconds const jitter
          = std::chrono::milliseconds{static_cast<std::int64_t>(
              entropy(now) % static_cast<std::uint64_t>(width.count() + 1))}
          - width / 2;
        return interval + jitter;
    }

    // An exchange the server ended without an address that became ours: solicit again, after the refusal
    // back-off (see `refusals`) - with the same +-10 % as every retransmission, so that a fleet refused together
    // does not come back together. The exchange itself, once its first SOLICIT is out, retransmits from retryMin.
    void solicitAfterRefusal(time_point now) {
        serverIdentifier.clear();
        beginExchange(State::soliciting, /*renewal*/ false, now);
        std::chrono::seconds wait = retryMin;
        for(std::uint8_t i = 0; i < refusals && wait < retryMax; ++i) { wait *= 2; }
        wait = std::min(wait, retryMax);
        if(wait < retryMax) { ++refusals; }
        resendAt = now + jittered(wait, now);
    }

    // Start a fresh exchange: an unguessable new transaction id, the backoff
    // back at its floor, and the first transmit due on the next service()
    // tick. Every state change that is not simply "keep retransmitting" is
    // this, and it was copied out at four of them.
    void beginExchange(State      nextState,
                       bool       renewal,
                       time_point now) {
        newTxid(now);
        retry    = retryMin;
        renewing = renewal;
        state    = nextState;
        resendAt = now;
        attempts = 0;
    }

    // ---- message construction ---------------------------------------------
    // False: not sent. One the link refused is no transmission of the exchange: it stays due, on the next pass, with
    // the interval it had, and the next free place in the ring is kept for it.
    bool sendMsg(time_point        now,
                 Dhcpv6MessageType type,
                 bool              withServer,
                 bool              rapid) {
        if(!sock) { return false; }
        std::array<std::byte, 128> storage{};
        auto const                 message = std::span<std::byte>{storage};

        // Message type, then the three-byte transaction id.
        message[dhcpv6_header::messageType] = static_cast<std::byte>(type);
        message[1]                          = static_cast<std::byte>((txid >> 16) & 0xff);
        message[2]                          = static_cast<std::byte>((txid >> 8) & 0xff);
        message[3]                          = static_cast<std::byte>(txid & 0xff);

        // The option block is written with the shared TLV writer (Tlv.hpp) -
        // the same one the server uses, so the two cannot encode a header
        // differently - and it is the writer that refuses to overflow the
        // buffer, checked once at the end.
        Dhcpv6OptionWriter options{message.subspan(dhcpv6_header::options)};

        // Client Identifier: DUID-LL (type 3) + hw-type 1 (Ethernet) + MAC.
        options.put(Dhcpv6Option::clientId, makeDuidLl(drv.host.mac));

        if(withServer && serverIdentifier.present()) {
            options.put(Dhcpv6Option::serverId, serverIdentifier.bytes());
        }

        // Elapsed Time (RFC 8415 section 21.9): hundredths of a second since
        // the first transmission of this exchange - one the link took -, 0 on the first. Relays
        // and secondary servers use it to decide whether to step in; it was
        // always zero.
        if(attempts == 0) { exchangeBegan = now; }
        {
            using Hundredths   = std::chrono::duration<std::int64_t, std::centi>;
            auto const elapsed = std::chrono::duration_cast<Hundredths>(now - exchangeBegan);
            options.putBigEndian<std::uint16_t>(
              Dhcpv6Option::elapsedTime,
              static_cast<std::uint16_t>(std::clamp<long long>(elapsed.count(), 0, 0xffff)));
        }

        if(rapid) { options.putEmpty(Dhcpv6Option::rapidCommit); }

        // Option Request (section 21.7): what else we want to be told. DNS
        // servers (23) - without asking, a DHCPv6-managed link could never
        // hand this device a resolver. Section 21.7 names the messages that carry it: a CONFIRM is none of them.
        if(type != Dhcpv6MessageType::release && type != Dhcpv6MessageType::decline
           && type != Dhcpv6MessageType::confirm)
        {
            std::array<std::byte, 2> oro{};
            storeBigEndian<std::uint16_t>(oro, 0, std::to_underlying(Dhcpv6Option::dnsServers));
            options.put(Dhcpv6Option::optionRequest, oro);
        }

        // IA_NA with our IAID and no T1/T2 hint. A RENEW and a CONFIRM name the address we hold; a RELEASE and a DECLINE
        // name the one that was given up, which the host no longer has ("The addresses to be declined MUST be
        // included in the IAs", section 18.2.8); a SOLICIT/REQUEST carries none.
        bool const givingUp
          = type == Dhcpv6MessageType::release || type == Dhcpv6MessageType::decline;
        bool const nameAddress
          = givingUp
         || ((type == Dhcpv6MessageType::renew || type == Dhcpv6MessageType::confirm)
             && drv.host.v6HasDhcp);
        if(nameAddress) {
            std::array<std::byte, ia_na::headerSize + Dhcpv6Tlv::headerSize + ia_addr::size>
                       association{};
            auto const ia = std::span<std::byte>{association};
            storeBigEndian<std::uint32_t>(ia, ia_na::iaid, iaid);
            Dhcpv6Tlv::writeHeader(ia.subspan(ia_na::options),
                                   std::to_underlying(Dhcpv6Option::iaAddr),
                                   ia_addr::size);
            auto const addr = ia.subspan(ia_na::options + Dhcpv6Tlv::headerSize);
            std::ranges::copy((givingUp ? givenUp : drv.host.v6Dhcp).bytes,
                              addr.begin() + ia_addr::address);
            options.put(Dhcpv6Option::iaNa, association);
        } else {
            std::array<std::byte, ia_na::headerSize> association{};
            storeBigEndian<std::uint32_t>(association, ia_na::iaid, iaid);
            options.put(Dhcpv6Option::iaNa, association);
        }

        if(!options.ok()) {
            scheduleRetransmit(now);
            return false;
        }
        auto const written
          = std::span<std::byte const>{message.first(dhcpv6_header::options + options.size())};
        // A RELEASE is offered once: for want of a place it is lost, and counted as that.
        if(type != Dhcpv6MessageType::release && !drv.host.placeToAsk(written.size())) {
            return false;
        }
        UdpEndpoint const to{IpAddr{Ipv6Address{"ff02::1:2"}}, serverPort};
        auto const        result = sock.sendTo(to, written);
        if(!drv.host.asked(ok(result))) { return false; }
        if(attempts != std::numeric_limits<std::uint8_t>::max()) { ++attempts; }
        scheduleRetransmit(now);
        return true;
    }

    // Whether every probe of the assigned address's test has left; sends those that have not.
    [[nodiscard]] bool probed(time_point now) {
        return drv.ndp.sendDadProbes(drv.host.v6Dhcp,
                                     probesLeft,
                                     dadUntil,
                                     dadUntil.reached(now),
                                     now + Traits::dadWait);
    }

    // ---- receive -----------------------------------------------------------
    void drain(time_point now) {
        if(!sock) { return; }
        std::array<std::byte, 512> receiveBuffer{};
        while(auto pkt = sock.receive(std::span{receiveBuffer})) {
            onMessage(pkt->data, now);
            if(state == State::bound) { return; }
        }
    }

    void onMessage(std::span<std::byte const> message,
                   time_point                 now) {
        if(message.size() < dhcpv6_header::minimumSize) { return; }
        auto const messageType
          = static_cast<Dhcpv6MessageType>(message[dhcpv6_header::messageType]);
        auto const transactionBytes
          = message.subspan(dhcpv6_header::transactionId, dhcpv6_header::transactionIdOctets);
        std::uint32_t const receivedTxid
          = (std::to_integer<std::uint32_t>(transactionBytes[0]) << 16)
          | (std::to_integer<std::uint32_t>(transactionBytes[1]) << 8)
          | std::to_integer<std::uint32_t>(transactionBytes[2]);
        if(receivedTxid != txid) { return; }   // not our transaction

        // Scan top-level options with the shared TLV cursor (Tlv.hpp) - a
        // truncated option ends iteration rather than reading past the buffer.
        // RFC 8415 section 18.2.10.1, for every IA Address of the IA whatever their order: "Update lifetimes
        // for any leases in the IA option that the client already has recorded", "Add any new leases", "Discard
        // any leases ... that have a valid lifetime of 0". One address is held here: the one we have while the
        // server lists it alive; otherwise the first other one listed alive - what a server renumbering sends
        // beside the old one withdrawn (section 18.3.4). The last IA Address used to decide alone: [new][old,
        // valid 0] took the address away and solicited again.
        struct Listed {
            Ipv6Address address{};
            Seconds32   valid{};
            bool        present{false};
        };

        bool const holding = drv.host.v6HasDhcp;
        Listed     held{};             // the address we hold, listed with a valid lifetime
        Listed     offered{};          // the first other address listed with one
        bool       withdrawn{false};   // the address we hold, listed with a valid lifetime of 0
        Seconds32  t1{};
        Seconds32  t2{};
        std::span<std::byte const> serverId{};
        bool                       clientIdOk = false;
        bool                       iaidOk     = true;   // no IA_NA at all is not a mismatch
        Dhcpv6StatusCode           status     = Dhcpv6StatusCode::success;
        Ipv6Address                dns{};
        bool                       gotDns  = false;
        auto const                 ourDuid = makeDuidLl(drv.host.mac);

        for(auto const option : Dhcpv6Options{message.subspan(dhcpv6_header::options)}) {
            switch(static_cast<Dhcpv6Option>(option.code)) {
            case Dhcpv6Option::serverId: serverId = option.value; break;
            case Dhcpv6Option::clientId:
                // RFC 8415 section 16.3/16.10: the echoed Client Identifier
                // MUST be ours, or the message is discarded.
                clientIdOk = std::ranges::equal(option.value, ourDuid);
                break;
            case Dhcpv6Option::statusCode:
                // Section 21.13. NoAddrsAvail and friends were invisible,
                // so a refusing server looked like a silent one.
                if(option.value.size() >= 2) {
                    status = static_cast<Dhcpv6StatusCode>(
                      loadBigEndian<std::uint16_t>(option.value, 0));
                }
                break;
            case Dhcpv6Option::dnsServers:
                if(option.value.size() >= 16 && !gotDns) {
                    dns    = Ipv6Address{option.value.first<16>()};
                    gotDns = true;
                }
                break;
            case Dhcpv6Option::iaNa:
                // RFC 8415 section 21.4: IAID, T1, T2, then IA_NA-options -
                // the value is itself a TLV block after its 12-byte header,
                // so the same cursor descends into it for the IA Address.
                if(option.value.size() < ia_na::headerSize) { break; }
                if(loadBigEndian<std::uint32_t>(option.value, ia_na::iaid) != iaid) {
                    iaidOk = false;   // somebody else's association
                    break;
                }
                t1 = Seconds32{loadBigEndian<std::uint32_t>(option.value, ia_na::t1)};
                t2 = Seconds32{loadBigEndian<std::uint32_t>(option.value, ia_na::t2)};
                for(auto const subOption : Dhcpv6Options{option.value.subspan(ia_na::options)}) {
                    if(static_cast<Dhcpv6Option>(subOption.code) == Dhcpv6Option::iaAddr
                       && subOption.value.size() >= ia_addr::size)
                    {
                        // IA Address (section 21.6): 16-byte address, then
                        // preferred and valid lifetimes.
                        Ipv6Address const address{subOption.value.subspan(ia_addr::address)
                                                    .first<ia_addr::addressOctets>()};
                        Seconds32 const   valid{
                          loadBigEndian<std::uint32_t>(subOption.value, ia_addr::valid)};
                        bool const ours = holding && address == drv.host.v6Dhcp;
                        // No address a node may hold is offered: the unspecified one "must never be assigned to
                        // any node" (RFC 4291 section 2.5.2), and a group "must not be used as source addresses"
                        // (section 2.7). Held, :: was an address of ours (Ipv6Layer::isForUs), and either was the
                        // source of what left. One that is ours already passed this.
                        bool const assignable = !address.isUnspecified() && !address.isMulticast();
                        if(valid == Seconds32{0}) {
                            withdrawn = withdrawn || ours;
                        } else if(ours) {
                            held = Listed{address, valid, true};
                        } else if(!offered.present && assignable) {
                            offered = Listed{address, valid, true};
                        }
                    }
                    if(static_cast<Dhcpv6Option>(subOption.code) == Dhcpv6Option::statusCode
                       && subOption.value.size() >= 2)
                    {
                        status = static_cast<Dhcpv6StatusCode>(
                          loadBigEndian<std::uint16_t>(subOption.value, 0));
                    }
                }
                break;
            default: break;
            }
        }

        if(!clientIdOk || !iaidOk) { return; }
        if(messageType != Dhcpv6MessageType::advertise && messageType != Dhcpv6MessageType::reply) {
            return;
        }
        // The Server Identifier is kept only now that the message is known to
        // be one that may carry ours: it used to be overwritten by any
        // txid-matching message before the type was looked at.
        if(serverId.empty()) { return; }

        if(messageType == Dhcpv6MessageType::advertise && state == State::soliciting) {
            if(status == Dhcpv6StatusCode::noAddrsAvail) {
                NET_LOG_D("dhcpv6: server has no addresses - waiting for another");
                return;   // keep soliciting; another server may answer
            }
            serverIdentifier.assign(serverId);
            NET_LOG_D("dhcpv6: advertise -> request");
            beginExchange(State::requesting, /*renewal*/ false, now);
            return;
        }

        if(messageType == Dhcpv6MessageType::reply) {
            // Nothing is asked while bound: a Reply that comes then is another server's to the exchange the first
            // one ended (section 15), or a repeat of it. It neither ends the lease nor puts another in its place.
            if(state == State::bound) { return; }
            if(state == State::declining) {
                // The server has taken note - or says it has no such binding, which is the same to us: "the
                // client does not treat a Reply message with a status of NoBinding in a Decline message
                // exchange as if it indicates an error" (section 18.2.8).
                NET_LOG_D("dhcpv6: decline acknowledged - soliciting again");
                solicitAfterRefusal(now);
                return;
            }
            if(state == State::confirming) {
                // Section 18.2.10.3: one Success, "explicit or implicit", and the address stays, whatever else
                // says NotOnLink - so that one is kept until the question ends (service). Any other status
                // answers something that was not asked.
                if(status == Dhcpv6StatusCode::success) {
                    NET_LOG_D("dhcpv6: {} confirmed on this link", drv.host.v6Dhcp);
                    state = State::bound;
                } else if(status == Dhcpv6StatusCode::notOnLink) {
                    notOnLink = true;
                }
                return;
            }
            if(state == State::requesting && renewing && status == Dhcpv6StatusCode::noBinding) {
                // Section 18.2.10.1: the server lost our binding. Start over.
                NET_LOG_D("dhcpv6: server has no binding for us - soliciting again");
                serverIdentifier.clear();
                beginExchange(State::soliciting, /*renewal*/ false, now);
                return;
            }
            if(status != Dhcpv6StatusCode::success && status != Dhcpv6StatusCode::useMulticast) {
                // NoAddrsAvail, NotOnLink, UnspecFail: nothing granted. Back
                // to soliciting rather than retransmitting the same REQUEST -
                // after the refusal back-off (section 14.1).
                NET_LOG_D("dhcpv6: reply refused (status {}) - soliciting again",
                          std::to_underlying(status));
                solicitAfterRefusal(now);
                return;
            }
            Listed const granted = held.present ? held : offered;
            if(granted.present) {
                serverIdentifier.assign(serverId);
                install(granted.address, t1, t2, granted.valid, now);
                // After install: an address in place of another takes that one's resolver along (clearV6Dhcp). A
                // Reply without one ends the one before.
                if(gotDns) {
                    drv.host.v6DnsServer   = dns;
                    drv.host.v6DnsFromDhcp = true;
                } else if(drv.host.v6DnsFromDhcp) {
                    drv.host.clearV6DnsServer();
                }
            } else if(withdrawn) {
                discard(now);
            }
        }
    }

    // RFC 8415 section 18.2.10.1: the client must "discard any leases from the IA ... that have a valid lifetime
    // of 0" - what a server sends for an address no longer right for the link (section 18.3.4). The one we hold
    // goes at once, and with it the binding: another is asked for (unless the same Reply named one alive, which
    // onMessage takes instead). One we do not hold is simply not taken, and the exchange goes on retransmitting on
    // its back-off (section 14.1: a client "MUST rate-limit"), so a server that answers everything this way is
    // not asked again at every reply.
    void discard(time_point now) {
        NET_LOG_W("dhcpv6: {} withdrawn (valid lifetime 0) - soliciting again", drv.host.v6Dhcp);
        loseAddress(now);
    }

    // The address held is the host's no longer, and with it the binding: another is asked for.
    void loseAddress(time_point now) {
        drv.host.clearV6Dhcp();
        drv.host.dropStagedFromGoneSource();
        dadUntil.clear();
        renewAt = time_point{};
        rebindAt.clear();
        leaseExpiresAt.clear();
        serverIdentifier.clear();
        beginExchange(State::soliciting, /*renewal*/ false, now);
    }

    void install(Ipv6Address const& address,
                 Seconds32          t1,
                 Seconds32          t2,
                 Seconds32          validLifetime,
                 time_point         now) {
        // RFC 8415 section 18.2.10.1: "The client MUST perform duplicate address detection as per Section 5.4 of
        // [RFC4862] ... on each of the received addresses in any IAs on which it has not performed duplicate
        // address detection during processing of any of the previous Reply messages". A renewal of the address
        // we hold is not tested again; a new one is - the group first, then the probe (RFC 4862 section 5.4.2).
        bool const fresh = !drv.host.v6HasDhcp || drv.host.v6Dhcp != address;
        // Another address in place of the one held (a renumbering): that one is the host's no longer, and the
        // connections on it end (RFC 4862 section 5.5.4; Tcp::followAddress).
        if(fresh) {
            drv.host.clearV6Dhcp();
            drv.host.dropStagedFromGoneSource();
        }
        drv.host.v6Dhcp    = address;
        drv.host.v6HasDhcp = true;
        if(fresh && Traits::dadTransmits != 0) {
            drv.host.v6DhcpTentative = true;
            drv.host.v6DhcpConflict  = false;
            drv.ndp.sendMldReport(address.solicitedNode());
            probesLeft = Traits::dadTransmits;
            dadUntil   = now;
            (void)probed(now);
            if(probesLeft == Traits::dadTransmits) { ++drv.host.stats.addressProbesRefused; }
        }
        // Ours already, with no test to pass: the refusals are over (`refusals`).
        if(!drv.host.v6DhcpTentative) { refusals = 0; }
        // The valid lifetime the server names, however short (RFC 8415 section 6.2: the client "is required to
        // terminate the use of an address if the valid lifetime of the address expires"); 0 never gets here
        // (discard). Lifetimes under a minute used to be taken as an hour, because 0 had put every deadline at
        // `now`. 0xffffffff (infinity, section 7.7) needs no special case: the deadlines land about 136 years
        // out, which is "never" for a device.
        Seconds32 const valid = validLifetime;
        // Renew at T1, fall back to soliciting at T2, release at the valid
        // lifetime. RFC 8415 section 21.4 recommends T1 = 0.5 and T2 = 0.8 of
        // the lifetime; the server's own values are used when they are sane,
        // and the recommendation when they are zero or would schedule the
        // recovery after the address is already gone (T1 or T2 at or beyond
        // the valid lifetime, or T2 not after T1). The recommendation in
        // milliseconds: in whole seconds half of a lifetime of 1 s is 0, a
        // RENEW at the grant and, answered, at once again.
        // Plain ifs, not `?:` between two durations: clang leaves the latter
        // an unfolded select on Cortex-M.
        std::chrono::milliseconds const whole{valid};
        std::chrono::milliseconds       renew = whole / 2;
        if(t1 != Seconds32{0} && t1 < valid) { renew = t1; }
        std::chrono::milliseconds rebind = whole * 4 / 5;
        if(t2 > renew && t2 < valid) {
            rebind = t2;
        } else if(rebind - renew < renewalMargin(whole, renewTimeout)) {
            // A server's T1 too near the 0.8 or past it (or a lifetime under 34 s): the rule DhcpClient::commit has
            // for a late T1. At 0.8 the exchange begun at T1 found T2 passed and solicited at once - no RENEW left,
            // though section 18.2.4 has the client begin one "at time T1" - and just before it one lost RENEW was
            // the end of the renewal.
            rebind = lateRebinding(whole, renew, rebind, renewTimeout);
        }
        renewAt        = now + renew;
        rebindAt       = now + rebind;
        leaseExpiresAt = now + valid;
        state          = State::bound;
        NET_LOG_D("dhcpv6: bound, renew in {}, valid for {}", renew, valid);
    }
};

}   // namespace Kvasir::Net
