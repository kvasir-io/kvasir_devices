#pragma once
// DHCP client for the software stack. It reuses the wire-format helpers from
// Net/DhcpMessage.hpp (`dhcp`, `dhcpParse`, `OptionFields::*`) - those operate
// on byte spans and are hardware-agnostic - but targets the bespoke UDP API
// instead of the old hardware-socket DHCPHandler.

#include "kvasir/Net/DhcpMessage.hpp"
#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Handles.hpp"   // dhcp, dhcpParse, OptionFields, DHCPMessageType
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/Ipv4.hpp"
#include "kvasir/Net/LeaseTimers.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Udp.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

namespace Kvasir::Net {

// Used when the host is configured for a static IP - DHCP is compiled out.
struct EmptyDhcpClient {
    template<typename Driver>
    explicit EmptyDhcpClient(Driver&) {}

    [[nodiscard]] bool ready() const { return true; }

    bool enabled{true};

    void restart() {}

    template<typename TimePoint>
    void confirm(TimePoint) {}

    template<typename TimePoint>
    void attached(TimePoint) {}

    template<typename TimePoint>
    [[nodiscard]] bool silence(TimePoint) {
        return false;
    }

    template<typename TimePoint>
    void service(TimePoint) {}
};

template<typename Driver>
struct DhcpClient {
    using Clock      = typename Driver::Clock;
    using Traits     = typename Driver::Traits;
    using time_point = typename Clock::time_point;

    static constexpr std::uint16_t clientPort = 68;
    static constexpr std::uint16_t serverPort = 67;
    static constexpr Ipv4Address   broadcast{"255.255.255.255"};
    static constexpr Ipv4Address   unspecified{"0.0.0.0"};

    // RFC 2131 section 4.4, with the names it uses. `requesting` covers the
    // REQUEST after an OFFER and the REQUEST of INIT-REBOOT; `renewing` and
    // `rebinding` are the two lease-extension states and differ in where the
    // REQUEST goes (unicast to the granting server, then broadcast to any).
    // `probing` is RFC 5227's conflict detection between the ACK and the
    // commit. `verifying` is not one of the RFC's: the lease is held and in use, and the REQUEST of INIT-REBOOT
    // asks for it on an attachment made anew (attached() below).
    enum class State {
        start,
        waitSocket,
        initReboot,
        discover,
        selecting,    // DISCOVER sent, waiting for OFFER
        requesting,   // REQUEST sent, waiting for ACK
        probing,      // ACK in hand, ARP-probing the address before using it
        bound,
        renewing,    // unicast REQUEST sent at T1, waiting for ACK
        rebinding,   // broadcast REQUEST sent at T2, waiting for ACK
        verifying,   // attached anew with a lease: its broadcast REQUEST is out, waiting for the ACK
    };

    // RFC 2131 section 4.1: retransmission is randomized exponential backoff,
    // not a fixed interval. A fixed 1 s retry - which this had - means a fleet
    // that reboots together hammers the server in lockstep for as long as it
    // stays down, and never backs off. Doubling from 4 s with a +-1 s jitter
    // is the profile the RFC describes.
    static constexpr std::chrono::seconds retryMin{4};
    static constexpr std::chrono::seconds retryMax{64};
    // The longest wait before the first retransmission: retryMin and its jitter (awaitResponse). A T2 the client
    // takes lies at least that after T1 where the lease allows (commit, LeaseTimers.hpp).
    static constexpr std::chrono::seconds firstWaitMax = retryMin + std::chrono::seconds{1};
    // RENEWING and REBINDING wait the larger of that ceiling and section 4.4.5's half of the time left
    // (waitHalfTheTimeLeft): its "minimum of 60 seconds" holds wherever the half competes, the ceiling drawn as
    // low as it goes included.
    static_assert(retryMax - std::chrono::seconds{1} >= std::chrono::seconds{60},
                  "DhcpClient: section 4.4.5's minimum of 60 s is kept by section 4.1's ceiling");
    // RFC 2131 section 3.1, step 5: a REQUEST after an OFFER that goes unanswered is sent again "according to the
    // retransmission algorithm in section 4.1" - 4 s on, then 8, 16 and 32 s apart, each +-1 s - and when the
    // fourth copy has had the first wait's 4 s +-1 for its answer, the client goes back to INIT: the RFC's example,
    // "four times, for a total delay of 60 seconds, before restarting the initialization procedure". The doubling
    // spaces retransmissions; after the fourth none is left to space, and its next step (64 s) doubled the time to
    // INIT. One lost REQUEST or ACK used to cost a whole DISCOVER round on a doubled interval: at 20 % loss one
    // simulated run in a hundred left a host without a lease after ten minutes. The REQUEST of INIT-REBOOT is not
    // repeated (initReboot below).
    static constexpr std::uint8_t requestRetransmissions = 4;
    static_assert(retryMin * (1U << (requestRetransmissions - 1U)) <= retryMax,
                  "DhcpClient: the copies of a REQUEST are spaced within section 4.1's ceiling");
    // The first request on an attachment made anew, or behind a NAK, waits this long: a frame sent in the instant an
    // attachment completes can be lost on the other side, which is still finishing it. (On a link that came up:
    // firstQuestion.)
    static constexpr std::chrono::milliseconds firstRequestDelay{50};
    // RFC 2131 section 3.1.5 / 4.4.1: after a DECLINE wait at least ten
    // seconds before DISCOVERing again.
    static constexpr std::chrono::seconds declineWait{10};
    // RFC 5227 section 2.1 probes three times (PROBE_NUM), over Traits::arpProbeTime.
    static constexpr std::uint8_t probes = 3;

    Driver&           drv;
    State             state{State::start};
    UdpSocket<Driver> sock{};
    Dhcp              msg{};
    std::uint32_t     xid{};   // stable across retransmits of one cycle
    // When the next DISCOVER may go out (retry pacing / backoff).
    time_point retryAt{};
    // When the current wait for an OFFER or ACK gives up and backs off.
    time_point responseTimeoutAt{};
    // T1 and T2 (RFC 2131 section 4.4.5): when to start renewing, and when
    // to give up on the granting server and ask anyone. From the server's
    // options 58/59 when it sends them, else the RFC defaults of 0.5 and
    // 0.875 of the lease less a random fuzz (commit, timerFuzz).
    time_point renewAt{};
    time_point rebindAt{};
    // When the lease actually runs out. RFC 2131 section 4.4.5: at expiry the
    // client MUST stop using the address. Without this the device kept an
    // address it no longer held for ever, which looks to everyone else like a
    // squatter and to the device like a working network.
    Instant<Clock> leaseExpiresAt{};   // not set: no lease
    // When the last REQUEST went out, which is when a lease an ACK grants begins. RFC 2131 section 4.4.5: the
    // client "records the local time at which the DHCPREQUEST message is sent for computation of the lease
    // expiration time", the "sum of the time at which the client sent the DHCPREQUEST message and the duration
    // of the lease". Counted from the commit instead, a new address's lease ran dadWait and a round trip longer
    // on the device than on the server. Of a REQUEST sent again, the first copy (section 4.4.1: "the time at
    // which the original request was sent"): an ACK does not say which copy it answers, and counted from a later
    // one the address was held past the server's lease by up to a minute. The same for the copies of a renewal, a
    // rebinding and the question of a new attachment (sendExtend, sendVerify): each such exchange has an 'xid' of
    // its own, and its lease counts from its first copy.
    time_point                 requestedAt{};
    time_point                 beganAt{};   // for the `secs` field
    time_point                 probeUntil{};
    std::uint8_t               probesLeft{0};   // ARP probes for the offer, not sent yet
    std::chrono::seconds       retry{retryMin};
    std::optional<Ipv4Address> offered;
    std::optional<Ipv4Address> server;
    // The server that granted the current lease, for the unicast RENEW.
    std::optional<Ipv4Address> leaseServer;
    // The address held before the last restart: INIT-REBOOT (RFC 2131
    // section 4.4.2) asks for it back first, which is two packets instead of
    // four on a link blip and keeps the address stable.
    std::optional<Ipv4Address> previousIp;

    // ---- the network that does not answer (silence() below) ----
    // The window: requests go out for Traits::dhcpSilence with no reply that is ours. Zero compiles the watch out.
    static constexpr bool watchesSilence = Traits::dhcpSilence.count() != 0;
    // One lost frame is no verdict: at least this many requests are out when the window ends. With the
    // retransmission profile above three are out after 12 s.
    static constexpr std::uint8_t silenceRequests = 3;
    // The window doubles per verdict in a row, to 2^silenceMaxBackoff x.
    static constexpr std::uint8_t silenceMaxBackoff = 3;
    // Since when requests have gone out with no reply that was ours, and how many. Not set: nothing asked since
    // the last reply, the last verdict or the last attachment.
    Instant<Clock> unansweredSince{};
    std::uint8_t   unansweredRequests{0};
    // Verdicts since the last reply that was ours.
    std::uint8_t silencesInARow{0};
    // NAKs since the last lease committed (nakWait below).
    std::uint8_t naksInARow{0};
    // Copies of the REQUEST under way that are still to go when its answer does not come (requestRetransmissions).
    std::uint8_t requestCopiesLeft{0};

    // The resolver in host.dnsServer is the one the lease named: it goes with the lease. One the application wrote
    // there stays.
    bool dnsFromLease{false};

    // What the ACK granted, held during the probe and committed only if the
    // link does not object.
    struct Lease {
        Ipv4Address ip{};
        Gateway     gateway{};
        SubnetMask  mask{};
        Ipv4Address dns{};
        bool        hasDns{false};
        Ipv4Address server{};
        Seconds32   lease{};
        Seconds32   t1{};   // 0 = not given
        Seconds32   t2{};
    };

    Lease pending_{};

    explicit DhcpClient(Driver& d) : drv{d} {}

    [[nodiscard]] bool ready() const {
        return state == State::bound || state == State::renewing || state == State::rebinding
            || state == State::verifying;
    }

    // DISCOVER, and any REQUEST made before we have an address: broadcast from
    // 0.0.0.0, because there is nothing else to send it from and no server to
    // send it to yet. REBINDING broadcasts too, but from the address being
    // extended.
    //
    // False, here and from sendMsgTo(): the link took no copy. Nobody was asked, so it is no copy of the exchange: it
    // stays due, on the next pass, with the interval it had, and the next free place in the ring is kept for it.
    // silence() counts it all the same: a link that takes nothing brings no answer either.
    bool sendBroadcast(Ipv4Address from) {
        if(!drv.host.placeToAsk(Traits::ethMtu)) { return false; }
        return drv.host.asked(
          udpSendBroadcast<Clock>(drv.ipv4,
                                  from,
                                  broadcast,
                                  clientPort,
                                  serverPort,
                                  std::as_bytes(std::span{std::addressof(msg), 1})));
    }

    // RENEWING: unicast to the server that granted the lease, sourced from the
    // address we are renewing (RFC 2131 section 4.4.5).
    //
    // The renewal used to go out through sendMsg() above - so it was built as
    // a REQUEST naming the granting server, and then broadcast from 0.0.0.0
    // anyway. Half the fix had landed and the comment described the other half
    // as though it had: any server on the link still saw every renewal and
    // could answer it, which is exactly the address-changes-on-every-renewal
    // failure that comment warns about. A rogue server does not care that
    // option 54 names somebody else.
    bool sendMsgTo(Ipv4Address grantingServer) {
        if(!sock || grantingServer == unspecified) { return false; }
        // Where no route leads, no free place in the ring helps: the copy is used up, as one lost on the way.
        if(!drv.ipv4.canSendTo(grantingServer)) { return true; }
        if(!drv.host.placeToAsk(sizeof(msg))) { return false; }
        return drv.host.asked(ok(sock.sendTo(UdpEndpoint{IpAddr{grantingServer}, serverPort},
                                             std::as_bytes(std::span{std::addressof(msg), 1}))));
    }

    // runtime off-switch: a host acting as the network's DHCP *server*
    // (access-point mode) must not solicit leases itself
    bool enabled{true};

    // Forget the lease and start over.
    //
    // Needed when the link moves to a DIFFERENT network - a radio switching
    // from access-point back to station is the case that found this. Clearing
    // the host's address without resetting the client leaves the two
    // disagreeing: the client still believes it is `bound` and will not ask
    // again until the lease expires, so the device sits with no address for
    // what can be hours. Re-enabling alone is not enough.
    //
    // The previous address is remembered for INIT-REBOOT; everything else
    // goes, the host's use of it included (RFC 2131 section 4.4.5: once the
    // lease is over the client "MUST immediately stop any other network
    // processing").
    void restart() {
        if(ready()) { previousIp = pending_.ip; }
        // The address goes with the deadline that watches it, in whatever state the client is: while it probes for
        // another one, or asks for one after a conflict, the lease before is still the host's. One the application
        // wrote there has no lease and is left alone.
        if(leaseExpiresAt.set()) { drv.host.ip = unspecified; }
        state       = State::start;
        sock        = UdpSocket<Driver>{};
        retryAt     = time_point{};
        retry       = retryMin;
        leaseServer = std::nullopt;
        // The server of the last OFFER was the network left behind: kept, it refused every other server's answer
        // to INIT-REBOOT (pollAck screens the REQUEST after an OFFER by it).
        server = std::nullopt;
        drv.arp.endProbe();
        // Every end of a lease comes here, and its resolver ends with it.
        if(dnsFromLease) { drv.host.dnsServer = unspecified; }
        dnsFromLease = false;
        // Forget the old deadline too: it is now in the past, and the check at
        // the top of service() would otherwise restart the client on every poll.
        leaseExpiresAt.clear();
        renewAt  = time_point{};
        rebindAt = time_point{};
        // Who did not answer was the network left behind.
        forgetUnanswered();
        silencesInARow = 0;
        naksInARow     = 0;
    }

    // The same where the address is taken from us - the lease over, a NAK -: nothing staged leaves from it either.
    void withdraw() {
        restart();
        drv.host.dropStagedFromGoneSource();
    }

    // The lease, asked about now instead of at T1. The station reaches its network another way (the driver says
    // so: a wireless station that roamed), and whether that is still the network of the lease is the server's to
    // say. This is the renewal of RFC 2131 section 4.4.5, begun early: a unicast REQUEST to the server that
    // granted the lease; an ACK extends it, a NAK or silence take the paths they take at T1 (back to INIT;
    // REBINDING at T2). Not RFC 4436's test of the router's reachability first: one exchange, through code every
    // renewal runs. Nothing while no lease is held - a client on its way to one is asking already.
    void confirm(time_point now) {
        if(state == State::bound) { renewAt = now; }
        askAgainFromTheStart(now, now);
    }

    // The link is attached anew and the addresses were kept (the driver says so: a station that joined its
    // network again). A client on its way to a lease asks now - after firstRequestDelay, as on a link that came
    // up - and from the first interval: the wait it was in, up to retryMax, belonged to an attachment that did
    // not answer. Nothing where the client has not begun.
    //
    // A client that holds a lease asks for that lease, and goes on using the address meanwhile: the REQUEST of
    // INIT-REBOOT (RFC 2131 section 4.3.2 - the address in option 50, 'ciaddr' zero), which RFC 4436 section
    // 2.2 has a host with an operable address send when it attaches. It is sent for what only it brings: with
    // 'ciaddr' zero and the BROADCAST flag the server answers by broadcast (RFC 2131 section 4.1), where the
    // ACK of a renewal ('ciaddr' set) comes to the address - so this ACK is the proof that broadcast reaches
    // the station on the new attachment, and silence() below is what its absence becomes. An ACK is the lease
    // anew; a NAK says this is another network and takes the client back to INIT (section 3.2); with no reply
    // the lease stands, its renewal is due as before, and the REQUEST is repeated until silence()'s verdict.
    // The driver's new attachment then asks again, in the doubled window: where nobody acknowledges this is one
    // attachment per window for as long as that lasts, as for a client without a lease - the price of not
    // leaving a station on an attachment that brings it no broadcast. Not asked where the watch is compiled out
    // (nobody would act on the answer). A renewal or rebinding goes on as it is - unless it sits in one of the
    // long waits of half the time left, which it then leaves (askAgainFromTheStart).
    void attached(time_point now) {
        switch(state) {
        case State::selecting:
        case State::requesting:
            // The answer that was awaited was the old attachment's to bring.
            state = State::discover;
            [[fallthrough]];
        case State::initReboot:
        case State::discover:
            retry   = retryMin;
            retryAt = now + firstRequestDelay;
            forgetUnanswered();
            break;
        case State::bound:
        case State::verifying:
            if constexpr(watchesSilence) {
                xid     = newXid(now);
                retry   = retryMin;
                beganAt = now;
                // Nothing is out yet: the first REQUEST goes when this wait ends (onNoAnswer).
                responseTimeoutAt = now + firstRequestDelay;
                state             = State::verifying;
                forgetUnanswered();
            }
            break;
        case State::renewing:
        case State::rebinding: askAgainFromTheStart(now, now + firstRequestDelay); break;
        default:               break;
        }
    }

    // A renewal or rebinding in a wait of half the time left (waitHalfTheTimeLeft: hours, in a lease of days) that
    // is told the station is attached anew, or asked to confirm, starts its copies over from section 4.1's first
    // interval: the next one at `first`, then 4, 8, 16 ... s - a station that rejoined renews within seconds, not
    // at the end of the wait. A new exchange (a new 'xid'): its lease counts from its own first copy (sendExtend),
    // and an ACK to a copy before it is no longer taken - the copies in a wait that long are over a minute old.
    // Inside the doubling's first rungs the copies are seconds apart already and go on as they are. 'secs' keeps
    // counting from T1: the renewal process goes on (beganAt).
    [[NET_COLD]] void askAgainFromTheStart(time_point now,
                                           time_point first) {
        if(state != State::renewing && state != State::rebinding) { return; }
        if(retry != retryMax || responseTimeoutAt <= first + retryMax) { return; }
        xid   = newXid(now);
        retry = std::chrono::seconds{0};   // onNoAnswer: the next copy is an exchange's first
        responseTimeoutAt = first;
    }

    // A network that does not answer.
    //
    // Requests nobody answers are a network without a server - or an attachment that brings this station no
    // broadcast: every request asks for its reply by broadcast (the BROADCAST flag, RFC 2131 section 4.1), so
    // the exchange is also the one proof a station has that frames for everyone reach it. A station can be
    // attached, its own frames arriving, and hear next to none of those: no OFFER, and no ARP request would find
    // it either. An attachment like that does not mend by itself; one made anew gets its broadcast, at once or
    // some tens of seconds on.
    //
    // True once per verdict: requests have gone out for Traits::dhcpSilence (doubled per verdict in a row, to
    // 8 x), at least `silenceRequests` of them, and no reply was ours (an OFFER, an ACK or a NAK with our
    // transaction id). What follows is the link driver's: one whose attachment can be made anew asks this and
    // makes it anew (a wireless station joins again, then attached() above); a wired link has nothing to renew
    // and does not ask. A lease that is held is watched only while attached() asks for it: its renewal is
    // unicast and says nothing about broadcast. On a network where nobody answers this is one new attachment
    // per window, the window grown to 8 x.
    [[nodiscard]] bool silence(time_point now) {
        if constexpr(!watchesSilence) {
            (void)now;
            return false;
        } else {
            if(!unansweredSince.set() || unansweredRequests < silenceRequests) { return false; }
            if(now - unansweredSince.at() < silenceWindow()) { return false; }
            forgetUnanswered();
            if(silencesInARow < silenceMaxBackoff) { ++silencesInARow; }
            // The lease that was asked for stands; the next attachment asks again.
            if(state == State::verifying) { state = State::bound; }
            return true;
        }
    }

    // NET_COLD: NetStack::serviceSlow runs from RAM in a hot image (Hot.hpp) and calls this every few ms, but its
    // work is due on second-scale timers; inlined, it took about 4 KiB of RAM with it.
    [[NET_COLD]] void service(time_point now) {
        if(!enabled) { return; }
        // The lease running out is checked HERE, before the state machine,
        // because it can run out in any state.
        //
        // It used to be tested only inside `case State::bound`, which is the
        // one state the client is guaranteed NOT to be in when it matters: at
        // the renewal deadline it moves to `ack`, and if nobody answers,
        // backOff() sends it to `discover`. None of those states looked at
        // leaseExpiresAt, so a client whose server had gone away kept
        // `host.ip` - and kept answering ARP for it, and kept sourcing packets
        // from it - indefinitely, while broadcasting DISCOVERs for a new one.
        //
        // Expire the lease NOW, on demand: reaching the path honestly means
        // waiting out a real lease, which is hours, and no test waits hours.
        // It sets the deadline rather than jumping straight to the release,
        // so what runs afterwards is the ordinary expiry code.
        if(FaultInjectorT<Traits::faultInjection>::instance().fire(FaultKind::dhcpExpire)
           && leaseExpiresAt.set())
        {
            NET_LOG_W("dhcp: fault injection expired the lease");
            leaseExpiresAt = now;
        }

        if(leaseExpiresAt.reached(now)) {
            NET_LOG_E("dhcp: lease expired - releasing address and restarting");
            withdraw();
            // Not INIT-REBOOT: the server let the lease lapse, so asking for
            // the same address back is pointless.
            previousIp = std::nullopt;
            return;
        }

        switch(state) {
        case State::start:
            sock = drv.openUdp(clientPort, PortClass::service);
            if(sock) { state = State::waitSocket; }
            break;

        case State::waitSocket:
            // Fresh transaction id, kept stable across all discover retransmits
            // so a slow server's offer still matches.
            xid     = newXid(now);
            retry   = retryMin;
            beganAt = now;
            // An address held before is asked back without the random wait: RFC 2131 section 4.4.1 has it for INIT,
            // section 4.4.2 none for INIT-REBOOT.
            retryAt = now
                    + (naksInARow != 0 ? firstRequestDelay + nakWait(now)
                       : previousIp    ? farEndUp
                                       : firstQuestion(newXid(now)));
            state   = previousIp ? State::initReboot : State::discover;
            break;

        case State::initReboot:
            // RFC 2131 section 4.4.2: one broadcast REQUEST for the old
            // address. An ACK keeps it, a NAK or silence falls back to
            // DISCOVER - the fallback costs nothing but the one retry interval.
            //
            // Not repeated as the REQUEST after an OFFER is (section 3.2, step 3 leaves the count to the client:
            // "enough times ... without causing the client ... to wait overly long"). Here silence is an answer: a
            // server with no record of the client "MUST remain silent" (section 4.3.2) - another network on the
            // same subnet - and four copies would be a minute without an address there. Where the lease's
            // server only missed it, the DISCOVER reaches it, and it offers "the client's current address as
            // recorded in the client's current binding" (section 4.3.1): a lost frame costs seconds, not the
            // address.
            if(!previousIp) {
                state = State::discover;   // the old address was dropped since: nothing to ask back
            } else if(now >= retryAt) {
                msg = Dhcp{xid, configHostname(), drv.host.mac};
                msg.setElapsed(elapsed(now));
                Ipv4Address const oldIp = *previousIp;
                msg.changeToRebootRequest(oldIp);
                bool const left = sendBroadcast(unspecified);
                requestedAt     = now;
                asked(now);
                if(!left) { break; }
                NET_LOG_D("dhcp: init-reboot, requesting {} back", oldIp.octets);
                awaitResponse(now, retry);
                requestCopiesLeft = 0;
                state             = State::requesting;
            }
            break;

        case State::discover:
            if(now >= retryAt) {
                msg = Dhcp{xid, configHostname(), drv.host.mac};
                msg.setElapsed(elapsed(now));
                bool const left = sendBroadcast(unspecified);
                asked(now);
                if(!left) { break; }
                NET_LOG_D("dhcp: discover (xid {})", xid);
                awaitResponse(now, retry);
                state = State::selecting;
            }
            break;

        case State::selecting:
            if(now >= responseTimeoutAt) {
                backOff(now);
                break;
            }
            pollOffer(now);
            break;

        case State::requesting:
        case State::renewing:
        case State::rebinding:
        case State::verifying:
            // T1 is a deadline too: the renewal is not put off by a question nobody answers.
            if(state == State::verifying && now >= renewAt) {
                state = State::bound;
                break;
            }
            // T2 is a deadline, not a retry count: RFC 2131 section 4.4.5
            // moves the client to REBINDING when T2 arrives, whatever the
            // retransmission schedule is doing at that moment.
            if(state == State::renewing && now >= rebindAt) {
                NET_LOG_D("dhcp: T2 - rebinding with any server");
                state = State::rebinding;
                // An exchange of its own (section 4.1 leaves a new 'xid' to the client): with the renewal's, the
                // first copy an ACK could answer is the one at T1, and the lease counted from there was up to
                // T2 - T1 short - withdrawn by its own ACK where the server had shortened it below that. A late
                // ACK of the renewal is discarded now (section 4.4.5); the rebinding is broadcast, that server
                // hears it too. 'secs' still counts from T1 (beganAt): the same renewal process (section 2).
                xid   = newXid(now);
                retry = retryMin;
                sendExtend(now);
                break;
            }
            // The answer first: a copy the link refuses stays due in every pass, and the ACK of the one before it
            // may be here.
            {
                State const before = state;
                pollAck(now);
                if(state == before && now >= responseTimeoutAt) { onNoAnswer(now); }
            }
            break;

        case State::probing:
            if(drv.arp.probeConflicted()) {
                // Somebody has it. Tell the server (RFC 2131 section 4.4.1),
                // forget the offer, and start again after the RFC's pause.
                // A DECLINE the link refuses goes on the next pass, for
                // declineWait: a link that has taken none by then takes
                // nothing, which only the DISCOVERs bring out (silence()).
                msg = Dhcp{xid, configHostname(), drv.host.mac};
                msg.changeToDecline(pending_.server, pending_.ip);
                bool const left = sendBroadcast(unspecified);
                if(!left && now < probeUntil + declineWait) { break; }
                if(left) {
                    ++drv.host.stats.dhcpDeclinesSent;
                    NET_LOG_W("dhcp: {} is in use on the link - declined", pending_.ip.octets);
                } else {
                    NET_LOG_W("dhcp: {} is in use on the link, which took no DECLINE",
                              pending_.ip.octets);
                }
                drv.arp.endProbe();
                previousIp = std::nullopt;
                xid        = newXid(now);
                retry      = retryMin;
                retryAt    = now + declineWait;
                state      = State::discover;
                break;
            }
            // A link that takes no probe either, or not before the lease was over: the address stays unused.
            if((!probed(now) && now >= probeUntil + declineWait)
               || requestedAt + pending_.lease <= now)
            {
                ++drv.host.stats.dhcpLeasesRefused;
                NET_LOG_W("dhcp: {} could not be probed for on the link - asking again",
                          pending_.ip.octets);
                withdraw();
                break;
            }
            if(probesLeft == 0 && now >= probeUntil) {
                drv.arp.endProbe();
                commit(now);
            }
            break;

        case State::bound:
            // Expiry is handled above, before the switch: it can happen in any
            // state, and testing it only here is what made it unreachable once
            // renewal had begun.
            //
            // Every other client's broadcast OFFER and ACK lands in our
            // port-68 queue too (255.255.255.255 is for everyone). The queue
            // is two datagrams deep and nothing drained it while bound, so
            // by renewal time it held two strangers' messages and the real
            // ACK was dropped on arrival. Drain it.
            while(sock && sock.receive()) {}
            if(now >= renewAt) {
                // RFC 2131 section 4.4.5: renewal is a UNICAST REQUEST to the
                // server that granted the lease, not a broadcast DISCOVER.
                // Broadcasting meant any server could answer and the address
                // could change on every renewal.
                NET_LOG_D("dhcp: renewing");
                xid   = newXid(now);
                retry = retryMin;
                // RFC 2131 section 2: 'secs' is "seconds elapsed since client began address acquisition or
                // renewal process" - this one, REBINDING included. Counted from the acquisition the lease came
                // from, a renewal a day on said 65535.
                beganAt = now;
                state   = State::renewing;
                sendExtend(now);
            }
            break;
        }
    }

private:
    // A value or a function (NetStack.hpp, "What a Config has to provide").
    static std::string_view configHostname() {
        if constexpr(requires { Driver::Config::hostname(); }) {
            return Driver::Config::hostname();
        } else {
            return Driver::Config::hostname;
        }
    }

    // A request for an address went out (silence() above).
    void asked(time_point now) {
        if constexpr(watchesSilence) {
            if(!unansweredSince.set()) { unansweredSince = now; }
            if(unansweredRequests < silenceRequests) { ++unansweredRequests; }
        }
    }

    // A reply that was ours arrived: the network answers, whatever it said.
    void answered() {
        forgetUnanswered();
        silencesInARow = 0;
    }

    // What was asked so far is no longer waited for (a verdict, or an attachment that is not the one asked
    // on). That there were verdicts stays counted.
    void forgetUnanswered() {
        unansweredSince.clear();
        unansweredRequests = 0;
    }

    // The window now: Traits::dhcpSilence, doubled per verdict in a row. A table, not a shift: the product is a
    // 64-bit multiplication, a library call on the Cortex-M0+.
    [[nodiscard]] std::chrono::milliseconds silenceWindow() const {
        static constexpr std::array<std::chrono::milliseconds, silenceMaxBackoff + 1> windows{
          Traits::dhcpSilence,
          Traits::dhcpSilence * 2,
          Traits::dhcpSilence * 4,
          Traits::dhcpSilence * 8};
        static_assert(silenceMaxBackoff == 3, "DhcpClient: one row of the table per doubling");
        return windows[silencesInARow];
    }

    // Clamped on the count: a `?:` between two Seconds32 left clang an
    // unfolded select here (+14 bytes at each of the three call sites).
    [[nodiscard]] Seconds32 elapsed(time_point now) const {
        auto const s = std::chrono::duration_cast<std::chrono::seconds>(now - beganAt).count();
        return Seconds32{s < 0 ? 0U : static_cast<std::uint32_t>(s)};
    }

    // RFC 2131 section 4.4.5: "Times T1 and T2 SHOULD be chosen with some random 'fuzz' around a fixed value, to
    // avoid synchronization of client reacquisition." Of the times the server did not send (commit), each is
    // drawn uniformly from the 1/16 of the lease below its fixed value: T1 in 7/16 .. 1/2 of the lease, T2 in
    // 13/16 .. 7/8. Below, never above: a renewal is not begun later than RFC 2131's fixed value (RFC 8415 section
    // 18.2.4 has a DHCPv6 client begin it "not later than" T1), the rebinding keeps at least its 1/8 of the lease
    // and the renewal at least 5/16 where the fixed values give it 3/8. A share of the lease, not section 4.1's
    // +-1 s (sd-dhcp-client's): a fleet that bound in one instant - a switch or a server restarted - renews over
    // 1/16 of the lease, minutes of a lease of hours, not in two seconds. ISC dhclient draws T1 from the quarter
    // below it (1/8 of the lease) and leaves T2 fixed; half of that here costs 1/15 more renewals on average, and
    // T2 gets the same spread: the broadcasts of REBINDING are what a fleet whose server went away sends together.
    // The draw is the stack's key over the time of the REQUEST (keyedDraw, as newXid): two clients differ by their
    // keys, two leases of one client by their times. Of a draw, 16 bits a time: the lease's 1/16 times their
    // fraction, no division (in 64 bits: a lease of up to 2^32 s).
    static constexpr std::uint64_t timerFuzzSalt = 0x5431'5432ULL;

    [[nodiscard]] static std::chrono::milliseconds timerFuzz(Seconds32     lease,
                                                             std::uint64_t draw) {
        // 1/16 of the lease in milliseconds times a 16-bit fraction: lease * 1000 / 16 * fraction / 2^16.
        std::uint64_t const scaled = static_cast<std::uint64_t>(lease.count()) * (draw & 0xFFFFU);
        return std::chrono::milliseconds{static_cast<std::int64_t>((scaled * 125U) >> 17U)};
    }

    // A transaction id an off-path attacker cannot guess.
    //
    // This used to be the raw clock, which is exactly what an attacker who
    // watched one DISCOVER (or who can force a reboot) knows. The xid is the
    // only thing standing between the device and a forged OFFER carrying a
    // hostile gateway and DNS server, so it gets the same treatment DNS and
    // SNTP already use: the stack's key over the clock (Isn.hpp).
    [[nodiscard]] std::uint32_t newXid(time_point now) const {
        return static_cast<std::uint32_t>(keyedDraw(drv.host.secret, now, 0xD4C9'1E7BULL) >> 16);
    }

    // RFC 2131 section 3.1, step 5: "If the client receives a DHCPNAK message, the client restarts the configuration
    // process" - at once after one NAK, which says the address belongs to another network (section 3.2). A server
    // that OFFERs and then NAKs every REQUEST made that a DISCOVER, a REQUEST and a NAK every few hundred
    // milliseconds, for as long as it did (70 DISCOVERs and 69 REQUESTs in 20 s): the loop RFC 8415 section 14.1
    // names for DHCPv6, and the reason section 3.1 asks a client that declined to wait. From the second NAK in a row
    // the DISCOVER waits retryMin, doubled per further NAK, retryMax at most, +-1 s - the retransmission profile of
    // section 4.1. A lease committed ends the row.
    [[nodiscard]] std::chrono::milliseconds nakWait(time_point now) const {
        if(naksInARow < 2) { return std::chrono::milliseconds{0}; }
        std::chrono::seconds wait = retryMin;
        for(std::uint8_t i = 2; i < naksInARow && wait < retryMax; ++i) { wait *= 2; }
        wait = std::min(wait, retryMax);
        std::chrono::milliseconds const jitter{static_cast<std::int64_t>(newXid(now) % 2000)
                                               - 1000};
        return wait + jitter;
    }

    // How long a DISCOVER or REQUEST waits for its answer: `wait`, randomized
    // by +-1 s (RFC 2131 section 4.1). That wait IS the retransmission delay -
    // 4 s before the first resend, then 8, 16, ... The jitter is what stops a
    // fleet from retrying in lockstep; it comes from the same mixer as the xid
    // so it costs nothing extra.
    void awaitResponse(time_point           now,
                       std::chrono::seconds wait) {
        std::chrono::milliseconds const jitter{static_cast<std::int64_t>(newXid(now) % 2000)
                                               - 1000};
        responseTimeoutAt = now + wait + jitter;   // +-1 s
    }

    // The wait for the answer to the REQUEST after an OFFER, or to its latest copy: section 4.1's 4 s, doubled per
    // copy sent - 4, 8, 16 and 32 s - and after the fourth, with no copy left to space, the first wait's 4 s again,
    // the time section 4.1 gives an answer on a LAN. Its own count, not `retry`: that is the DISCOVER's interval,
    // and goes on from where it was when the client is back in INIT.
    [[nodiscard]] std::chrono::seconds requestWait() const {
        if(requestCopiesLeft == 0) { return retryMin; }
        std::chrono::seconds wait = retryMin;
        for(std::uint8_t sent = requestCopiesLeft; sent < requestRetransmissions; ++sent) {
            wait *= 2;
        }
        return wait;
    }

    // Nothing came back within awaitResponse()'s wait: DISCOVER again at once,
    // with the interval doubled (capped). Waiting another whole interval first
    // put the sends 8 s, then 16 s, ... apart - twice the profile above - and
    // one lost OFFER after a radio join cost 8.7 s, a lost ACK on top of it 25 s.
    void backOff(time_point now) {
        retry   = (retry * 2 > retryMax) ? retryMax : retry * 2;
        retryAt = now;
        state   = State::discover;
    }

    // The wait for the answer to a REQUEST of RENEWING or REBINDING, and so the time to its next copy: section
    // 4.1's as awaitResponse() drew it, made longer where half the time left is. The doubling alone while it climbs
    // - 4, 8, 16 and 32 s, the four retransmissions that repeat a lost frame, as REQUESTING does (section 3.1: "four
    // times, for a total delay of 60 seconds") - and from the copy at which it reaches its 64 s the larger of those
    // and section 4.4.5's "one-half of the remaining time until T2 (in RENEWING state) and one-half of the remaining
    // lease time (in REBINDING state)", +-1 s either way. On the doubling alone a lease of a day whose server had
    // gone sent a copy a minute until it ended, about 675; now 27, and a lost ACK still costs seconds. From the
    // first copy on, 4.4.5's half put the first retransmission of a lease of a day 4.5 h after T1, and its minimum
    // of 60 s, which the doubling's ceiling keeps here, left a lease of two minutes one renewal and one rebinding -
    // at 20 % loss one in eight lapsed (0.36^2). The half is never more than the time left, so the copy it times is
    // due before the deadline; one whose wait ends past it is not sent: T2's broadcast follows, or the lease's end.
    // In the clock's own units: a conversion is a 64-bit division.
    void waitHalfTheTimeLeft(time_point now) {
        if(retry != retryMax) { return; }
        time_point const until = state == State::renewing ? rebindAt : leaseExpiresAt.at();
        // Twice what half the time left adds to the ceiling, halved once it is known to be more than none. Its count
        // compared: a duration's `>` is a call of operator<=> at -Os.
        auto const over = until - now - 2 * retryMax;
        if(over.count() > 0) { responseTimeoutAt += over / 2; }
    }

    // The REQUEST of RENEWING (unicast to the granting server) or REBINDING
    // (broadcast), from the address being extended. The first copy of an exchange is the one at retryMin: its
    // lease counts from there (requestedAt), and the copies wait section 4.1's interval +-1 s (awaitResponse) - a
    // bare interval had every client of a server that went away resend in lockstep - or half the time left
    // (waitHalfTheTimeLeft).
    void sendExtend(time_point now) {
        msg = Dhcp{xid, configHostname(), drv.host.mac};
        msg.setElapsed(elapsed(now));
        msg.changeToExtendRequest(drv.host.ip);
        auto const grantingServer = leaseServer.value_or(unspecified);
        bool       left           = false;
        if(state == State::renewing && grantingServer != unspecified) {
            // A send that fails because ARP has not resolved yet is NOT a
            // reason to broadcast instead - the retry timer will come back
            // round, and broadcasting anyway would put the renewal in front of
            // every server on the link, which is the whole thing being avoided.
            left = sendMsgTo(grantingServer);
        } else {
            left = sendBroadcast(drv.host.ip);
        }
        if(!left) {
            retry /= 2;   // onNoAnswer() doubles it again
            responseTimeoutAt = now;
            return;
        }
        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);
        waitHalfTheTimeLeft(now);
    }

    // The REQUEST of VERIFYING: INIT-REBOOT's (RFC 2131 section 4.3.2), for the address in use. From 0.0.0.0
    // like every request whose 'ciaddr' is zero; the interval doubles to 64 s, +-1 s - section 4.1's, not a
    // renewal's half of the time left: the question is whether broadcast reaches this attachment, and silence()
    // judges it from requests that go on coming - and the lease counts from the first copy (attached() starts the
    // exchange at retryMin).
    void sendVerify(time_point now) {
        msg = Dhcp{xid, configHostname(), drv.host.mac};
        msg.setElapsed(elapsed(now));
        msg.changeToRebootRequest(drv.host.ip);
        if(retry == retryMin) { requestedAt = now; }
        bool const left = sendBroadcast(unspecified);
        asked(now);
        if(!left) { return; }
        NET_LOG_D("dhcp: attached anew, asking for {}", drv.host.ip.octets);
        awaitResponse(now, retry);
        retry = (retry * 2 > retryMax) ? retryMax : retry * 2;
    }

    // A REQUEST of some kind went unanswered.
    void onNoAnswer(time_point now) {
        switch(state) {
        case State::verifying:
            // The first one too: attached() sends none itself.
            sendVerify(now);
            break;
        case State::renewing:
            // Keep renewing until T2 (handled in service(), as a deadline),
            // backing off between attempts. Without REBINDING a granting
            // server that went away would send the client straight back to
            // DISCOVER, address and all.
        case State::rebinding:
            // Rebinding: until the lease expires (handled at the top of service()). How long each copy waits:
            // sendExtend().
            // Zero: askAgainFromTheStart began a new exchange, whose first copy waits the first interval.
            retry = retry == std::chrono::seconds{0}
                    ? retryMin
                    : ((retry * 2 > retryMax) ? retryMax : retry * 2);
            sendExtend(now);
            break;
        default:
            // REQUESTING: the very REQUEST again while copies are left (requestRetransmissions) - the same
            // 'xid', and the 'secs' of the DISCOVER, which section 3.1, step 3 has the REQUEST carry ("MUST use
            // the same value in the DHCP message header's 'secs' field ... as the original DHCPDISCOVER"). An ACK
            // to any copy is taken, its lease counted from the first (requestedAt). One that is not taken - a
            // stranger's, one without a usable address, a lease over before it could be used - leaves the copies
            // as they are.
            if(requestCopiesLeft != 0) {
                bool const left = sendBroadcast(unspecified);
                asked(now);
                if(!left) { break; }
                // The first after all, where pollOffer()'s was refused.
                if(--requestCopiesLeft == requestRetransmissions) { requestedAt = now; }
                NET_LOG_D("dhcp: request again (xid {})", xid);
                awaitResponse(now, requestWait());
                break;
            }
            // None left: back to INIT (section 3.1, step 5). An INIT-REBOOT unanswered: the old address is not
            // coming back.
            previousIp = std::nullopt;
            backOff(now);
            break;
        }
    }

    // Every reply must come from a DHCP server (port 67). DHCP authenticates
    // nobody; this and the xid are the whole of the screening.
    static bool fromAServer(UdpEndpoint const& from) { return from.port == serverPort; }

    // The reply is read where it already is - in the pool packet the frame
    // arrived in - rather than copied into a buffer of the client's own. A
    // permanent kilobyte for a message that is looked at once, in this
    // function, and never kept.
    void pollOffer(time_point now) {
        auto const datagram = sock.receive();
        if(!datagram) { return; }
        if(!fromAServer(datagram->from)) {
            ++drv.host.stats.dhcpRepliesRejected;
            return;
        }
        auto const reply = datagram->data;

        offered.reset();
        server.reset();
        if(!dhcpParse<DHCPMessageType::offer>(
             reply,
             msg.xid,
             [&]<typename T>(T const& x) {
                 if constexpr(std::is_same_v<T, OptionFields::ServerIdentifier>) {
                     server = x.address;
                 }
                 if constexpr(std::is_same_v<T, OptionFields::RequestedIPAddress>) {
                     offered = x.address;
                 }
             }))
        {
            return;
        }
        if(!server || !offered) { return; }
        answered();
        msg.changeToRequest(*server, *offered);
        bool const left = sendBroadcast(unspecified);
        requestedAt     = now;
        asked(now);
        NET_LOG_D("dhcp: request {}", offered->octets);
        // 4 s, and the copies of requestRetransmissions after it. This was a
        // fixed second, so a server slower than that sent the client back to
        // DISCOVER; then the DISCOVER's interval, up to 64 s for one REQUEST.
        requestCopiesLeft = requestRetransmissions;
        awaitResponse(now, requestWait());
        if(!left) {
            ++requestCopiesLeft;
            responseTimeoutAt = now;
        }
        state = State::requesting;
    }

    void pollAck(time_point now) {
        auto const datagram = sock.receive();
        if(!datagram) { return; }
        if(!fromAServer(datagram->from)) {
            ++drv.host.stats.dhcpRepliesRejected;
            return;
        }
        // A unicast renewal was sent to one server; only that server may
        // answer it. Broadcast REQUESTs (selecting, rebinding, init-reboot)
        // may be answered by any.
        if(state == State::renewing && leaseServer && datagram->from.ip != IpAddr{*leaseServer}) {
            ++drv.host.stats.dhcpRepliesRejected;
            return;
        }
        auto const reply = datagram->data;

        std::optional<DHCPMessageType> type;
        std::optional<Ipv4Address>     fromServer;
        Lease                          granted{};
        std::optional<Gateway>         gw;
        std::optional<SubnetMask>      mask;
        std::optional<Ipv4Address>     ownIp;
        std::optional<Seconds32>       lease;
        auto const                     fields = [&]<typename T>(T const& x) {
            if constexpr(std::is_same_v<T, OptionFields::MessageType>) { type = x.messageType; }
            if constexpr(std::is_same_v<T, OptionFields::ServerIdentifier>) {
                fromServer = x.address;
            }
            if constexpr(std::is_same_v<T, OptionFields::Router>) { gw = x.address; }
            if constexpr(std::is_same_v<T, OptionFields::SubnetMask>) { mask = x.address; }
            if constexpr(std::is_same_v<T, OptionFields::RequestedIPAddress>) { ownIp = x.address; }
            if constexpr(std::is_same_v<T, OptionFields::IPAddressLeaseTime>) {
                // NO byteswap here: decode_option already converted this with a
                // big-endian load (DhcpMessage.hpp). Swapping a second time
                // turned a 3600 s lease into 0x100E0000 - about 8.5 years - so
                // renewAt landed four years out and the device NEVER renewed.
                lease = x.leaseTime;
            }
            if constexpr(std::is_same_v<T, OptionFields::RenewalTimerValue>) {
                granted.t1 = x.renewalTime;
            }
            if constexpr(std::is_same_v<T, OptionFields::RebindTimerValue>) {
                granted.t2 = x.rebindTime;
            }
            if constexpr(std::is_same_v<T, OptionFields::DomainNameServer>) {
                granted.dns    = x.address;
                granted.hasDns = true;
            }
        };
        // dhcpParse<Ack> reports the message type through the callback
        // before refusing anything that is not an ACK, which is how a NAK is
        // seen at all - and it stops there: a NAK's server identifier is read
        // by a parse of its own.
        bool const isAck = dhcpParse<DHCPMessageType::ack>(reply, msg.xid, fields).has_value();
        if(type == DHCPMessageType::nak) {
            (void)dhcpParse<DHCPMessageType::nak>(reply, msg.xid, fields);
        } else if(!isAck) {
            return;
        }
        answered();

        // After an OFFER the answer must come from the server the REQUEST named (option 54, RFC 2131 section
        // 4.4.1). A stranger's ACK for our xid is a forgery; a stranger's NAK refuses nothing it was asked -
        // "those servers not selected by the DHCPREQUEST message use the message as notification that the client
        // has declined that server's offer" (section 3.1, step 3) - and was taken: the client went back to INIT.
        if(state == State::requesting && server && fromServer && *fromServer != *server) {
            NET_LOG_W("dhcp: reply from {} but we asked {} - ignored",
                      fromServer->octets,
                      server->octets);
            ++drv.host.stats.dhcpRepliesRejected;
            return;
        }

        if(type == DHCPMessageType::nak) {
            // RFC 2131 section 4.4.5 (and 4.4.2, 4.3.2): on a NAK the client
            // MUST return to INIT and stop using the address at once. A client
            // that ignores the NAK keeps the address, keeps answering for it,
            // and re-DISCOVERs only when the lease's own timer runs out.
            NET_LOG_W("dhcp: NAK - address withdrawn, starting over");
            ++drv.host.stats.dhcpNaksReceived;
            std::uint8_t const naks = naksInARow;
            withdraw();
            previousIp = std::nullopt;
            // restart() forgets them, for a network left behind; this one has refused once more.
            naksInARow = naks == std::numeric_limits<std::uint8_t>::max()
                         ? naks
                         : static_cast<std::uint8_t>(naks + 1);
            return;
        }

        // What the server offered is what this device becomes, and DHCP
        // authenticates nobody: on a shared link the first machine to answer
        // chooses our address. An offer we cannot use is refused rather than
        // committed - staying unconfigured and retrying is recoverable,
        // whereas sourcing every packet from 0.0.0.0, 127.0.0.1 or a
        // multicast address is not, and presents as a dead network rather
        // than as a bad lease.
        //
        // The mask is screened FIRST because the address check needs it:
        // without a subnet, the offered address cannot be tested against that
        // subnet's network and broadcast addresses, and the broadcast one is
        // what makes this device answer for every host on the link.
        if(mask && !isContiguousMask(*mask)) {
            NET_LOG_W("dhcp: refusing non-contiguous subnet mask {}", mask->octets);
            mask.reset();
        }
        bool const usable
          = ownIp && (mask ? isUsableHostAddress(*ownIp, *mask) : isUsableHostAddress(*ownIp));
        if(ownIp && !usable) {
            NET_LOG_W("dhcp: refusing unusable offered address {}", ownIp->octets);
            ownIp.reset();
        }
        // An acknowledgement that cannot be used: staying unconfigured and asking again is the recovery, and
        // this is what says why. A mask it must have: without one nobody knows which addresses are on this link.
        // A router it may leave out (RFC 2131 section 4.3.1, table 3): there is no way off the link then.
        if(!(mask && ownIp)) {
            ++drv.host.stats.dhcpLeasesRefused;
            return;
        }
        // RFC 2131 section 4.4.5: the lease expires at the time the REQUEST was sent plus the duration in the ACK,
        // and an expired one "MUST immediately stop any other network processing". One that is over before the
        // address could be used - a lease of 0, or one for a new address that ends before its probes do
        // (arpProbeTime, below) - is refused like one without an address (the client asks again on its back-off), and
        // a lease being extended ends now, as on a NAK.
        bool const extension = ready() && *ownIp == drv.host.ip;
        if(lease && requestedAt + *lease <= (extension ? now : now + Traits::arpProbeTime)) {
            ++drv.host.stats.dhcpLeasesRefused;
            if(ready()) {
                NET_LOG_W(
                  "dhcp: lease over before it could be used - address withdrawn, starting over");
                withdraw();
                previousIp = std::nullopt;
            }
            return;
        }

        granted.ip      = *ownIp;
        granted.gateway = gw.value_or(Gateway{});
        granted.mask    = *mask;
        // The lease's server, which the renewal is unicast to and which alone may answer it: the one the ACK names
        // (option 54, a MUST of section 4.3.1's table 3); without it the one the REQUEST named (after an OFFER), else
        // whoever sent the ACK. Not the last OFFER's server, a lease or a network ago, nor nobody: a renewal sent
        // to 0.0.0.0 is broadcast, and no answer to it was taken until T2.
        Ipv4Address const sender = datagram->from.ip.isV4() ? datagram->from.ip.v4() : unspecified;
        granted.server
          = fromServer.value_or(state == State::requesting ? server.value_or(sender) : sender);
        // The lease the server names, however short: RFC 2131 sets no minimum, and an address kept past it is
        // one the server may have given to another host. Leases under a minute used to be taken as an hour,
        // because a lease of 0 put the renewal at `now`; 0 is refused above, and commit() keeps T1 off the
        // REQUEST for a lease of 1 s. An ACK without the option breaks RFC 2131 section 4.3.1's table 3 (it MUST carry
        // one): it gets an hour.
        granted.lease = lease.value_or(Seconds32{3600});
        pending_      = granted;

        if(extension) {
            // An extension of the address we hold: nothing to probe.
            commit(now);
            return;
        }
        // A NEW address: RFC 5227 section 2.1 / RFC 2131 section 4.4.1 - probe
        // the link before using it, DECLINE if somebody answers. The address
        // stays uncommitted and unanswered meanwhile.
        drv.arp.beginProbe(granted.ip);
        probesLeft = probes;
        probeUntil = now;
        state      = State::probing;
        (void)probed(now);
        if(probesLeft == probes) { ++drv.host.stats.addressProbesRefused; }
    }

    // Whether every probe for the offered address has left; sends those that have not.
    [[nodiscard]] bool probed(time_point now) {
        return drv.arp.sendProbes(probesLeft, probeUntil, now);
    }

    // The lease is ours: install it and arm the timers, from the REQUEST it answers (requestedAt).
    void commit(time_point now) {
        auto const& g    = pending_;
        drv.host.ip      = g.ip;
        drv.host.gateway = g.gateway;
        drv.host.subnet  = g.mask;
        // Another address in place of the one held until now.
        drv.host.dropStagedFromGoneSource();
        // A lease that names no resolver (option 6 is optional) takes back the one of the lease before.
        if(g.hasDns || dnsFromLease) { drv.host.dnsServer = g.dns; }
        dnsFromLease                          = g.hasDns;
        Seconds32 const                 lease = g.lease;
        std::chrono::milliseconds const whole{lease};
        // RFC 2131 section 4.4.5: T1 and T2 from the server when given and sane (T1 < T2 < lease), else 0.5 and
        // 0.875 of the lease less a fuzz (timerFuzz) - in milliseconds, since in whole seconds half of a 1 s lease
        // is 0: the renewal went out at the grant and, answered, at once again. A server's T2 is screened against
        // the server's T1 or the fixed 0.5, never a drawn T1: whether it is taken does not depend on the draw.
        std::chrono::milliseconds t1      = whole / 2;
        std::chrono::milliseconds t2      = whole * 7 / 8;
        bool const                t1Given = g.t1 != Seconds32{0} && g.t1 < lease;
        if(t1Given) { t1 = g.t1; }
        bool const t2Given = g.t2 != Seconds32{0} && g.t2 < lease && g.t2 > t1;
        if(t2Given) { t2 = g.t2; }
        std::uint64_t const draw = keyedDraw(drv.host.secret, requestedAt, timerFuzzSalt);
        if(!t1Given) { t1 -= timerFuzz(lease, draw); }
        if(!t2Given) {
            // T2 drawn from (T1 + the margin, 7/8], the margin 1/16 of the lease and at least the first
            // retransmission's wait (renewalMargin): the 1/16 below 7/8 where T1 is the client's (at most 1/2; in
            // a lease of 16 s or more), narrowed by a server's T1 past 3/4, so that the renewal keeps at least the
            // fuzz's width - more than section 4.4.5's 60 s floor of a RENEWING retransmission in a lease over 16
            // minutes. Drawn from the whole 1/16 and moved only when at or before T1, a T2 a millisecond after a
            // server's T1 was kept. ISC dhclient, sd-dhcp-client and dhcpcd keep no margin (T1 equal to T2 passes)
            // and drop the server's T1 instead. A server's T1 at or past 13/16 leaves no room: lateRebinding.
            std::chrono::milliseconds const room = t2 - t1 - renewalMargin(whole, firstWaitMax);
            if(room.count() <= 0) {
                t2 = lateRebinding(whole, t1, t2, firstWaitMax);
            } else if(room < whole / 16) {
                // The draw's 16 bits as a fraction of the room left: (7/8 - room, 7/8], all above T1's margin.
                t2 -= std::chrono::milliseconds{
                  (room.count() * static_cast<std::int64_t>((draw >> 16U) & 0xFFFFU)) >> 16U};
            } else {
                t2 -= timerFuzz(lease, draw >> 16U);
            }
        }
        renewAt        = requestedAt + t1;
        rebindAt       = requestedAt + t2;
        leaseExpiresAt = requestedAt + lease;
        leaseServer    = g.server;   // for the unicast RENEW
        previousIp     = g.ip;
        retry          = retryMin;
        naksInARow     = 0;
        // Not fresh: the address was held all along (an extension, or the lease asked for on a new attachment).
        bool const fresh
          = state != State::renewing && state != State::rebinding && state != State::verifying;
        state = State::bound;
        ++drv.host.stats.dhcpLeasesAcquired;
        NET_LOG_D("dhcp: bound {} gw {} mask {} lease {} (T1 {} T2 {})",
                  g.ip.octets,
                  g.gateway.octets,
                  g.mask.octets,
                  lease,
                  t1,
                  t2);
        // RFC 5227 section 2.3: announce a newly acquired address so every
        // cache on the link learns which MAC now has it.
        if(fresh) { drv.arp.announce(now); }
    }
};

}   // namespace Kvasir::Net
