#pragma once
// HostServices - the four services almost every device on this stack wants,
// with the start-up ordering that took a while to get right.
//
//   mDNS      answer for "<hostname>.local", so the device is reachable by
//             name with no DNS server involved
//   DNS       resolve names, once a resolver is known
//   SNTP      set the clock from a time server found by name
//   PTP       follow a master on the link, if there is one
//
// The ordering is the content of this file, not the protocols:
//
//   * mDNS and PTP need an ADDRESS and nothing else. Requiring a DNS server
//     for them - which is what the application used to do by starting all four
//     together - meant the whole set stayed dead in access-point mode and on
//     any static-IP network. mDNS matters MOST there: a station joining an
//     access point has `.local` as its only way to find the device. mDNS
//     takes the IPv6 link-local address as well (RFC 6762 section 20, the
//     IPv6 zone); the other three wait for an IPv4 one.
//
//   * The name lookup RETRIES. A resolver commonly becomes reachable after the
//     lease arrives, and a one-shot attempt left SNTP dead for the rest of the
//     boot whenever that ordering was unlucky.
//
//   * reset() gives the DNS query slot back. There are only a couple of them,
//     so leaking one per link cycle wedged the resolver permanently, and
//     because DnsClient holds its ephemeral UDP socket while any slot is
//     non-idle, it burned a socket each time too.

#include "kvasir/Net/Config.hpp"
#include "kvasir/Net/Dns.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/Mdns.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Ptp.hpp"
#include "kvasir/Net/Sntp.hpp"
#include "kvasir/Net/Tick.hpp"

#include <chrono>
#include <string_view>
#include <type_traits>

namespace Kvasir::Net {

template<typename Eth>
class HostServices {
public:
    using Clock      = typename Eth::Clock;
    using Stack      = typename Eth::Stack;
    using Traits     = typename Eth::Traits;
    using time_point = typename Clock::time_point;
    using Resolver   = DnsClient<Stack, Clock, Traits>;
    // What dns().lookup() hands out; hold one of these, not a DnsHandle.
    using Lookup = DnsLookup<Resolver>;
    // The mDNS querier, for names in ".local." (RFC 6762 section 5.1), where the traits ask for one
    // (ServiceSizing::mdnsQueries); mdnsResolver().lookup() hands out an MdnsLookup the way dns().lookup() does.
    using MdnsResolver = MdnsQuerier<Stack, Clock, Traits>;
    using MdnsLookup   = DnsLookup<MdnsResolver>;

    struct Config {
        std::string_view          hostname{};
        std::string_view          timeServer{"pool.ntp.org"};
        std::chrono::milliseconds lookupRetry{std::chrono::seconds{60}};
        std::chrono::milliseconds ptpReport{std::chrono::seconds{5}};
    };

    HostServices(Eth&   eth,
                 Config config)
      : eth_{eth}
      , config_{config} {}

    // Tick, not now: see Tick.hpp.
    //
    // Always inlined into its one caller, Node::poll() (itself always inlined into ServiceGroup::poll()), and so
    // wherever the application's loop runs: from RAM in a loop placed there (HOT_FUNCS ram, Hot.hpp), the pass with
    // it. Left to the inliner it fell out once it had grown - the mDNS querier and an image's log lines - and ran
    // from flash, 9 KiB of loop code, unnoticed: the RAM's code shrank and flash grew. Pinned here alone, Node::poll()
    // fell out in its place. Its rare paths stay out of line (MdnsQuerier's open pass, NET_COLD).
    [[NET_ALWAYS_INLINE]] void service(Tick<Clock> const& tick) {
        auto const now = tick.now;
        // The link went away since the last pass: everything below was
        // learned on a network that no longer exists. Noticed HERE, not by
        // the application - the main loop used to keep a list of reset()
        // calls, and a component missing from it kept the old answers.
        if(epoch_.changed(eth_)) { reset(); }

        // An address is all mDNS needs - an IPv4 one, or the IPv6 link-local one: RFC 6762 section 20's IPv6
        // zone is served from it, on a network with no lease as well. A start that fails (no UDP socket free) is
        // tried again every pass, as PTP's is, and said once: tried once per reset(), the responder stayed silent
        // until the link was lost.
        if(!mdns_.started() && (eth_.stack.host.hasIp() || eth_.stack.host.hasV6())) {
            if(mdns_.start(config_.hostname)) {
                mdnsStartFailed_ = false;
                NET_LOG_D("mdns: responding for {}.local", config_.hostname);
            } else if(!mdnsStartFailed_) {
                mdnsStartFailed_ = true;
                NET_LOG_D("mdns: could not start (out of UDP sockets?)");
            }
        }
        mdns_.service(tick);
        if constexpr(withMdnsQuerier) { mdnsQuerier_.service(tick); }
        if(mdns_.conflictDetected() && !mdnsReported_) {
            mdnsReported_ = true;
            NET_LOG_D("mdns: another host is claiming our name");
        }

        // The rest needs an IPv4 address.
        if(!started_ && eth_.stack.host.hasIp()) { started_ = true; }
        if(!started_) { return; }

        startResolver(now);
        serviceResolver(tick);

        sntp_.service(tick);
        if(!timeReported_) {
            if(auto const sample = sntp_.last()) {
                timeReported_ = true;
                NET_LOG_D("sntp: stratum {}, offset {}, round trip {}, unix time {}",
                          sample->stratum,
                          sample->offset,
                          sample->roundTrip,
                          sample->serverTime);
            }
        }

        // PTP follows whatever master is on the link. Nothing happens if there
        // is none, which is the normal case.
        if(!ptp_.start() && !ptpStartFailed_) {
            ptpStartFailed_ = true;
            NET_LOG_D("ptp: could not open ports 319/320 - out of UDP sockets?");
        }
        ptp_.service(tick);
        if(now >= ptpReportAt_) {
            ptpReportAt_ = now + config_.ptpReport;
            if(auto const sample = ptp_.last()) {
                NET_LOG_D(
                  "ptp: offsetFromMaster {}, path delay {}, seq {}, synced {}",
                  std::chrono::duration_cast<std::chrono::microseconds>(sample->offsetFromMaster),
                  std::chrono::duration_cast<std::chrono::microseconds>(sample->pathDelay),
                  sample->sequence,
                  ptp_.synchronized(now));
            }
        }
    }

    // Start over: every handle was bound on the old network. The DNS slot is
    // the one that MUST come back; the responders keep their sockets and carry
    // on once the link returns - the mDNS responder after asking for its name
    // on the link it came back to (RFC 6762 section 8, MdnsResponder::
    // linkChanged). service() calls this itself on a link loss, on the first
    // pass with the link back; it stays public for a caller that wants the
    // same on its own terms (a role switch that the link layer does not see
    // as a loss).
    void reset() {
        lookup_.reset();   // the query slot goes back with it
        mdns_.linkChanged();
        // The cache goes too. Clearing `have_time_server_` without it merely
        // makes the device ask again and be answered from a cache filled on the
        // network it just left - which is how it reported a resolved time
        // server on a link whose DNS answers nothing.
        dns_.flushCache();
        started_         = false;
        mdnsStartFailed_ = false;
        resolverStarted_ = false;
        resolverChosen_  = false;
        haveTimeServer_  = false;
        mdnsReported_    = false;
        ptpStartFailed_  = false;
        timeReported_    = false;
    }

    // The resolver, for lookups: resolve/status/address/release are the
    // application's to call. Re-pointing it is not - see useDnsServer.
    [[nodiscard]] auto& dns() { return dns_; }

    [[nodiscard]] auto const& dns() const { return dns_; }

    [[nodiscard]] auto const& sntp() const { return sntp_; }

    // Re-point the time or name server at run time - the admin port's
    // `services sntp <ip>` / `services dns <ip>`. These go through here,
    // not through a mutable reference to the client, so that this object's
    // own picture (have_time_server_, resolverStarted) follows the change:
    // the old `sntp()` handed out write access and left it permanently
    // disagreeing with what the client was actually querying.
    void useTimeServer(IpAddr        address,
                       std::uint16_t port) {
        sntp_.setServer(address, port);
        haveTimeServer_ = true;
    }

    // The server named here is the ONE that is asked from now on: the network's are no longer followed
    // (pointResolver would put its own back one pass later, wherever it names another host), and there is no
    // second one - what the named server leaves unanswered stays unanswered. Until followNetworkDnsServers, or
    // reset().
    void useDnsServer(IpAddr        address,
                      std::uint16_t port) {
        dns_.setServer(address, port);
        dns_.setFallbackServer(IpAddr{});
        resolverStarted_ = true;
        resolverChosen_  = true;
    }

    // Back to the servers the network names (a lease's, a router advertisement's): from the next pass on.
    void followNetworkDnsServers() { resolverChosen_ = false; }

    [[nodiscard]] auto const& ptp() const { return ptp_; }

    [[nodiscard]] auto const& mdns() const { return mdns_; }

    // The querier for ".local." names: resolve/status/address/release, or lookup(), as dns()'s. Only where the
    // traits build one.
    [[nodiscard]] MdnsResolver& mdnsResolver()
        requires(Traits::mdnsQueries > 0)
    {
        return mdnsQuerier_;
    }

    [[nodiscard]] bool started() const { return started_; }

    // Whether the resolver has been given a server, and whether the name this
    // was configured with actually resolved. Both are things only this object
    // knows, and a host cannot test name resolution on the device without being
    // told: the answer never leaves the device otherwise.
    [[nodiscard]] bool resolverStarted() const { return resolverStarted_; }

    [[nodiscard]] bool timeServerResolved() const { return haveTimeServer_; }

    [[nodiscard]] std::string_view timeServerName() const { return config_.timeServer; }

    // Ask again now, rather than at the next scheduled poll. For a host test
    // that wants to WATCH the exchange happen: without it the only proof that
    // the client works is the device's own word for it, and a query it made
    // minutes ago cannot be observed on the wire.
    bool queryTimeNow() {
        // The socket is only held around an exchange, so it has to be reopened
        // before an out-of-band query - `query()` on a client with no port
        // silently does nothing, which as a test hook is worse than useless.
        sntp_.start();
        return sntp_.query();
    }

private:
    // Which servers the resolver asks: the IPv4 one first where there is one, the IPv6 one - a router
    // advertisement's (RFC 8106) or a DHCPv6 server's - as the only one or as the second. Looked at on every
    // pass: either can appear later, change, or run out. (The IPv6 one was stored and never asked: a network
    // that names its resolver over IPv6 only had none.)
    [[NET_WARM]]
    void pointResolver() {
        // The application named its server (useDnsServer): the network's are not put in its place.
        if(resolverChosen_) { return; }
        auto const&  host = eth_.stack.host;
        bool const   v4   = !host.dnsServer.isUnspecified();
        bool const   v6   = !host.v6DnsServer.isUnspecified();
        IpAddr const first
          = v4 ? IpAddr{host.dnsServer} : (v6 ? IpAddr{host.v6DnsServer} : IpAddr{});
        IpAddr const second = v4 && v6 ? IpAddr{host.v6DnsServer} : IpAddr{};
        if(!(dns_.server() == first)) { dns_.setServer(first); }
        if(!(dns_.fallbackServer() == second)) { dns_.setFallbackServer(second); }
    }

    void startResolver(time_point now) {
        auto const& host = eth_.stack.host;
        if(resolverStarted_ || (host.dnsServer.isUnspecified() && host.v6DnsServer.isUnspecified()))
        {
            return;
        }
        resolverStarted_ = true;
        dns_.start();
        pointResolver();
        sntp_.start();
        lookup_    = dns_.lookup(config_.timeServer);
        nextRetry_ = now + config_.lookupRetry;
        NET_LOG_D("dns: resolving {}", config_.timeServer);
    }

    void serviceResolver(Tick<Clock> const& tick) {
        auto const now = tick.now;
        if(resolverStarted_) { pointResolver(); }
        dns_.service(tick);
        if(resolverStarted_ && !lookup_ && !haveTimeServer_ && now >= nextRetry_) {
            nextRetry_ = now + config_.lookupRetry;
            lookup_    = dns_.lookup(config_.timeServer);
        }
        if(!lookup_.done()) { return; }

        if(auto const address = lookup_.address()) {
            NET_LOG_D("dns: {} -> {}", config_.timeServer, address->v4().octets);
            sntp_.setServer(*address);
            haveTimeServer_ = true;
        } else {
            NET_LOG_D("dns: lookup failed (status {})", static_cast<int>(lookup_.status()));
        }
        lookup_.reset();
    }

    Eth&   eth_;
    Config config_;

    Resolver                            dns_{eth_.stack};
    SntpClient<Stack, Clock, Traits>    sntp_{eth_.stack};
    PtpSlave<Stack, Clock, Traits>      ptp_{eth_.stack};
    MdnsResponder<Stack, Clock, Traits> mdns_{eth_.stack};

    // Without lookups in the traits, nothing: no slot, no socket, none of the querier's code.
    static constexpr bool withMdnsQuerier = Traits::mdnsQueries > 0;

    struct NoMdnsQuerier {
        explicit NoMdnsQuerier(Stack&) {}
    };

    [[no_unique_address]] std::conditional_t<withMdnsQuerier, MdnsResolver, NoMdnsQuerier>
      mdnsQuerier_{eth_.stack};

    LinkEpoch<Eth> epoch_{};
    Lookup         lookup_{};
    time_point     nextRetry_{};
    time_point     ptpReportAt_{};

    bool started_{false};
    bool mdnsStartFailed_{false};
    bool resolverStarted_{false};
    bool resolverChosen_{false};
    bool haveTimeServer_{false};
    bool mdnsReported_{false};
    bool ptpStartFailed_{false};
    bool timeReported_{false};
};

}   // namespace Kvasir::Net
