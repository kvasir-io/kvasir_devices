#pragma once
// Minimal DHCPv4 server (RFC 2131) for small self-hosted networks: an access
// point serving a handful of stations, or a W5500 board acting as the network
// master. One /24-or-smaller pool of consecutive addresses, MAC-keyed leases,
// no persistence (a reboot forgets leases; clients re-request and get their
// old address back while the pool has room).
//
// The server answers from the host's own address configuration: it offers
// host.ip as router and DNS (override via Config) and host.subnet as mask.
// Replies to un-configured clients go out as link broadcasts (bypassing ARP);
// renewals arriving unicast are answered unicast.
//
// Hardware-agnostic: works on any driver exposing the NetStack interface
// (host, udpBind, ipv4 layer) - CYW43 in AP mode and W5500 alike.

#include "kvasir/Net/DhcpMessage.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Ethernet.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/LeasePool.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Tick.hpp"
#include "kvasir/Net/Tlv.hpp"
#include "kvasir/Net/Udp.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <ranges>
#include <span>
#include <utility>

namespace Kvasir::Net {

template<typename Driver, std::size_t MaxLeases = net_traits_of_t<Driver>::dhcpLeases>
struct DhcpServer {
    using Clock      = typename Driver::Clock;
    using Traits     = typename Driver::Traits;
    using time_point = typename Clock::time_point;
    using Socket     = UdpSocket<Driver>;

    static constexpr std::uint16_t serverPort = 67;
    static constexpr std::uint16_t clientPort = 68;

    struct Config {
        Ipv4Address          poolBase{};            // first leasable address
        std::uint8_t         poolSize{MaxLeases};   // consecutive addresses
        std::chrono::seconds leaseTime{12 * 60 * 60};
        Ipv4Address          dns{};   // 0.0.0.0: serve host.ip
    };

    Driver& drv;

    explicit DhcpServer(Driver& driver) : drv{driver} {}

    Config            cfg{};
    UdpSocket<Driver> sock{};
    bool              running{false};
    bool              reportedNoSocket{false};

    // Lease `i` owns address `poolBase + i`. Only the bookkeeping - who holds a
    // slot and until when - is shared with the v6 server; what a slot means as
    // an address, whether it may be handed out and who may give it back are all
    // policy, and stay here. See LeasePool.hpp.
    LeasePool<MacAddress, MaxLeases, time_point> leases{};

    void start(Config config) {
        cfg          = config;
        cfg.poolSize = static_cast<std::uint8_t>(std::min<std::size_t>(cfg.poolSize, MaxLeases));
        running      = true;

        // A configuration is a fresh server. Lease `i` MEANS `poolBase + i`, so
        // entries that outlive a change of pool no longer refer to the
        // addresses they were issued for: they block addresses in the new pool
        // and attribute them to clients from the old one. Restarting an access
        // point on a different subnet did exactly that, and so did the `dhcpd`
        // command with a different size - leases from a pool of one survived
        // into a pool of eight.
        leases.reset(cfg.poolSize);
    }

    // Give the socket back, not just the flag. A stopped server has no business
    // holding a bound port, and service sockets are the resource this device
    // runs out of first - the pool was exactly two short the first time both
    // servers were started, and nothing said so.
    // Leases deliberately SURVIVE a stop, and that is not a leak - which is
    // worth saying because the status output makes it look like one.
    //
    // `dhcpd` on the admin port reports `stopped ... leases 0 v6leases 2` after
    // a suite that finished with v6 traffic, and that reads as state somebody
    // forgot to clean up. It is not: the next `start()` calls `leases.reset()`,
    // so a stop/start pair always forgets, and a stopped server answers
    // nothing (`service()` returns on `!running`) - so a retained lease is
    // unreachable as well as temporary. The counts simply say what the last
    // client did before the server was stopped, per family, which is why the
    // two families' numbers differ after a suite that ends on one of them.
    //
    // Checked on hardware, both families, identical behaviour:
    // after a lease, stop keeps it, start clears it. test_dhcp_server and
    // test_dhcpv6_server assert that symmetry so making one of them tidier
    // than the other cannot pass unnoticed.
    void stop() {
        running = false;
        sock.reset();
    }

    // Started, but is it actually listening? Not the same question.
    //
    // `running` only means start() was called. Binding happens in service(), can
    // fail, and used to fail SILENTLY AND FOR EVER: with the service socket
    // pool exhausted this server reported itself running while every DISCOVER
    // on the link fell through to `udp_dropped_no_socket`. That is exactly the
    // mis-sizing Readiness.md warns about - "whichever service starts last
    // simply never opens" - and the one piece of state meant to reveal it said
    // the server was fine. Anything reporting status must ask this too.
    [[nodiscard]] bool listening() const { return static_cast<bool>(sock); }

    // Tick, not now: see Tick.hpp.
    void service(Tick<Clock> const& tick) {
        auto const now = tick.now;
        if(!running) { return; }
        // A server with no address of its own has nothing to put in the
        // Server Identifier, Router and DNS options: it used to answer
        // anyway, handing every client 0.0.0.0 for all three, and with a
        // zero subnet `leasable()` refused every address while the replies
        // still went out. Wait for the role to
        // configure the host; the sockets and the pool are untouched.
        if(!drv.host.hasIp() || drv.host.subnet.isUnspecified()) { return; }
        if(!sock) {
            sock = drv.openUdp(serverPort, PortClass::service);
            if(!sock) {
                // Once per failure, not once per tick: a socket pool that is
                // full does not empty on its own, and at service rate this
                // would bury every other line in the log.
                if(!reportedNoSocket) {
                    reportedNoSocket = true;
                    NET_LOG_E(
                      "dhcpd: no service socket for port {} - udp.serviceSockets "
                      "is exhausted, so the server is running but deaf",
                      serverPort);
                }
                return;
            }
            reportedNoSocket = false;
            NET_LOG_D("dhcpd: serving {} +{} on {}", cfg.poolBase, cfg.poolSize, drv.host.ip);
        }
        while(auto datagram = sock.receive()) { onMessage(*datagram, now); }
    }

    // How long an OFFERed address is held for the client it was offered to. RFC 2131 section 3.1, step 2: "Servers
    // need not reserve the offered network address, although the protocol will work more efficiently if the server
    // avoids allocating the offered network address to another client." Held for as long as a client sends its
    // REQUEST again (section 3.1, step 5's example: "four times, for a total delay of 60 seconds"); one that does
    // not come back lets it lapse, and one that does is offered the same address (LeasePool::allocate finds its
    // key). No new way to take the pool: a REQUEST alone commits a whole lease.
    static constexpr std::chrono::seconds offerHold{60};

private:
    // BOOTP fixed-field offsets live in namespace bootp (DhcpMessage.hpp).

    struct Request {
        DHCPMessageType          type{DHCPMessageType::discover};   // read only with hasType
        std::array<std::byte, 4> xid{};
        std::array<std::byte, 2> flags{};
        Ipv4Address              ciaddr{};
        MacAddress               mac{};
        Ipv4Address              requested{};
        Ipv4Address              serverId{};
        bool                     hasType{};
        bool                     hasRequested{};
        bool                     hasServerId{};
    };

    // The address lease `index` owns. The pool is consecutive, so this is the
    // base as a number plus the index - and it is spelled once, because every
    // place that recomputed it is a place that could get the base wrong.
    [[nodiscard]] Ipv4Address leaseAddress(std::size_t index) const {
        return fromUint32(toUint32(cfg.poolBase) + static_cast<std::uint32_t>(index));
    }

    static std::optional<Request> parse(std::span<std::byte const> in) {
        if(in.size() < bootp::options || static_cast<Opcode>(in[0]) != Opcode::request
           || static_cast<std::uint8_t>(in[2]) != hardwareAddressLength)
        {
            return std::nullopt;
        }
        if(!std::ranges::equal(in.subspan(bootp::magicCookie, magicCookieBytes.size()),
                               magicCookieBytes))
        {
            return std::nullopt;
        }

        Request request{};
        std::ranges::copy(in.subspan(bootp::transactionId, request.xid.size()),
                          request.xid.begin());
        std::ranges::copy(in.subspan(bootp::flags, request.flags.size()), request.flags.begin());
        std::ranges::copy(in.subspan(bootp::clientAddress, 4), request.ciaddr.octets.begin());
        std::ranges::copy(in.subspan(bootp::clientHardwareAddress, request.mac.octets.size()),
                          request.mac.octets.begin());
        // The reply goes to this address, and a station's is never a group address (IEEE 802): answered, one request
        // sent a unicast IP packet to every member of a group the sender chose, or to the whole link (RFC 1112
        // section 6.4 has a group hardware address only under a group's IP address).
        if(isGroupMac(request.mac)) { return std::nullopt; }

        for(auto const opt : Dhcpv4Options{in.subspan(bootp::options)}) {
            switch(static_cast<DHCPOptions>(opt.code)) {
            case DHCPOptions::messageType:
                if(auto const t = opt.asByte()) {
                    request.type    = static_cast<DHCPMessageType>(*t);
                    request.hasType = true;
                }
                break;
            case DHCPOptions::requestedIPAddress:
                request.hasRequested = opt.copyTo(std::span{request.requested.octets});
                break;
            case DHCPOptions::serverIdentifier:
                request.hasServerId = opt.copyTo(std::span{request.serverId.octets});
                break;
            default: break;
            }
        }
        return request.hasType ? std::optional{request} : std::nullopt;
    }

    // ---- lease pool --------------------------------------------------------
    [[nodiscard]] std::optional<std::size_t> leaseIndexFor(Ipv4Address address) const {
        auto const base    = toUint32(cfg.poolBase);
        auto const numeric = toUint32(address);
        if(numeric < base || numeric >= base + cfg.poolSize) { return std::nullopt; }
        return static_cast<std::size_t>(numeric - base);
    }

    // The mirror of the check the CLIENT makes on an offer - see
    // isUsableHostAddress in Address.hpp, and the note there about why the
    // subnet broadcast is the dangerous one.
    //
    // The pool is `poolBase` plus a count, and nothing constrains where that
    // lands. A pool of 192.0.2.200 + 60 runs to 192.0.2.259: it hands out
    // the subnet's broadcast address on the way, and then walks off the end of
    // the subnet entirely. Refusing an address here costs one lease out of the
    // pool; handing it out makes a client answer for all of its neighbours.
    //
    // Screened per candidate rather than validated once in start(), because a
    // pool whose base is fine and whose tail is not is the likely mistake.
    [[nodiscard]] bool leasable(std::size_t index) const {
        return isUsableHostAddress(leaseAddress(index), drv.host.subnet);
    }

    [[nodiscard]] std::optional<std::size_t> allocate(MacAddress mac,
                                                      time_point now) const {
        return leases.allocate(mac, now, [this](std::size_t index) { return leasable(index); });
    }

    void commit(std::size_t index,
                MacAddress  mac,
                time_point  now) {
        leases.commit(index, mac, now + cfg.leaseTime);
    }

    // ---- request handling --------------------------------------------------
    void onMessage(typename Socket::Datagram& d,
                   time_point                 now) {
        auto const req = parse(d.pkt.data());
        if(!req) { return; }

        switch(req->type) {
        case DHCPMessageType::discover:
            if(auto const i = allocate(req->mac, now)) {
                // The offered address is held for the client (offerHold): offered to the next one too, two
                // clients that DISCOVER together were offered the same address, and the one whose REQUEST came
                // second was NAKed - a NAK and a DISCOVER round each time, and one REQUEST lost then cost a
                // second NAK and its client's wait after two NAKs in a row (DhcpClient::nakWait).
                if(!leases.used(*i, now)) {
                    leases.commit(*i,
                                  req->mac,
                                  now + std::min<std::chrono::seconds>(offerHold, cfg.leaseTime));
                }
                NET_LOG_D("dhcpd: offer {}", leaseAddress(*i));
                reply(*req, DHCPMessageType::offer, leaseAddress(*i), d);
            } else {
                ++drv.host.stats.dhcpServerPoolExhausted;
                NET_LOG_D("dhcpd: pool exhausted");
            }
            break;

        case DHCPMessageType::request:
            {
                // a REQUEST naming another server means the client chose
                // someone else - stay silent
                if(req->hasServerId && req->serverId != drv.host.ip) { break; }
                Ipv4Address const want = req->hasRequested ? req->requested : req->ciaddr;
                auto const        i    = leaseIndexFor(want);
                // `leasable` is checked HERE and not only in allocate(), because
                // this path never goes through allocate() at all. RFC 2131
                // section 4.3.2: a client in INIT-REBOOT sends a REQUEST with no
                // preceding DISCOVER, naming the address it wants - so screening
                // only what we OFFER leaves the address a client simply asks for
                // unscreened, which is the half that matters.
                bool const free
                  = i && leasable(*i) && (!leases.used(*i, now) || leases.holder(*i) == req->mac);
                if(i && free) {
                    commit(*i, req->mac, now);
                    NET_LOG_D("dhcpd: ack {} for {}", want, req->mac);
                    reply(*req, DHCPMessageType::ack, want, d);
                } else {
                    NET_LOG_D("dhcpd: nak {}", want);
                    reply(*req, DHCPMessageType::nak, Ipv4Address{}, d);
                }
            }
            break;

        case DHCPMessageType::release:
        case DHCPMessageType::decline:
            // Not addressed to us: RFC 2131 section 4.4.4 has the client name
            // the server it is releasing FROM, and section 4.4.1 says a server
            // ignores what is addressed elsewhere. The REQUEST case above has
            // made this check since it was written; these two never did, and
            // they are the cases where it costs something. With a second DHCP
            // server on the link - the ordinary situation - a client releasing
            // the OTHER server's lease had its lease here freed too, on nothing
            // but a hardware address match.
            if(req->hasServerId && req->serverId != drv.host.ip) { break; }

            if(auto const i
               = req->hasRequested ? leaseIndexFor(req->requested) : leaseIndexFor(req->ciaddr))
            {
                // The hardware address must match for BOTH, and that is the
                // rest of the authorisation. This read `mac matches OR the
                // message is a DECLINE`, so a DECLINE was acted on without
                // checking who sent it: any client could walk the pool with one
                // DECLINE per address, wipe every lease and keep the whole
                // network out of service, repeatable every 300 s. A DECLINE
                // means "the address YOU GAVE ME is already in use", so it is
                // only meaningful from the client holding it.
                if(leases.holder(*i) == req->mac) {
                    // a DECLINE poisons the address for a while (someone squats
                    // on it); a RELEASE frees it immediately
                    if(req->type == DHCPMessageType::decline) {
                        leases.decline(*i, now + std::chrono::seconds{300});
                    } else {
                        leases.release(*i);
                    }
                }
            }
            break;

        case DHCPMessageType::inform: reply(*req, DHCPMessageType::ack, Ipv4Address{}, d); break;

        default: break;
        }
    }

    void reply(Request const&             req,
               DHCPMessageType            type,
               Ipv4Address                yiaddr,
               typename Socket::Datagram& d) {
        std::array<std::byte, 300> storage{};
        auto const                 replyBytes = std::span<std::byte>{storage};
        replyBytes[0] = static_cast<std::byte>(std::to_underlying(Opcode::reply));
        replyBytes[1] = static_cast<std::byte>(std::to_underlying(HType::ethernet));
        replyBytes[2] = static_cast<std::byte>(hardwareAddressLength);
        std::ranges::copy(req.xid, replyBytes.begin() + bootp::transactionId);
        std::ranges::copy(req.flags, replyBytes.begin() + bootp::flags);
        std::ranges::copy(yiaddr.octets, replyBytes.begin() + bootp::yourAddress);
        std::ranges::copy(req.mac.octets, replyBytes.begin() + bootp::clientHardwareAddress);
        std::ranges::copy(magicCookieBytes, replyBytes.begin() + bootp::magicCookie);

        Ipv4Address const dns = !cfg.dns.isUnspecified() ? cfg.dns : drv.host.ip;

        Dhcpv4OptionWriter options{replyBytes.subspan(bootp::options)};
        auto const         putIp = [&](DHCPOptions code, Ipv4Address ip) {
            options.put(std::to_underlying(code), ip.octets);
        };

        options.putByte(std::to_underlying(DHCPOptions::messageType), std::to_underlying(type));
        putIp(DHCPOptions::serverIdentifier, drv.host.ip);
        if(type != DHCPMessageType::nak) {
            // Option 51 is uint32 seconds on the wire (RFC 2132 section 9.2).
            // Not on the answer to an INFORM: RFC 2131 section 4.3.5, the
            // client already has an address and is asking for configuration,
            // and "the server MUST NOT send a lease expiration time".
            if(req.type != DHCPMessageType::inform) {
                options.putBigEndian<std::uint32_t>(
                  std::to_underlying(DHCPOptions::ipAddressLeaseTime),
                  static_cast<std::uint32_t>(cfg.leaseTime.count()));
            }
            putIp(DHCPOptions::subnetMask, drv.host.subnet);
            putIp(DHCPOptions::router, drv.host.ip);
            putIp(DHCPOptions::dnsNameServers, dns);
        }
        // Refuse, don't truncate: a reply whose options did not fit would go
        // out missing options and its End marker, and every client discards it.
        if(!options.finish()) {
            NET_LOG_D("dhcpd: reply would not fit - refusing to send a partial one");
            return;
        }

        std::span<std::byte const> const payload{replyBytes.data(),
                                                 bootp::options + options.size()};

        // Renewals arrive unicast from a configured client: answer unicast.
        // Otherwise the client has no address yet - per RFC 2131 the reply is
        // L2-unicast to its hardware address, unless it asked for broadcast
        // (or we NAK, which always goes to everyone).
        bool const wantsBroadcast = (static_cast<std::uint8_t>(req.flags[0]) & 0x80) != 0;
        if(!req.ciaddr.isUnspecified() && d.from.ip.isV4() && d.from.ip.v4() == req.ciaddr) {
            (void)sock.reply(d, payload);
        } else {
            bool const bcast
              = wantsBroadcast || type == DHCPMessageType::nak || yiaddr.isUnspecified();
            (void)udpSendBroadcast<Clock>(drv.ipv4,
                                          drv.host.ip,
                                          bcast ? Ipv4Address{"255.255.255.255"} : yiaddr,
                                          serverPort,
                                          clientPort,
                                          payload,
                                          bcast ? broadcastMac : req.mac);
        }
    }
};

}   // namespace Kvasir::Net
