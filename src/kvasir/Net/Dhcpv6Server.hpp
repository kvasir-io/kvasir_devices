#pragma once
// Minimal stateful DHCPv6 server (RFC 8415) - the IPv6 counterpart to
// DhcpServer for small self-hosted networks. Hands out one IA_NA address per
// client from a pool of consecutive addresses; leases are kept under a keyed
// hash of the client DUID. Supports the two-message rapid-commit exchange as
// well as the four-message SOLICIT/ADVERTISE/REQUEST/REPLY flow, plus
// RENEW/REBIND/CONFIRM/RELEASE.
//
// Listens on UDP 547; the caller must join ff02::1:2 (all DHCP servers) so
// multicast solicits arrive. Replies go unicast to the client's link-local
// source address, so no relay support is needed (single-link networks only).
//
// Note: clients only try DHCPv6 when a Router Advertisement sets the Managed
// flag - pair this with the RouterAdvertiser when acting as an access point.

#include "kvasir/Net/Dhcpv6Message.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/LeasePool.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Tick.hpp"
#include "kvasir/Net/Tlv.hpp"
#include "kvasir/Net/Udp.hpp"

#include <algorithm>
#include <array>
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
struct Dhcpv6Server {
    using Clock      = typename Driver::Clock;
    using Traits     = typename Driver::Traits;
    using time_point = typename Clock::time_point;
    using Socket     = UdpSocket<Driver>;

    static constexpr std::uint16_t serverPort = 547;
    static constexpr std::uint16_t clientPort = 546;

    struct Config {
        Ipv6Address          poolBase{};   // first leasable address
        std::uint8_t         poolSize{MaxLeases};
        std::chrono::seconds validLifetime{12 * 60 * 60};
    };

    Driver& drv;

    explicit Dhcpv6Server(Driver& driver) : drv{driver} {}

    Config            cfg{};
    UdpSocket<Driver> sock{};
    bool              running{false};
    bool              reportedNoSocket{false};

    // Lease `i` owns address poolBase + i; clients are told apart by the key
    // of their DUID (clientKey), which is the pool's key. The bookkeeping
    // itself - who holds which slot until when - is the shared LeasePool.
    using Leases = LeasePool<std::uint64_t, MaxLeases, time_point>;

    Leases leases{};

    void start(Config config) {
        cfg          = config;
        cfg.poolSize = static_cast<std::uint8_t>(std::min<std::size_t>(cfg.poolSize, MaxLeases));
        running      = true;

        // A (re)configuration is a fresh pool - see LeasePool::reset. Here a
        // stale lease is worse than in v4: it is held against a DUID's key, so
        // it is attributed to a client identity that may not even be on this
        // link any more.
        leases.reset(cfg.poolSize);
    }

    // Leases deliberately SURVIVE a stop, and that is not a leak - which is
    // worth saying because the status output makes it look like one.
    //
    // A stopped server whose status reports `leases 0 v6leases 2` after a run
    // that finished with v6 traffic reads as state somebody forgot to clean
    // up. It is not: the next `start()` calls `leases.reset()`,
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

    // See the note on DhcpServer::listening(): `running` says start() was
    // called, not that a socket was ever obtained. The v4 server reported
    // itself running while deaf on real hardware; this one is bound the same
    // way and would have done the same thing.
    [[nodiscard]] bool listening() const { return static_cast<bool>(sock); }

    // Tick, not now: see Tick.hpp.
    void service(Tick<Clock> const& tick) {
        auto const now = tick.now;
        if(!running) { return; }
        if(!sock) {
            sock = drv.openUdp(serverPort, PortClass::service);
            if(!sock) {
                if(!reportedNoSocket) {
                    reportedNoSocket = true;
                    NET_LOG_E(
                      "dhcpd6: no service socket for port {} - udp.serviceSockets "
                      "is exhausted, so the server is running but deaf",
                      serverPort);
                }
                return;
            }
            reportedNoSocket = false;
            NET_LOG_D("dhcpd6: serving {} +{}", cfg.poolBase, cfg.poolSize);
        }
        while(auto datagram = sock.receive()) { onMessage(*datagram, now); }
    }

private:
    struct Request {
        Dhcpv6MessageType          type{Dhcpv6MessageType::solicit};   // parse() sets it first
        std::array<std::byte, 3>   xid{};
        std::span<std::byte const> clientId{};   // raw option value (into rx buffer)
        std::uint32_t              iaid{};
        bool                       hasIaNa{};
        // The IA Address inside the IA_NA, when the client named one
        // (DECLINE, CONFIRM, RELEASE, RENEW do).
        Ipv6Address iaAddress{};
        bool        hasIaAddress{};
        bool        rapidCommit{};
        bool        serverIdMatches{};
        bool        hasServerId{};
    };

    // The pool's key for a client: SipHash-2-4 of its DUID under the stack's
    // secret (Isn.hpp). RFC 8415 section 11: servers "MUST only compare DUIDs
    // for equality". The key was an unkeyed 32-bit FNV-1a, for which two
    // DUIDs that collide take a PC a few minutes to find, and the two clients
    // were then one: the second was given the first one's address and could
    // renew, decline or release it. Without the secret nobody can find two
    // DUIDs with one key, and two of a pool's clients share one by chance
    // with odds of the number of pairs in 2^64. Keeping each DUID - up to
    // 130 octets a lease - would make it exact at nine times the lease
    // table's RAM; the 64-bit key costs none over the 32-bit one (the expiry
    // beside it pads a lease to 16 bytes either way).
    [[nodiscard]] std::uint64_t clientKey(std::span<std::byte const> duid) const {
        return sipHash24(drv.host.secret, duid);
    }

    [[nodiscard]] std::optional<Request> parse(std::span<std::byte const> message) const {
        if(message.size() < dhcpv6_header::minimumSize) { return std::nullopt; }
        Request request{};
        request.type = static_cast<Dhcpv6MessageType>(message[dhcpv6_header::messageType]);
        std::ranges::copy(message.subspan(dhcpv6_header::transactionId, request.xid.size()),
                          request.xid.begin());

        auto const duid = makeDuidLl(drv.host.mac);
        for(auto const opt : Dhcpv6Options{message.subspan(dhcpv6_header::options)}) {
            switch(static_cast<Dhcpv6Option>(opt.code)) {
            case Dhcpv6Option::clientId:
                // RFC 8415 section 11.1 caps a DUID at MaxDuidOctets (130 on
                // the wire, see Dhcpv6Message.hpp). Refused HERE rather than
                // when the reply is built, because by then a lease has already
                // been committed: the reply copies the client id back (section
                // 16), one past the cap does not fit the reply buffer - the
                // 200 bytes below hold a full reply with exactly a cap-sized
                // DUID - and what went out was a REPLY with no Client
                // Identifier at all. Every client discards that, so the address
                // was spent and never used - one leaked per attempt, and the
                // client retries for ever.
                if(opt.value.size() > maxDuidOctets) { return std::nullopt; }
                request.clientId = opt.value;
                break;
            case Dhcpv6Option::serverId:
                request.hasServerId     = true;
                request.serverIdMatches = std::ranges::equal(opt.value, duid);
                break;
            case Dhcpv6Option::iaNa:
                if(opt.value.size() >= ia_na::headerSize) {
                    request.iaid    = *opt.asBigEndian<std::uint32_t>();
                    request.hasIaNa = true;
                    for(auto const sub : Dhcpv6Options{opt.value.subspan(ia_na::options)}) {
                        if(static_cast<Dhcpv6Option>(sub.code) == Dhcpv6Option::iaAddr
                           && sub.value.size() >= ia_addr::size)
                        {
                            request.iaAddress    = Ipv6Address{sub.value.first<16>()};
                            request.hasIaAddress = true;
                        }
                    }
                }
                break;
            case Dhcpv6Option::rapidCommit: request.rapidCommit = true; break;
            default:                        break;
            }
        }
        return request.clientId.empty() ? std::nullopt : std::optional{request};
    }

    // Lease `index` owns poolBase + index; the pool never crosses a /120, so
    // only the last octet moves.
    // How long a declined address sits out, as for the v4 server.
    static constexpr std::chrono::minutes declinePoison{5};

    // The pool slot `address` belongs to, if it is one of ours.
    [[nodiscard]] std::optional<std::size_t> poolIndex(Ipv6Address address) const {
        if(!address.sharesPrefix64(cfg.poolBase)) { return std::nullopt; }
        for(std::size_t i = 0; i < cfg.poolSize; ++i) {
            if(leaseAddress(i) == address) { return i; }
        }
        return std::nullopt;
    }

    [[nodiscard]] bool inPool(Ipv6Address address) const { return poolIndex(address).has_value(); }

    [[nodiscard]] Ipv6Address leaseAddress(std::size_t index) const {
        Ipv6Address address = cfg.poolBase;
        auto const  last    = std::to_integer<std::size_t>(address.bytes[15]) + index;
        address.bytes[15]   = static_cast<std::byte>(last);
        return address;
    }

    // Whether lease `index` names an address a client may actually hold.
    //
    // The mirror of DhcpServer::leasable, and it exists for the same reason:
    // the pool is `poolBase` plus a count and nothing constrains where that
    // lands. leaseAddress() moves only the last octet and truncates, so a pool
    // based at ...::fa with eight leases runs fa, fb ... ff and then WRAPS to
    // ...::00 and ...::01. The comment above leaseAddress promises the pool
    // never crosses a /120; this is what makes that true instead of hopeful.
    //
    // ...::00 is the worse half of the wrap. RFC 4291 section 2.6.1 reserves
    // the address whose interface identifier is all zeroes as the subnet-router
    // anycast address, which every router on the link must answer to - so
    // handing it to a client puts a host where the routers are.
    [[nodiscard]] bool leasable(std::size_t index) const {
        auto const base = std::to_integer<std::size_t>(cfg.poolBase.bytes[15]);
        if(base + index > 0xffU) { return false; }

        auto const address     = leaseAddress(index);
        auto const interfaceId = std::span<std::byte const>{address.bytes}.subspan(8);
        return !std::ranges::all_of(interfaceId,
                                    [](std::byte octet) { return octet == std::byte{0}; });
    }

    // The slot to offer this client, screened by `leasable` on both the
    // already-holds-it and the take-a-free-one path (LeasePool::allocate).
    [[nodiscard]] std::optional<std::size_t> allocate(std::uint64_t client,
                                                      time_point    now) const {
        return leases.allocate(client, now, [this](std::size_t index) { return leasable(index); });
    }

    void onMessage(typename Socket::Datagram& d,
                   time_point                 now) {
        auto const req = parse(d.pkt.data());
        if(!req) { return; }
        auto const client = clientKey(req->clientId);

        switch(req->type) {
        case Dhcpv6MessageType::solicit:
            if(auto const i = allocate(client, now)) {
                // reply() is handed the index, not `i`: an optional built from
                // a plain index is known engaged there (48 B smaller at -Oz)
                std::size_t const lease     = *i;
                bool const        commitNow = req->rapidCommit;
                if(commitNow) { leases.commit(lease, client, now + cfg.validLifetime); }
                reply(*req,
                      commitNow ? Dhcpv6MessageType::reply : Dhcpv6MessageType::advertise,
                      lease,
                      d);
            } else {
                // RFC 8415 section 18.3.1: an Advertise carrying only the two
                // identifiers and a top-level NoAddrsAvail. Silence here
                // leaves a client on a full pool retransmitting for ever.
                reply(*req,
                      Dhcpv6MessageType::advertise,
                      std::nullopt,
                      d,
                      Refusal{Dhcpv6StatusCode::noAddrsAvail, /*insideIa=*/false});
            }
            break;

        case Dhcpv6MessageType::request:
        case Dhcpv6MessageType::renew:
            if(req->hasServerId && !req->serverIdMatches) { break; }
            [[fallthrough]];
        case Dhcpv6MessageType::rebind:
            if(auto const i = allocate(client, now)) {
                std::size_t const lease = *i;   // a plain index, as above
                leases.commit(lease, client, now + cfg.validLifetime);
                NET_LOG_D("dhcpd6: lease {} ({})",
                          leaseAddress(lease),
                          std::to_underlying(req->type));
                reply(*req, Dhcpv6MessageType::reply, lease, d);
            } else if(req->type == Dhcpv6MessageType::request) {
                // Section 18.3.2: a Reply whose IA_NA carries NoAddrsAvail.
                reply(*req,
                      Dhcpv6MessageType::reply,
                      std::nullopt,
                      d,
                      Refusal{Dhcpv6StatusCode::noAddrsAvail, /*insideIa=*/true});
            } else if(req->type == Dhcpv6MessageType::renew) {
                // Section 18.3.4: no binding for this IA - NoBinding in the
                // IA, and the client starts over with a Solicit. A Rebind
                // (section 18.3.5) with nothing to say stays silent: it is
                // addressed to every server, and one that knows nothing
                // about the client must not speak for the one that does.
                reply(*req,
                      Dhcpv6MessageType::reply,
                      std::nullopt,
                      d,
                      Refusal{Dhcpv6StatusCode::noBinding, /*insideIa=*/true});
            }
            break;

        case Dhcpv6MessageType::confirm:
            // RFC 8415 section 18.3.3: Success if every address the client
            // names is appropriate for this link, NotOnLink if any is not,
            // and NO reply when the server cannot tell. This used to answer
            // with a bare REPLY carrying neither.
            if(!req->hasIaAddress) { break; }
            reply(*req,
                  Dhcpv6MessageType::reply,
                  std::nullopt,
                  d,
                  Refusal{inPool(req->iaAddress) ? Dhcpv6StatusCode::success
                                                 : Dhcpv6StatusCode::notOnLink,
                          /*insideIa=*/false});
            break;

        case Dhcpv6MessageType::decline:
            // Section 18.3.8: the client found the address in use. Take it
            // out of the pool for the poison window and acknowledge. It was
            // swallowed by `default:`, so the address stayed leased to the
            // client that had just said it could not use it.
            if(!req->hasServerId || !req->serverIdMatches) { break; }
            if(req->hasIaAddress) {
                if(auto const index = poolIndex(req->iaAddress)) {
                    if(leases.used(*index, now) && leases.holder(*index) == client) {
                        leases.decline(*index, now + declinePoison);
                        NET_LOG_W("dhcpd6: {} declined by its client - poisoned", req->iaAddress);
                    }
                }
            }
            reply(*req,
                  Dhcpv6MessageType::reply,
                  std::nullopt,
                  d,
                  Refusal{Dhcpv6StatusCode::success, /*insideIa=*/false});
            break;

        case Dhcpv6MessageType::informationRequest:
            reply(*req, Dhcpv6MessageType::reply, std::nullopt, d);
            break;

        case Dhcpv6MessageType::release:
            // RFC 8415 section 18.3.7: a RELEASE carries a Server Identifier
            // and a server discards one that names somebody else. Solicits
            // arrive on ff02::1:2, which reaches EVERY DHCPv6 server on the
            // link, so without this a client releasing its lease with another
            // server on the same link drops its lease with us too - and the
            // address goes back in the pool while the client is still using it.
            if(!req->hasServerId || !req->serverIdMatches) { break; }
            {
                // One IA per client here, so "a binding for the IA" is "this client holds a lease". Read
                // before the release below takes it away.
                bool const bound = leases.find(client, now).has_value();
                // Same section: a lease is freed when the Release names it AND this client holds it - "the
                // server ignores leases not assigned to the IAs". A Release used to free whatever the client
                // held, whichever address it named, and one naming none at all.
                if(req->hasIaAddress) {
                    if(auto const index = poolIndex(req->iaAddress)) {
                        if(leases.used(*index, now) && leases.holder(*index) == client) {
                            leases.release(*index);
                            NET_LOG_D("dhcpd6: {} released", req->iaAddress);
                        }
                    }
                }
                // The Reply says Success; an IA the server has no binding for comes back with NoBinding
                // inside it and nothing else.
                reply(*req,
                      Dhcpv6MessageType::reply,
                      std::nullopt,
                      d,
                      bound || !req->hasIaNa
                        ? Refusal{Dhcpv6StatusCode::success, /*insideIa=*/false}
                        : Refusal{Dhcpv6StatusCode::noBinding, /*insideIa=*/true});
            }
            break;

        default: break;
        }
    }

    // Why a reply carries no address. Where the Status Code sits depends on
    // the message: an Advertise refusing everything puts it at the top level,
    // a Reply refusing one IA puts it inside that IA_NA (RFC 8415 sections
    // 18.3.1 and 18.3.2).
    struct Refusal {
        Dhcpv6StatusCode code;
        bool             insideIa;
    };

    void reply(Request const&             req,
               Dhcpv6MessageType          type,
               std::optional<std::size_t> leaseIdx,
               typename Socket::Datagram& d,
               std::optional<Refusal>     refusal = std::nullopt) {
        std::array<std::byte, 200> storage{};
        auto const                 replyBytes = std::span<std::byte>{storage};
        // message type, then the client's three-byte transaction id
        replyBytes[dhcpv6_header::messageType] = static_cast<std::byte>(type);
        std::ranges::copy(req.xid, replyBytes.begin() + dhcpv6_header::transactionId);
        constexpr std::size_t headerSize = dhcpv6_header::options;

        Dhcpv6OptionWriter options{replyBytes.subspan(headerSize)};
        options.put(Dhcpv6Option::clientId, req.clientId);
        options.put(Dhcpv6Option::serverId, makeDuidLl(drv.host.mac));
        if(req.rapidCommit && type == Dhcpv6MessageType::reply) {
            options.putEmpty(Dhcpv6Option::rapidCommit);
        }

        if(leaseIdx) {
            // IA_NA{iaid, t1, t2, IAADDR{addr, preferred, valid}}: the IA
            // Address is a nested option, so its own four-octet header sits
            // between the two fixed layouts.
            constexpr std::size_t addressOption = ia_na::options + Dhcpv6Tlv::headerSize;

            std::array<std::byte, addressOption + ia_addr::size> storageIa{};
            auto const ia = std::span<std::byte>{storageIa};
            storeBigEndian<std::uint32_t>(ia, ia_na::iaid, req.iaid);
            // RFC 8415 section 21.4 recommends T1 = 0.5 and T2 = 0.8 of the
            // shortest preferred lifetime; preferred == valid below. All four
            // wire fields are uint32 seconds.
            auto const valid = static_cast<std::uint32_t>(cfg.validLifetime.count());
            storeBigEndian<std::uint32_t>(ia, ia_na::t1, valid / 2);
            storeBigEndian<std::uint32_t>(ia, ia_na::t2, valid * 4 / 5);
            Dhcpv6Tlv::writeHeader(ia.subspan(ia_na::options),
                                   std::to_underlying(Dhcpv6Option::iaAddr),
                                   ia_addr::size);

            auto const address = ia.subspan(addressOption);
            std::ranges::copy(leaseAddress(*leaseIdx).bytes, address.begin() + ia_addr::address);
            storeBigEndian<std::uint32_t>(address, ia_addr::preferred, valid);
            storeBigEndian<std::uint32_t>(address, ia_addr::valid, valid);
            options.put(Dhcpv6Option::iaNa, ia);
        } else if(refusal && refusal->insideIa) {
            // IA_NA{iaid, t1 = 0, t2 = 0, StatusCode{code, text}}: the
            // client's IAID so it can match the refusal to its request, and
            // no timers because there is nothing to renew.
            constexpr std::size_t statusOption = ia_na::options + Dhcpv6Tlv::headerSize;
            auto const            status       = makeStatusCode(refusal->code);

            std::array<std::byte, statusOption + status.size()> storageIa{};
            auto const ia = std::span<std::byte>{storageIa};
            storeBigEndian<std::uint32_t>(ia, ia_na::iaid, req.iaid);
            Dhcpv6Tlv::writeHeader(ia.subspan(ia_na::options),
                                   std::to_underlying(Dhcpv6Option::statusCode),
                                   static_cast<std::uint16_t>(status.size()));
            std::ranges::copy(status, ia.begin() + statusOption);
            options.put(Dhcpv6Option::iaNa, ia);
        } else if(refusal) {
            options.put(Dhcpv6Option::statusCode, makeStatusCode(refusal->code));
        }
        // TlvWriter refuses to overflow and records it, and its own comment says
        // "the caller checks ok() once at the end instead of testing every
        // put()" - which this caller was not doing, so a refused option went
        // out as a reply missing it.
        //
        // The reachable case is handled in parse() now (an over-long client
        // DUID), because by the time we are here a lease has been committed and
        // there is nothing useful to do about it. This stays as the backstop
        // for the next option somebody adds without counting the bytes.
        if(!options.ok()) {
            NET_LOG_D("dhcpd6: reply would not fit - refusing to send a partial one");
            return;
        }
        auto const total = headerSize + options.size();

        // From the address the client asked: the group's requests are answered from our link-local address,
        // one sent to an address of ours from that address.
        (void)sock.reply(d, std::span<std::byte const>{replyBytes.first(total)});
    }
};

}   // namespace Kvasir::Net
