#pragma once
#include "kvasir/Net/DnsMessage.hpp"
#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/EphemeralPort.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/FrameWriter.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Tick.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// A stub DNS resolver.
//
// "Stub" means it asks a configured recursive server and believes the answer;
// it does not walk the delegation chain itself. That is what every device on a
// normal network does, and it is what the DHCP-supplied server is for.
//
// Believing the answer is the problem. A DNS response is an unauthenticated
// UDP datagram, so anyone who can guess the query's identifying fields can
// answer before the real server does and point a name wherever they like. A
// stub resolver's security is therefore almost entirely about how hard those
// fields are to guess:
//
//   * a random 16-bit transaction ID,
//   * a random source port (this is the other 16 bits, and the reason
//     off-path DNS poisoning got dramatically harder in 2008),
//   * and refusing anything whose source address, port, ID, or question
//     section does not match what we asked.
//
// Without the random port there are only 65536 possibilities and a flood of
// forged replies wins in seconds. Both are drawn from the stack's 128-bit
// key, the one that keys the TCP initial sequence numbers (Isn.hpp).
//
// The API is poll-based rather than callback-based: `resolve()` returns a
// handle, and the application asks it for a result whenever it likes. Nothing
// is stored that could dangle, and no callback fires from inside the stack.
//
// There is a start() but deliberately no stop(): the socket is opened per
// exchange and service() returns it to the pool as soon as no query slot is
// busy, so an idle resolver holds nothing a stop() could release. On link
// loss, HostServices::reset() gives the outstanding query slot back - the one
// thing that would otherwise keep the socket alive.
// ---------------------------------------------------------------------------

enum class DnsStatus : std::uint8_t {
    idle,       // free slot
    pending,    // question sent, waiting
    resolved,   // `address` is valid
    notFound,   // NXDOMAIN: the name does not exist (RFC 2308 section 2.1)
    noData,     // NODATA: the name exists, with no address of this family (RFC 2308 section 2.2)
    truncated,   // the answer did not fit a datagram (TC), and asking again over TCP brought none either
    failed,     // malformed reply, a referral, or the server refused
    timedOut,   // no usable answer within the retry budget
};

// A token identifying one lookup. Carries a generation so a stale token cannot
// read a slot that has since been reused for someone else's query.
struct DnsHandle {
    std::uint8_t  slot{0xff};
    std::uint16_t generation{0};

    [[nodiscard]] bool valid() const { return slot != 0xff; }
};

template<typename Client>
class DnsLookup;

template<typename Stack, ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct DnsClient {
    using time_point = typename Clock::time_point;

    explicit DnsClient(Stack& stack) : stack_{stack} {}

    // Whether a server is configured. DHCP fills this in; the application may
    // also set it directly. Same predicate, same spelling as SntpClient's.
    [[nodiscard]] bool configured() const {
        return !(server_.isV4() && server_.v4().isUnspecified());
    }

    // The port is a parameter because a resolver is not always on 53: a
    // split-horizon setup can put one anywhere, and a host test needs to run
    // one on a port it can bind without privileges. Default unchanged.
    void setServer(IpAddr        server,
                   std::uint16_t port = Traits::dnsServerPort) {
        server_     = server;
        serverPort_ = port;
    }

    // A second resolver, tried when the first does not answer. A device with
    // one configured resolver that is down has no second chance until DHCP
    // hands it a different one. Each query
    // alternates between the two on every retransmission, so one dead
    // server costs one timeout, not the whole budget.
    void setFallbackServer(IpAddr        server,
                           std::uint16_t port = Traits::dnsServerPort) {
        fallback_     = server;
        fallbackPort_ = port;
    }

    [[nodiscard]] IpAddr server() const { return server_; }

    [[nodiscard]] IpAddr fallbackServer() const { return fallback_; }

    [[nodiscard]] std::uint16_t serverPort() const { return serverPort_; }

    // Start a lookup. Returns an invalid handle when every slot is busy or the
    // name is not a legal domain name. Discarding the handle leaks the query
    // slot until its retry budget expires - hence nodiscard.
    [[nodiscard]] DnsHandle resolve(std::string_view name,
                                    bool             wantV6 = false) {
        auto const now     = Clock::now();
        auto const encoded = DnsName::fromText(name);
        if(!encoded) { return DnsHandle{}; }

        // Serve from cache first: the whole point of the TTL is to not ask
        // again. A cached name error answers every type of its name, an address
        // or a NODATA only its own (RFC 2308 section 5).
        for(auto& e : cache_) {
            if(!e.valid || !(e.name == *encoded)) { continue; }
            if(e.kind != CacheKind::nameError && e.isV6 != wantV6) { continue; }
            if(now >= e.expiry) {
                e.valid = false;   // expired: RFC 2308 section 5, "MUST NOT be used again"
                continue;
            }
            Query* query = allocate();
            if(query == nullptr) { return DnsHandle{}; }
            query->status  = statusOf(e.kind);
            query->address = e.address;
            query->name    = *encoded;
            return handleFor(*query);
        }

        Query* query = allocate();
        if(query == nullptr) { return DnsHandle{}; }
        // Opened on demand, and on a new port each time the resolver goes idle.
        start();
        if(!port_) {
            query->status = DnsStatus::idle;
            return DnsHandle{};
        }
        query->name    = *encoded;
        query->wantV6  = wantV6;
        query->status  = DnsStatus::pending;
        query->tries   = 0;
        query->plain   = false;
        query->overTcp = false;
        arm(*query, now);
        sendQuestion(*query, now);
        return handleFor(*query);
    }

    // The owning form of resolve(): see DnsLookup. Prefer it.
    [[nodiscard]] DnsLookup<DnsClient> lookup(std::string_view name,
                                              bool             wantV6 = false) {
        return {*this, resolve(name, wantV6)};
    }

    [[nodiscard]] DnsStatus status(DnsHandle handle) const {
        Query const* query = get(handle);
        return (query == nullptr) ? DnsStatus::idle : query->status;
    }

    [[nodiscard]] std::optional<IpAddr> address(DnsHandle handle) const {
        Query const* query = get(handle);
        if(query == nullptr || query->status != DnsStatus::resolved) { return std::nullopt; }
        return query->address;
    }

    // Give the slot back. A resolved address must be copied out first.
    void release(DnsHandle handle) {
        Query* query = get(handle);
        if(query == nullptr) { return; }
        query->status = DnsStatus::idle;
        ++query->generation;
    }

    // Retransmit and time out. Call from the slow service tick.
    // Tick, not now: see Tick.hpp.
    void service(Tick<Clock> const& tick) {
        auto const now = tick.now;
        // Before the socket is asked for: an exchange whose lookup the application gave up has to end as well.
        if constexpr(Traits::dnsOverTcp) { serviceTcp(now); }
        if(!port_) { return; }
        drain(now);

        // Give the socket back once nothing is outstanding. A resolver that
        // holds a port for the life of the device occupies a socket that other
        // services could be using, for the sake of a few queries a day - and
        // the next query gets a *fresh* random port, which is exactly what the
        // anti-spoofing argument wants: one guessable port reused for every
        // lookup is half the entropy thrown away.
        if(!busy()) { port_ = UdpSocket<Stack>{}; }

        for(auto& q : queries_) {
            if(q.status != DnsStatus::pending) { continue; }
            // On a connection now: serviceTcp, with a deadline of its own.
            if(q.overTcp) { continue; }
            if(now < q.retryAt) { continue; }
            if(q.tries >= Traits::dnsRetries) {
                q.status = DnsStatus::timedOut;
                continue;
            }
            arm(q, now);
            sendQuestion(q, now);
        }
    }

    // Open the socket. Separate from the constructor because it needs the
    // stack to be up, and because the source port is drawn from entropy that
    // is only seeded once the application has started.
    // Forget every cached answer.
    //
    // Called when the link changes, because a cached answer belongs to the
    // network it was learned on. A public name resolves the same everywhere and
    // survives the move harmlessly; a PRIVATE one does not - split-horizon DNS
    // is the normal arrangement, so `nas.home` or a local time server cached on
    // one network points at the wrong host on the next, and the device reports
    // it as resolved.
    //
    // Found by moving a device onto a link whose DNS server answers nothing at
    // all and watching it still report `dns_resolved 1` for a name it could not
    // possibly have looked up there.
    void flushCache() {
        for(auto& entry : cache_) { entry = CacheEntry{}; }
    }

    void start() {
        if(port_) { return; }
        // A random source port is half of the anti-spoofing entropy; see
        // EphemeralPort.hpp.
        auto sock = openEphemeralUdp(stack_, 0x444e /* 'DN' */);
        if(sock) { port_ = std::move(sock); }
    }

    [[nodiscard]] bool started() const { return static_cast<bool>(port_); }

    // Is any lookup still outstanding, or holding a result the application has
    // not collected? The socket stays open while either is true.
    [[nodiscard]] bool busy() const {
        for(auto const& q : queries_) {
            if(q.status != DnsStatus::idle) { return true; }
        }
        return false;
    }

private:
    struct Query {
        DnsName       name{};
        IpAddr        address{};
        time_point    retryAt{};
        std::uint16_t id{};
        std::uint16_t generation{0};
        std::uint8_t  tries{0};
        bool          wantV6{false};
        bool          viaFallback{false};   // which server the live question went to
        bool      plain{false};   // asked without the OPT record: the server answered FORMERR to it
        bool      overTcp{false};   // its reply came truncated: asked again on a connection
        DnsStatus status{DnsStatus::idle};
    };

    static constexpr std::uint8_t maxCnameHops = 4;

    // EDNS(0): the reply size a question announces - the trait, in the sixteen bits the record has for it. With
    // 512 or less nothing is announced: that is what a question without the record means (RFC 6891 section 6.2.3:
    // "Values lower than 512 MUST be treated as equal to 512").
    static constexpr bool          announcesReplySize = Traits::dnsResponseBytes > 512;
    static constexpr std::uint16_t replySize
      = static_cast<std::uint16_t>(std::min<std::size_t>(Traits::dnsResponseBytes, 0xffff));

    // What a cache entry remembers: an address, or one of the two negative answers RFC 2308 section 5 has a
    // resolver cache.
    enum class CacheKind : std::uint8_t { address, nameError, noData };

    struct CacheEntry {
        DnsName    name{};
        IpAddr     address{};
        time_point expiry{};
        bool       isV6{false};
        bool       valid{false};
        CacheKind  kind{CacheKind::address};
    };

    [[nodiscard]] static constexpr DnsStatus statusOf(CacheKind kind) {
        if(kind == CacheKind::nameError) { return DnsStatus::notFound; }
        return kind == CacheKind::noData ? DnsStatus::noData : DnsStatus::resolved;
    }

    Stack&                                          stack_;
    UdpSocket<Stack>                                port_{};
    IpAddr                                          server_{};   // v4 unspecified: no server yet
    std::uint16_t                                   serverPort_{Traits::dnsServerPort};
    IpAddr                                          fallback_{};
    std::uint16_t                                   fallbackPort_{Traits::dnsServerPort};
    std::array<Query, Traits::dnsQueries>           queries_{};
    std::array<CacheEntry, Traits::dnsCacheEntries> cache_{};
    std::uint16_t                                   sequence_{0};

    // ---- over TCP (RFC 7766) --------------------------------------------------------------------------------
    //
    // One exchange at a time - "a DNS client ... MUST take care to minimize the number of concurrent TCP
    // connections made to any individual server" (section 6.2.2) - and one question a connection: connect, the
    // question, the reply, close. A second truncated lookup waits its turn.
    struct TcpExchange {
        TcpStream<Stack> stream{};
        // The reply as it arrives: the two octets of its length, then the message. A packet of the pool, held
        // for the exchange only - a resolver that kept a buffer for this would keep it for a few lookups a day.
        Packet<Traits> reply{};
        std::size_t    have{0};
        UdpEndpoint    server{};        // who is asked: its answers are checked as a datagram's are
        std::uint8_t   slot{noQuery};   // the lookup it serves
        bool           asked{false};
        time_point     deadline{};
    };

    struct NoTcpExchange {};

    static constexpr std::uint8_t noQuery = 0xff;
    static_assert(Traits::dnsQueries < noQuery,
                  "a lookup's slot number has to fit eight bits");

    [[no_unique_address]] std::conditional_t<Traits::dnsOverTcp, TcpExchange, NoTcpExchange> tcp_{};

public:
    // How many valid cache entries name `name` - for tests of the cache's
    // bookkeeping; an application has no business with it.
    [[nodiscard]] std::size_t cachedEntriesFor(DnsName const& name) const {
        std::size_t n = 0;
        for(auto const& e : cache_) {
            if(e.valid && e.name == name) { ++n; }
        }
        return n;
    }

private:
    Query* allocate() {
        // An armed table_full (FaultInjection.hpp): as if every query slot were busy.
        if(FaultInjectorT<Traits::faultInjection>::instance().fire(FaultKind::tableFull)) {
            return nullptr;
        }
        auto const free = std::ranges::find(queries_, DnsStatus::idle, &Query::status);
        return free == queries_.end() ? nullptr : &*free;
    }

    // The slot's index is its position in the array - the one place this file
    // needs the distance between two elements.
    [[nodiscard]] DnsHandle handleFor(Query& query) {
        auto const index = static_cast<std::uint8_t>(std::distance(queries_.data(), &query));
        return DnsHandle{index, query.generation};
    }

    // One body for both constnesses: `Self` deduces the object's own
    // qualification and the pointer type follows from it, so the const overload
    // cannot drift away from the mutable one - it was a verbatim copy.
    template<typename Self>
    [[nodiscard]] auto get(this Self& self,
                           DnsHandle  handle) -> decltype(self.queries_.data()) {
        if(!handle.valid() || handle.slot >= self.queries_.size()) { return nullptr; }
        auto& query = self.queries_[handle.slot];
        // The generation makes a stale handle fail rather than address whatever
        // took the slot over.
        return (query.generation == handle.generation) ? &query : nullptr;
    }

    // Unpredictable 16-bit values for the transaction ID and source port.
    // Derived from the same secret as the TCP sequence numbers, mixed with the
    // clock and a counter so two queries in the same tick still differ.
    std::uint16_t random16(time_point    now,
                           std::uint16_t salt) {
        auto const mixed = keyedDraw(stack_.host.secret,
                                     now,
                                     (static_cast<std::uint64_t>(++sequence_) << 32)
                                       ^ (static_cast<std::uint64_t>(salt) << 48));
        return static_cast<std::uint16_t>(mixed >> 17);
    }

    // RFC 1035 section 4.2.1 / RFC 5452: back the retransmission off rather
    // than repeat at a fixed interval - the second wait is twice the first.
    void arm(Query&     q,
             time_point now) {
        ++q.tries;
        q.retryAt = now + Traits::dnsTimeout * (1U << std::min<unsigned>(q.tries - 1U, 3U));
    }

    [[NET_WARM]] [[nodiscard]] bool hasFallback() const {
        return !(fallback_.isV4() && fallback_.v4().isUnspecified());
    }

    // A question at its longest: the header, a name, type and class, the OPT record.
    static constexpr std::size_t questionBytes
      = dns::headerSize + dns::maxName + 4 + dns::optRecordSize;

    // The question of `q`, under a new id, written into `into`: what was written - nothing when it does not fit.
    [[nodiscard]] std::span<std::byte const> writeQuestion(Query&               q,
                                                           time_point           now,
                                                           std::span<std::byte> into) {
        q.id = random16(now, 0x5a5a);

        // EDNS(0), RFC 6891: an OPT record in the additional section says how long a reply this resolver takes
        // over UDP (section 6.2.3: "the largest UDP payload that can be reassembled and delivered in the
        // requestor's network stack"), so that an answer above the classic 512 octets comes whole and not
        // truncated. Not to a server that answered FORMERR to it (`plain`, see onResponse).
        bool const edns = announcesReplySize && !q.plain;

        FrameWriter writer{into};
        writer.advanceTo(
          dns::writeHeader(writer.remaining(),
                           q.id,
                           0x0100,   // standard query, recursion desired
                           /*questionCount*/ 1,
                           /*answerCount*/ 0,
                           /*additionalCount*/ edns ? std::uint16_t{1} : std::uint16_t{0}));
        writer.write(q.name.wire());
        auto const question = writer.carve(4);
        if(writer.overflowed()) { return {}; }
        storeBigEndian<std::uint16_t>(question, 0, q.wantV6 ? dns::typeAaaa : dns::typeA);
        storeBigEndian<std::uint16_t>(question, 2, dns::classIn);
        if(edns) {
            // Section 6.1.2: NAME the root domain, TYPE 41, CLASS the payload size, TTL - the extended RCODE,
            // the version and the flags - zero, RDLEN zero: no options.
            auto const opt = writer.carve(dns::optRecordSize);
            if(writer.overflowed()) { return {}; }
            opt[0] = std::byte{0};
            storeBigEndian<std::uint16_t>(opt, 1, dns::typeOpt);
            storeBigEndian<std::uint16_t>(opt, 3, replySize);
            storeBigEndian<std::uint32_t>(opt, 5, 0);
            storeBigEndian<std::uint16_t>(opt, 9, 0);
        }
        return std::span<std::byte const>{writer.bytes()};
    }

    void sendQuestion(Query&     q,
                      time_point now) {
        if(!port_ || !configured()) { return; }
        std::array<std::byte, questionBytes> buf{};
        auto const                           message = writeQuestion(q, now, buf);
        if(message.empty()) { return; }

        // The first attempt goes to the primary; a retransmission alternates
        // to the fallback when there is one.
        q.viaFallback = hasFallback() && (q.tries % 2 == 0);
        (void)port_.sendTo(q.viaFallback ? UdpEndpoint{fallback_, fallbackPort_}
                                         : UdpEndpoint{server_, serverPort_},
                           message);
    }

    // ---- over TCP ---------------------------------------------------------------------------------------------

    void serviceTcp(time_point now) {
        if(tcp_.slot == noQuery) {
            for(std::size_t slot = 0; slot < queries_.size(); ++slot) {
                if(queries_[slot].status == DnsStatus::pending && queries_[slot].overTcp) {
                    beginTcp(slot, now);
                    break;
                }
            }
            return;
        }
        Query& q = queries_[tcp_.slot];
        // Answered another way meanwhile - the other server's whole reply - or given up by the application.
        if(q.status != DnsStatus::pending || !q.overTcp) {
            endTcp();
            return;
        }
        // Refused, reset, timed out in its handshake, the link gone: the stack says closed.
        if(tcp_.stream.closed() || now >= tcp_.deadline) {
            failTcp(q);
            return;
        }
        if(!tcp_.asked) {
            if(!tcp_.stream.established()) { return; }
            if(!askOverTcp(q, now)) {
                failTcp(q);
                return;
            }
            tcp_.asked = true;
        }
        readTcp(q, now);
    }

    void beginTcp(std::size_t slot,
                  time_point  now) {
        Query& q    = queries_[slot];
        tcp_.server = q.viaFallback ? UdpEndpoint{fallback_, fallbackPort_}
                                    : UdpEndpoint{server_, serverPort_};
        tcp_.reply  = stack_.host.pool->allocate(Traits::ethMtu);
        if(tcp_.reply) {
            tcp_.stream = stack_.connectTcp(tcp_.server.ip,
                                            tcp_.server.port,
                                            PortClass::service,
                                            Traits::dnsTimeout);
        }
        if(!tcp_.stream) {
            // No packet for the reply or no connection to be had: nothing was asked.
            failTcp(q);
            return;
        }
        ++stack_.host.stats.dnsTcpQueries;
        tcp_.slot  = static_cast<std::uint8_t>(slot);
        tcp_.have  = 0;
        tcp_.asked = false;
        // The handshake has dnsTimeout (connectTcp); the question and its answer as long again.
        tcp_.deadline = now + 2 * Traits::dnsTimeout;
    }

    // RFC 1035 section 4.2.2: "The message is prefixed with a two byte length field which gives the message
    // length, excluding the two byte length field". RFC 7766 section 8: both "SHOULD" be passed "to the TCP layer
    // at the same time (e.g., in a single 'write' system call)" - one send here, of both, or none.
    [[nodiscard]] bool askOverTcp(Query&     q,
                                  time_point now) {
        std::array<std::byte, 2 + questionBytes> buf{};
        auto const message = writeQuestion(q, now, std::span<std::byte>{buf}.subspan(2));
        if(message.empty()) { return false; }
        storeBigEndian<std::uint16_t>(buf, 0, static_cast<std::uint16_t>(message.size()));
        auto const both = std::span<std::byte const>{buf}.first(2 + message.size());
        if(tcp_.stream.sendSpace() < both.size()) { return false; }
        return tcp_.stream.send(both) == both.size();
    }

    void readTcp(Query&     q,
                 time_point now) {
        auto const whole = tcp_.reply.data();
        tcp_.have += tcp_.stream.receive(whole.subspan(tcp_.have)).size();
        // What is still to come: the length, then as much of the message as the packet holds - a reply longer
        // than that is read as far as it goes, and is an answer if the record asked for is in that part.
        std::size_t wanted = 2;
        if(tcp_.have >= 2) {
            wanted
              += std::min<std::size_t>(loadBigEndian<std::uint16_t>(whole, 0), whole.size() - 2);
        }
        if(tcp_.have < wanted) {
            // The server closed before it had said it all.
            if(tcp_.stream.peerClosed() && tcp_.stream.available() == 0) { failTcp(q); }
            return;
        }
        onResponse(tcp_.server.ip,
                   tcp_.server.port,
                   whole.subspan(2, wanted - 2),
                   now,
                   /*overTcp=*/true);
        if(q.status == DnsStatus::pending) {
            failTcp(q);   // not an answer to the question: the checks are a datagram's
        } else {
            endTcp();
        }
    }

    // Connection and packet go back: closed in order, or reset if the reply was longer than the packet (Tcp::release).
    void endTcp() { tcp_ = TcpExchange{}; }

    void failTcp(Query& q) {
        ++stack_.host.stats.dnsTcpFailures;
        NET_LOG_W("dns: no answer over TCP either - the lookup ends as truncated");
        q.status = DnsStatus::truncated;
        endTcp();
    }

    void drain(time_point now) {
        // Read in the packet it came in. It was copied into a buffer of 512 bytes, and what did not fit was
        // cut off: a record behind the cut was unreadable, the reply was dropped for it, and the lookup timed out.
        while(auto const rx = port_.receive()) {
            onResponse(rx->from.ip,
                       rx->from.port,
                       std::span<std::byte const>{rx->data.data(), rx->data.size()},
                       now);
        }
    }

    void onResponse(IpAddr                     from,
                    std::uint16_t              fromPort,
                    std::span<std::byte const> msg,
                    time_point                 now,
                    bool                       overTcp = false) {
        // Anything that is not from the server we asked, on the port we asked
        // from, is somebody trying their luck.
        // From one of the servers we ask, on its port - not necessarily the
        // one the live question went to: a slow primary's late answer is
        // still its answer.
        bool const fromPrimary  = from == server_ && fromPort == serverPort_;
        bool const fromFallback = hasFallback() && from == fallback_ && fromPort == fallbackPort_;
        // What is not taken from here on is counted: a resolver that answers and is not believed, or one whose
        // answers cannot be read, looks like a timeout from outside.
        if(!fromPrimary && !fromFallback) {
            ++stack_.host.stats.dnsRepliesRejected;
            return;
        }
        if(msg.size() < dns::headerSize) {
            ++stack_.host.stats.dnsRepliesMalformed;
            return;
        }

        std::uint16_t const id    = loadBigEndian<std::uint16_t>(msg, dns::idOffset);
        std::uint16_t const flags = loadBigEndian<std::uint16_t>(msg, dns::flagsOffset);
        if((flags & dns::flagResponse) == 0) {
            ++stack_.host.stats.dnsRepliesRejected;
            return;
        }

        // The question must be echoed back exactly. A response that does not
        // contain our question is not an answer to it, whatever its ID says.
        DnsReader  r{msg, dns::headerSize};
        auto const qd = loadBigEndian<std::uint16_t>(msg, dns::qdCountOffset);
        auto const an = loadBigEndian<std::uint16_t>(msg, dns::anCountOffset);
        if(qd != 1) {
            ++stack_.host.stats.dnsRepliesRejected;
            return;
        }

        auto const echoed = r.question();
        if(!echoed) {
            ++stack_.host.stats.dnsRepliesMalformed;
            return;
        }
        if(echoed->klass != dns::classIn) {
            ++stack_.host.stats.dnsRepliesRejected;
            return;
        }

        // The pending query this answers: same id AND same question. Two
        // concurrent queries can draw the same 16-bit id; matching on the id
        // alone and then rejecting on the question lost the good answer when
        // the first candidate was the other one.
        Query* query = nullptr;
        for(auto& candidate : queries_) {
            if(candidate.status != DnsStatus::pending || candidate.id != id) { continue; }
            if(!(echoed->name == candidate.name)) { continue; }
            if(echoed->type != (candidate.wantV6 ? dns::typeAaaa : dns::typeA)) { continue; }
            query = &candidate;
            break;
        }
        if(query == nullptr) {
            ++stack_.host.stats.dnsRepliesRejected;
            return;
        }

        auto const rcode = static_cast<std::uint16_t>(flags & dns::rcodeMask);

        // RFC 6891 section 7: "Responders that choose not to implement the protocol extensions defined in this
        // document MUST respond with a return code (RCODE) of FORMERR to messages containing an OPT record in
        // the additional section". Such a server is asked again without the record - at once, and not at the
        // cost of one of the tries. A FORMERR to the plain question is the server's answer (failed, below).
        if(rcode == dns::rcodeFormErr && announcesReplySize && !query->plain && !overTcp) {
            query->plain   = true;
            query->retryAt = now;
            if(query->tries != 0) { --query->tries; }
            return;
        }

        // TRUNCATED (TC, RFC 1035 section 4.1.1): the answer did not fit the
        // datagram. RFC 2181 section 9: the client "should ignore that
        // response, and query again, using a mechanism, such as a TCP
        // connection, that will permit larger replies" - and the records that
        // did fit may be a partial RRset, so none of them is used or cached: a
        // prefix chosen by the server's packet budget would resolve a name to
        // a subset of its addresses, or to none, and report success either way.
        //
        // So the question is asked again on a connection to the server that said so (RFC 7766 section 5: a
        // stub resolver "MUST support TCP"; serviceTcp). The lookup stays pending for that, and ends as
        // `truncated` only when the connection brings no answer either - or at once where the traits leave the
        // TCP path out. Counted, because a link where this happens regularly says something about its resolver.
        if((flags & dns::flagTruncated) != 0) {
            // Already being asked again - or this is the connection's own reply, on which nothing is truncated:
            // no answer (readTcp ends the lookup).
            if(query->overTcp) { return; }
            ++stack_.host.stats.dnsTruncatedReplies;
            if constexpr(Traits::dnsOverTcp) {
                query->overTcp     = true;
                query->viaFallback = fromFallback && !fromPrimary;
            } else {
                NET_LOG_W("dns: truncated reply (TC) - reported, its records unused");
                query->status = DnsStatus::truncated;
            }
            return;
        }

        if(rcode == dns::rcodeNxDomain) {
            query->status = DnsStatus::notFound;
            // Cached by name, for every type (RFC 2308 section 5) - only with no answer records: an NXDOMAIN behind
            // a CNAME is about the CNAME's target, not the name asked (section 2.1).
            if(an == 0) {
                if(auto const ttl = authority(r, msg).negativeTtl) {
                    remember(query->name, CacheKind::nameError, query->wantV6, IpAddr{}, *ttl, now);
                }
            }
            return;
        }
        if(rcode != dns::rcodeNoError) {
            query->status = DnsStatus::failed;
            return;
        }

        // Walk the answers. A server may answer a CNAME chain, so accept an
        // address whose owner name is either the question or a name we have
        // been redirected to - and nothing else, so that unrelated records in
        // the same packet cannot inject an address for a name we did not ask
        // about.
        DnsName      wanted = query->name;
        std::uint8_t hops   = 0;
        // The address is cached under the name asked for, so the entry stands for the whole chain and lives no
        // longer than its shortest record: a CNAME of TTL 0 (or one with the top bit set, RFC 2181 section 8)
        // in front of an address of an hour was cached for the hour.
        Seconds32 chainTtl = Seconds32::max();
        // An address record for the name, usable or not: one of the wrong length is a malformed answer, not NODATA.
        bool relevant = false;
        for(std::uint16_t i = 0; i < an; ++i) {
            auto const answer = r.record();
            if(!answer) {
                ++stack_.host.stats.dnsRepliesMalformed;
                return;
            }
            if(answer->klass != dns::classIn || !(answer->owner == wanted)) { continue; }

            auto const rdata = msg.subspan(answer->rdataPos);
            if(answer->type == dns::typeCname) {
                // The target lives inside the record's RDATA: a name that
                // runs past rdlength is a malformed record, not a longer
                // name. And a chain is followed a bounded number
                // of times - RFC 1034 section 3.6.2 expects a few.
                if(++hops > maxCnameHops) { return; }
                DnsReader cr{msg, answer->rdataPos};
                DnsName   target{};
                if(!cr.name(target)) { return; }
                if(cr.pos > answer->rdataPos + answer->rdlength) { return; }
                wanted   = target;   // follow the redirection
                chainTtl = std::min(chainTtl, answer->ttl);
                continue;
            }
            if(!query->wantV6 && answer->type == dns::typeA) {
                relevant = true;
                if(answer->rdlength == 4) {
                    finish(*query,
                           IpAddr{Ipv4Address{rdata.first<4>()}},
                           std::min(chainTtl, answer->ttl),
                           now);
                    return;
                }
            }
            if(query->wantV6 && answer->type == dns::typeAaaa) {
                relevant = true;
                if(answer->rdlength == 16) {
                    finish(*query,
                           IpAddr{Ipv6Address{rdata.first<16>()}},
                           std::min(chainTtl, answer->ttl),
                           now);
                    return;
                }
            }
        }
        // NOERROR and no address. RFC 2308 section 2.2: NODATA, unless the
        // authority section holds NS records and no SOA - a referral, which a
        // recursive server has no business sending a stub. Cached for this
        // type (section 5) only with an SOA to give it a lifetime, and only
        // when no CNAME was followed: the NODATA is then about the target.
        auto const auth = authority(r, msg);
        if(relevant || (auth.nameServers && !auth.negativeTtl)) {
            query->status = DnsStatus::failed;
            return;
        }
        query->status = DnsStatus::noData;
        if(hops == 0 && auth.negativeTtl) {
            remember(query->name,
                     CacheKind::noData,
                     query->wantV6,
                     IpAddr{},
                     *auth.negativeTtl,
                     now);
        }
    }

    // What a negative answer's authority section says: whether it names name servers (a referral, without an SOA),
    // and how long the answer may be cached - the first SOA's TTL (RFC 2308 section 3, 5), capped by
    // Traits::dnsMaxNegativeTtl. `r` stands at the authority section; an RR it cannot read ends the walk.
    struct Authority {
        std::optional<Seconds32> negativeTtl{};
        bool                     nameServers{false};
    };

    [[nodiscard]] static Authority authority(DnsReader&                 r,
                                             std::span<std::byte const> msg) {
        Authority  found{};
        auto const ns = loadBigEndian<std::uint16_t>(msg, dns::nsCountOffset);
        for(std::uint16_t i = 0; i < ns; ++i) {
            auto const record = r.record();
            if(!record) { break; }
            if(record->klass != dns::classIn) { continue; }
            if(record->type == dns::typeNs) { found.nameServers = true; }
            if(record->type == dns::typeSoa && !found.negativeTtl) {
                if(auto const ttl = r.soaNegativeTtl(*record)) {
                    found.negativeTtl = std::min<Seconds32>(*ttl, Traits::dnsMaxNegativeTtl);
                }
            }
        }
        return found;
    }

    void finish(Query&     q,
                IpAddr     address,
                Seconds32  ttl,
                time_point now) {
        q.address = address;
        q.status  = DnsStatus::resolved;

        // Cache, with the server's TTL clamped: a hostile or broken server
        // must not be able to pin an answer for a year. TTL 0 means "do not
        // cache" (RFC 2181 section 8); it used to be rounded up to a second.
        // One with the top bit set arrives here as 0 (DnsReader::record).
        remember(q.name,
                 CacheKind::address,
                 q.wantV6,
                 address,
                 std::min<Seconds32>(ttl, Traits::dnsMaxTtl),
                 now);
    }

    // Cache an answer for `kept`; nothing for 0 (RFC 2181 section 8, and RFC 2308 section 5 for a negative one).
    void remember(DnsName const& name,
                  CacheKind      kind,
                  bool           isV6,
                  IpAddr         address,
                  Seconds32      kept,
                  time_point     now) {
        if(kept == Seconds32{0}) { return; }
        // The entry this answer replaces - the name's entry for this type; for a name error, or over one, any
        // entry of the name: "does not exist" and an address for it must not stand side by side - else a free
        // slot, else the one expiring first. Taking "free or matching" in array order used to leave a stale
        // duplicate behind the new entry.
        CacheEntry* slot = nullptr;
        for(auto& e : cache_) {
            if(!e.valid || !(e.name == name)) { continue; }
            if(e.isV6 != isV6 && kind != CacheKind::nameError && e.kind != CacheKind::nameError) {
                continue;
            }
            if(slot == nullptr) {
                slot = &e;
            } else {
                e.valid = false;
            }
        }
        if(slot == nullptr) {
            for(auto& e : cache_) {
                if(!e.valid) {
                    slot = &e;
                    break;
                }
            }
        }
        if(slot == nullptr) {   // evict whatever expires first
            slot = &*std::ranges::min_element(cache_, {}, &CacheEntry::expiry);
        }
        slot->name    = name;
        slot->address = address;
        slot->isV6    = isV6;
        slot->kind    = kind;
        slot->expiry  = now + kept;
        slot->valid   = true;
    }
};

// A lookup that owns its query slot.
//
// The raw API above is resolve/status/address/release on a DnsHandle, and
// every user of it re-implemented the same small state machine - and one of
// them forgot the release, which with two slots wedged the resolver for the
// rest of the boot (HostServices). This is the same thing as a value:
// destroying or reset()ing it gives the slot back, moving it moves the
// ownership, and there is no release() to forget.
//
//   lookup_ = dns.lookup("pool.ntp.org", now);
//   ...
//   if(lookup_.done()) {
//       if(auto const address = lookup_.address()) { use(*address); }
//       lookup_.reset();           // or let it go out of scope
//   }
template<typename Client>
class [[nodiscard]] DnsLookup {
public:
    DnsLookup() = default;

    DnsLookup(Client&   client,
              DnsHandle handle)
      : client_{&client}
      , handle_{handle} {}

    DnsLookup(DnsLookup&& other) noexcept
      : client_{std::exchange(other.client_,
                              nullptr)}
      , handle_{std::exchange(other.handle_,
                              DnsHandle{})} {}

    DnsLookup& operator=(DnsLookup&& other) noexcept {
        if(this != &other) {
            reset();
            client_ = std::exchange(other.client_, nullptr);
            handle_ = std::exchange(other.handle_, DnsHandle{});
        }
        return *this;
    }

    DnsLookup(DnsLookup const&)            = delete;
    DnsLookup& operator=(DnsLookup const&) = delete;

    ~DnsLookup() { reset(); }

    // Give the slot back. Harmless on an empty lookup.
    void reset() {
        if(client_ != nullptr && handle_.valid()) { client_->release(handle_); }
        client_ = nullptr;
        handle_ = DnsHandle{};
    }

    // Whether a query was started at all: false when every slot was busy or
    // the name was not a legal domain name.
    [[nodiscard]] explicit operator bool() const { return client_ != nullptr && handle_.valid(); }

    [[nodiscard]] [[NET_HOT]] DnsStatus status() const {
        return *this ? client_->status(handle_) : DnsStatus::idle;
    }

    // Finished, one way or the other: resolved, not found, failed or timed
    // out. An empty lookup is not done - it never started.
    [[nodiscard]] [[NET_HOT]] bool done() const {
        auto const s = status();
        return s != DnsStatus::idle && s != DnsStatus::pending;
    }

    [[nodiscard]] bool resolved() const { return status() == DnsStatus::resolved; }

    // The answer, while resolved; copy it out before reset().
    [[nodiscard]] std::optional<IpAddr> address() const {
        return *this ? client_->address(handle_) : std::nullopt;
    }

private:
    Client*   client_{};
    DnsHandle handle_{};
};

}   // namespace Kvasir::Net
