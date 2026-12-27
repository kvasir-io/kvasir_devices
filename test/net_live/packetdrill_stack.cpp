// packetdrill_stack: the network stack as the system under test of packetdrill (github.com/google/packetdrill).
//
// packetdrill runs a script - "at time T the peer sends this segment, the program calls this function, at time T'
// the stack must send that segment" - against a TCP implementation. Its own runs drive the machine's kernel through
// a TUN device. Its `--so_filename` option drives any other implementation instead: it loads a shared object,
// calls its `packetdrill_interface_init`, and from then on every system call of the script (socket, bind, listen,
// accept, connect, read, write, close, shutdown, ...), every packet the script injects (netdev_send), every packet it
// expects (netdev_receive) and its own clock (gettimeofday, usleep) go through the function table that call filled
// in. This file is that shared object for Kvasir::Net: one NetStack on a link of memory, the script's system calls
// mapped onto the stack's application interface, and a clock that moves only when packetdrill waits - every run of a
// script takes the same path, and a script's "+3" costs no three seconds.
//
//   packetdrill --so_filename=<build>/libkvasir_packetdrill.so --ip_version=ipv4 --local_ip=192.0.2.2
//       --remote_ip=192.0.2.1 --netmask_ip=255.255.255.0 --gateway_ip=192.0.2.1 script.pkt
//
// (one line; test/net_live/packetdrill/run.py runs the ported scripts that way, from each script's directory: no
// privilege and no network needed - nothing of the machine's is touched.) The node's address is 192.0.2.2/24 unless the
// flags (`--so_flags=`) name another: `ip=A.B.C.D`.
//
// What the script sees of the stack:
//   - packets as IP datagrams: packetdrill speaks IP, the stack Ethernet; the frames' Ethernet headers are taken off
//     and put on here, the stack's ARP questions for the peer are answered (NeighborResponder), and only TCP and ICMP
//     reach the script (neighbour discovery, MLD and the like are the link's business);
//   - one file descriptor per socket, the lowest free from 3, as a kernel numbers them;
//   - SOCK_STREAM over IPv4 or IPv6; options the stack has no per-socket switch for are taken and ignored where
//     they only size buffers (SO_REUSEADDR, SO_SNDBUF, SO_RCVBUF) and refused with ENOPROTOOPT otherwise - a script
//     that needs one fails at that line, visibly;
//   - close() as the stack's release(): a FIN after what is queued, or the end of a handshake not yet complete;
//     shutdown(SHUT_WR) as close() with the descriptor kept for reading.
// Every frame the stack sends is judged by WireCheck and every frame it receives by the one-frame-one-outcome
// account (HostEnvironment.hpp), as in the unit tests: a broken rule ends the run with the rule.
//
// Time: the clock is the fuzz targets' (FuzzClock, milliseconds) under a microsecond count of its own. Each
// millisecond the count crosses runs one pass of the stack - the neighbour answers, the fast and slow services - so
// timers fire on their millisecond. gettimeofday moves the count by one microsecond: packetdrill waits for the last
// few microseconds before an event by asking the time until it has passed. netdev_receive waits for the stack's next
// packet the same way, a millisecond at a time, for at most `patience`; then it hands back an empty packet, which
// packetdrill reports as a script failure at the line that expected one.
//
// Threads: packetdrill runs a blocking system call (accept, connect, read, write on a blocking descriptor) on a thread
// of its own - one, so one call at a time - while the script goes on on the main thread. One lock guards the stack. A
// call that waits gets its turn after every pass of the stack and every packet, and the main thread goes on only when
// the call waits again or has returned (Turn): the scheduler has no say in when, on the script's clock, a call returns.

#include "HostEnvironment.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <linux/sockios.h>
#include <memory>
#include <mutex>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <optional>
#include <poll.h>
#include <span>
#include <string_view>
#include <sys/epoll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/uio.h>
#include <unistd.h>
#include <vector>

// The function table packetdrill hands over: `struct packetdrill_interface` of packetdrill's packetdrill.h, member for
// member and in its order (the order is the interface; the names are ours).
extern "C" {
struct PacketdrillInterface {
    void* userdata;
    void (*free)(void* userdata);
    int (*socket)(void* userdata,
                  int   domain,
                  int   type,
                  int   protocol);
    int (*bind)(void*           userdata,
                int             fd,
                sockaddr const* address,
                socklen_t       length);
    int (*listen)(void* userdata,
                  int   fd,
                  int   backlog);
    int (*accept)(void*      userdata,
                  int        fd,
                  sockaddr*  address,
                  socklen_t* length);
    int (*connect)(void*           userdata,
                   int             fd,
                   sockaddr const* address,
                   socklen_t       length);
    ssize_t (*read)(void*  userdata,
                    int    fd,
                    void*  buffer,
                    size_t count);
    ssize_t (*readv)(void*        userdata,
                     int          fd,
                     iovec const* vector,
                     int          count);
    ssize_t (*recv)(void*  userdata,
                    int    fd,
                    void*  buffer,
                    size_t length,
                    int    flags);
    ssize_t (*recvfrom)(void*      userdata,
                        int        fd,
                        void*      buffer,
                        size_t     length,
                        int        flags,
                        sockaddr*  address,
                        socklen_t* addressLength);
    ssize_t (*recvmsg)(void*   userdata,
                       int     fd,
                       msghdr* message,
                       int     flags);
    ssize_t (*write)(void*       userdata,
                     int         fd,
                     void const* buffer,
                     size_t      count);
    ssize_t (*writev)(void*        userdata,
                      int          fd,
                      iovec const* vector,
                      int          count);
    ssize_t (*send)(void*       userdata,
                    int         fd,
                    void const* buffer,
                    size_t      length,
                    int         flags);
    ssize_t (*sendto)(void*           userdata,
                      int             fd,
                      void const*     buffer,
                      size_t          length,
                      int             flags,
                      sockaddr const* address,
                      socklen_t       addressLength);
    ssize_t (*sendmsg)(void*         userdata,
                       int           fd,
                       msghdr const* message,
                       int           flags);
    int (*fcntl)(void* userdata,
                 int   fd,
                 int   command,
                 ...);
    int (*ioctl)(void*         userdata,
                 int           fd,
                 unsigned long request,
                 ...);
    int (*close)(void* userdata,
                 int   fd);
    int (*shutdown)(void* userdata,
                    int   fd,
                    int   how);
    int (*getsockopt)(void*      userdata,
                      int        fd,
                      int        level,
                      int        name,
                      void*      value,
                      socklen_t* length);
    int (*setsockopt)(void*       userdata,
                      int         fd,
                      int         level,
                      int         name,
                      void const* value,
                      socklen_t   length);
    int (*poll)(void*   userdata,
                pollfd* fds,
                nfds_t  count,
                int     timeout);
    int (*netdevSend)(void*       userdata,
                      void const* buffer,
                      size_t      count);
    int (*netdevReceive)(void*      userdata,
                         void*      buffer,
                         size_t*    count,
                         long long* timeMicroseconds);
    int (*usleep)(void*      userdata,
                  useconds_t microseconds);
    int (*gettimeofday)(void*            userdata,
                        timeval*         time,
                        struct timezone* zone);
    int (*epollCreate)(void* userdata,
                       int   size);
    int (*epollCtl)(void*        userdata,
                    int          epfd,
                    int          op,
                    int          fd,
                    epoll_event* event);
    int (*epollWait)(void*        userdata,
                     int          epfd,
                     epoll_event* events,
                     int          maxEvents,
                     int          timeout);
    int (*pipe)(void* userdata,
                int   fds[2]);
    int (*splice)(void*        userdata,
                  int          in,
                  loff_t*      inOffset,
                  int          out,
                  loff_t*      outOffset,
                  size_t       length,
                  unsigned int flags);
};

// What packetdrill looks up (dlsym) and calls first: the table filled in. Its C name, packetdrill's, by an asm
// label (GCC and Clang): the C++ name follows this code base's.
void packetdrillInterfaceInit(
  char const*           flags,
  PacketdrillInterface* interface) __asm__("packetdrill_interface_init");

// The two entries of the table packetdrill declares with a C variable argument list: defined as C functions with
// one, as the table's type says.
int pdFcntl(void* userdata,
            int   fd,
            int   command,
            ...);
int pdIoctl(void*         userdata,
            int           fd,
            unsigned long request,
            ...);
}

namespace {

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

#ifdef PACKETDRILL_SMALL
// A small device's stack (kvasir_packetdrill_small): the receive and send rings in one arena of eight blocks, so that
// what one ring takes after a window was advertised the other no longer has, and the loss recovery a sizing switches on
// (features: the tail loss probe with loss detection by time, D-SACK reports).
struct Sizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections     = 4,
                                       .listeners       = 2,
                                       .rxBytes         = 6000,
                                       .txBytes         = 6000,
                                       .oooBlocks       = 8,
                                       .arenaBlocks     = 8,
                                       .arenaBlockBytes = 512};
    static constexpr TcpFeatures   features{.lossProbe = true, .duplicateSack = true};
    static constexpr PacketSizing  packets{.count = 32, .largeSlots = 2};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 8};
};
#else
// A device's stack rather than a fuzzer's: windows of a few segments' worth, room for the scripts' writes of up
// to 20 000 octets, the default features (window scaling, SACK, timestamps).
struct Sizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 8,
                                       .listeners   = 4,
                                       .rxBytes     = 32768,
                                       .txBytes     = 32768,
                                       .oooBlocks   = 16};
    static constexpr PacketSizing  packets{.count = 32, .largeSlots = 2};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 8};
};
#endif

struct Config {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:02"_mac;
    static constexpr std::string_view hostname = "packetdrill";
    // Replaced at start from the flags; a static configuration, so no DHCP client runs.
    static constexpr StaticIpConfig ipConfig{"192.0.2.2"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

using Stack = NetStack<FuzzClock, Config>;
using Conn  = std::remove_pointer_t<decltype(std::declval<Stack&>().tcp.accept(0))>;

// The peer's hardware address: packetdrill's packets come from it, the stack's go to it.
constexpr MacAddress peerMac = "02:00:00:00:00:01"_mac;

constexpr std::size_t ethHeader = 14;

struct Descriptor {
    enum class Kind : std::uint8_t { free, socket, listener, connection };
    Kind          kind{Kind::free};
    bool          ipv6{false};
    bool          nonblocking{false};
    bool          writeShut{false};
    bool          readShut{false};
    bool          nodelay{false};
    std::uint16_t port{0};   // bound (a socket, a listener)
    Conn*         conn{nullptr};
};

class Harness {
public:
    Harness(Ipv4Address ip,
            Ipv4Address peer,
            bool        counters,
            bool        trace)
      : counters_{counters}
      , trace_{trace}
      , stack_{NetFuzz::testKey()} {
        stack_.host.packetSink  = PacketSink<Config::Traits>::template bind<&Harness::sink>(*this);
        stack_.host.ip          = ip;
        stack_.host.gateway     = Config::ipConfig.gateway;
        stack_.host.subnet      = Config::ipConfig.subnetMask;
        stack_.host.mac         = Config::mac;
        stack_.host.v6LinkLocal = linkLocalFromMac(stack_.host.mac);
        stack_.dhcpClient.enabled = false;
        stack_.dhcpv6.enabled     = false;
        neighbors_.answerFor(IpAddr{peer}, peerMac);
        FuzzClock::reset();
    }

    Harness(Harness const&)            = delete;
    Harness& operator=(Harness const&) = delete;

    ~Harness() { report(); }

    // With `counters` among the flags: the stack's counters that moved, on the standard error, when the run ends - what
    // a failing line does not show (which check refused a segment). packetdrill ends a failed script with exit(), past
    // the interface's free(): the report is also registered to run at exit.
    void report() {
        if(!counters_ || reported_) { return; }
        reported_ = true;
        forEachCounter(stack_.host.stats, [](std::string_view name, std::uint32_t value) {
            if(value != 0) {
                std::fprintf(stderr,
                             "packetdrill_stack: %.*s %u\n",
                             static_cast<int>(name.size()),
                             name.data(),
                             value);
            }
        });
    }

    // ---- packetdrill's clock --------------------------------------------------------------------------------------

    int gettimeofday(timeval* time) {
        std::unique_lock<std::mutex> lock{mutex_};
        if(turn_ == Turn::returned) {
            // the call's own thread, asking when it returned: now, and the clock may go on
            turn_ = Turn::none;
            answered_.notify_one();
        } else {
            advance(lock, std::chrono::microseconds{1});
        }
        auto const at = epoch + now_;
        time->tv_sec
          = static_cast<time_t>(std::chrono::duration_cast<std::chrono::seconds>(at).count());
        time->tv_usec = static_cast<suseconds_t>((at % std::chrono::seconds{1}).count());
        return 0;
    }

    int usleep(std::chrono::microseconds duration) {
        std::unique_lock<std::mutex> lock{mutex_};
        advance(lock, duration);
        return 0;
    }

    // ---- packets ---------------------------------------------------------------------------------------------------

    // A datagram of the script's, from the peer: into an Ethernet frame and through the stack.
    int netdevSend(std::span<std::byte const> datagram) {
        std::unique_lock<std::mutex> lock{mutex_};
        if(datagram.empty()) { return -1; }
        bool const             v6 = (std::to_integer<unsigned>(datagram[0]) >> 4) == 6;
        std::vector<std::byte> frame(ethHeader + datagram.size());
        std::ranges::copy(stack_.host.mac.octets, frame.begin());
        std::ranges::copy(peerMac.octets, frame.begin() + 6);
        storeBigEndian<std::uint16_t>(frame, 12, v6 ? 0x86dd : 0x0800);
        std::ranges::copy(datagram, frame.begin() + ethHeader);
        NetFuzz::receiveAccounted(stack_, std::span<std::byte>{frame}, FuzzClock::now());
        stack_.serviceFast(FuzzClock::now());
        giveTurn(lock);
        return 0;
    }

    // The stack's next TCP or ICMP datagram, waiting for it as long as `patience` - an empty one after that.
    int netdevReceive(std::span<std::byte> buffer,
                      std::size_t&         count,
                      long long&           at) {
        std::unique_lock<std::mutex> lock{mutex_};
        auto const                   until = now_ + patience;
        for(;;) {
            while(!sent_.empty()) {
                auto [when, frame] = std::move(sent_.front());
                sent_.pop_front();
                auto const datagram = std::span<std::byte const>{frame}.subspan(ethHeader);
                if(!forTheScript(frame)) { continue; }
                if(datagram.size() > buffer.size()) { return -1; }
                std::ranges::copy(datagram, buffer.begin());
                count = datagram.size();
                at    = (epoch + when).count();   // when it left, as a TUN device's reader sees it
                return 0;
            }
            if(now_ >= until) {
                std::fprintf(stderr,
                             "packetdrill_stack: the stack sent nothing in %lld s\n",
                             static_cast<long long>(
                               std::chrono::duration_cast<std::chrono::seconds>(patience).count()));
                count = 0;
                at    = (epoch + now_).count();
                return 0;
            }
            advance(lock, std::chrono::milliseconds{1});
        }
    }

    // ---- system calls ----------------------------------------------------------------------------------------------

    int socket(int domain,
               int type) {
        std::unique_lock<std::mutex> lock{mutex_};
        if(domain != AF_INET && domain != AF_INET6) { return fail(EAFNOSUPPORT); }
        if((type & 0xf) != SOCK_STREAM) { return fail(EPROTONOSUPPORT); }
        auto const fd = lowestFree();
        if(!fd) { return fail(EMFILE); }
        descriptors_[*fd] = Descriptor{.kind        = Descriptor::Kind::socket,
                                       .ipv6        = domain == AF_INET6,
                                       .nonblocking = (type & SOCK_NONBLOCK) != 0};
        return static_cast<int>(*fd);
    }

    int bind(int             fd,
             sockaddr const* address,
             socklen_t       length) {
        std::unique_lock<std::mutex> lock{mutex_};
        auto*                        d = find(fd, Descriptor::Kind::socket);
        if(d == nullptr) { return fail(EBADF); }
        auto const port = portOf(address, length);
        if(!port) { return fail(EINVAL); }
        d->port = *port;
        return 0;
    }

    int listen(int fd) {
        std::unique_lock<std::mutex> lock{mutex_};
        auto*                        d = find(fd, Descriptor::Kind::socket);
        if(d == nullptr) { return fail(EBADF); }
        if(d->port == 0 || !stack_.tcp.listen(d->port)) { return fail(EADDRINUSE); }
        d->kind = Descriptor::Kind::listener;
        return 0;
    }

    int accept(int        fd,
               sockaddr*  address,
               socklen_t* length) {
        std::unique_lock<std::mutex> lock{mutex_};
        BlockingCall                 call{*this, lock};
        for(;;) {
            auto* d = find(fd, Descriptor::Kind::listener);
            if(d == nullptr) { return fail(EBADF); }
            if(auto* c = stack_.tcp.accept(d->port)) {
                auto const child = lowestFree();
                if(!child) {
                    stack_.tcp.release(c);
                    return fail(EMFILE);
                }
                bool const ipv6 = d->ipv6;
                descriptors_[*child]
                  = Descriptor{.kind = Descriptor::Kind::connection, .ipv6 = ipv6, .conn = c};
                descriptors_[*child].port = c->localPort;
                writeAddress(*c, address, length);
                return static_cast<int>(*child);
            }
            if(d->nonblocking) { return fail(EAGAIN); }
            call.wait();
        }
    }

    int connect(int             fd,
                sockaddr const* address,
                socklen_t       length) {
        std::unique_lock<std::mutex> lock{mutex_};
        BlockingCall                 call{*this, lock};
        auto*                        d = find(fd, Descriptor::Kind::socket);
        if(d == nullptr) { return fail(EBADF); }
        auto const peer = endpointOf(address, length);
        if(!peer) { return fail(EINVAL); }
        auto* c = stack_.tcp.connect(peer->first, peer->second, FuzzClock::now());
        if(c == nullptr) { return fail(ENETUNREACH); }
        c->setNodelay(d->nodelay);
        d->kind = Descriptor::Kind::connection;
        d->conn = c;
        stack_.serviceFast(FuzzClock::now());
        if(d->nonblocking) { return fail(EINPROGRESS); }
        for(;;) {
            if(c->established() || c->state == TcpState::closeWait) { return 0; }
            if(c->closed() || c->aborted()) {
                return fail(c->reason() == TcpCloseReason::refused ? ECONNREFUSED : ETIMEDOUT);
            }
            call.wait();
        }
    }

    ssize_t read(int                  fd,
                 std::span<std::byte> buffer) {
        std::unique_lock<std::mutex> lock{mutex_};
        BlockingCall                 call{*this, lock};
        for(;;) {
            auto* d = find(fd, Descriptor::Kind::connection);
            if(d == nullptr) { return fail(EBADF); }
            auto& c = *d->conn;
            if(c.available() != 0) {
                auto const got = c.receive(buffer);
                stack_.serviceFast(FuzzClock::now());   // the window it opened
                return static_cast<ssize_t>(got.size());
            }
            if(c.aborted()) {
                return fail(c.reason() == TcpCloseReason::peerRst ? ECONNRESET : ETIMEDOUT);
            }
            if(d->readShut || c.peerHasClosed() || c.closed()) { return 0; }
            if(d->nonblocking) { return fail(EAGAIN); }
            call.wait();
        }
    }

    ssize_t write(int                        fd,
                  std::span<std::byte const> data) {
        std::unique_lock<std::mutex> lock{mutex_};
        BlockingCall                 call{*this, lock};
        std::size_t                  taken = 0;
        for(;;) {
            auto* d = find(fd, Descriptor::Kind::connection);
            if(d == nullptr) { return fail(EBADF); }
            auto& c = *d->conn;
            if(d->writeShut || c.aborted() || !c.open()) {
                if(taken != 0) { return static_cast<ssize_t>(taken); }
                return fail(c.aborted() && c.reason() == TcpCloseReason::peerRst ? ECONNRESET
                                                                                 : EPIPE);
            }
            taken += c.send(data.subspan(taken));
            stack_.serviceFast(FuzzClock::now());
            if(taken == data.size()) { return static_cast<ssize_t>(taken); }
            if(d->nonblocking) { return taken != 0 ? static_cast<ssize_t>(taken) : fail(EAGAIN); }
            call.wait();
        }
    }

    int close(int fd) {
        std::unique_lock<std::mutex> lock{mutex_};
        if(fd < 0 || static_cast<std::size_t>(fd) >= descriptors_.size()) { return fail(EBADF); }
        auto& d = descriptors_[static_cast<std::size_t>(fd)];
        if(d.kind == Descriptor::Kind::free) { return fail(EBADF); }
        if(d.kind == Descriptor::Kind::connection) { stack_.tcp.release(d.conn); }
        (void)::close(fd);
        // A listener keeps listening: the stack has no way to stop. A script closes its listener last, if at all.
        d = Descriptor{};
        stack_.serviceFast(FuzzClock::now());
        return 0;
    }

    // SHUT_RD: a read() that would wait returns 0 - what has arrived is still read, as on Linux (the stack goes on
    // taking and acknowledging data: it has no way to stop reading only, and RFC 9293 has no such call); SHUT_WR is
    // close() with the descriptor kept for reading.
    int shutdown(int fd,
                 int how) {
        std::unique_lock<std::mutex> lock{mutex_};
        auto*                        d = find(fd, Descriptor::Kind::connection);
        if(d == nullptr) { return fail(ENOTCONN); }
        if(how == SHUT_RD || how == SHUT_RDWR) { d->readShut = true; }
        if(how == SHUT_WR || how == SHUT_RDWR) {
            d->writeShut = true;
            d->conn->close();
            stack_.serviceFast(FuzzClock::now());
        }
        return 0;
    }

    int setsockopt(int         fd,
                   int         level,
                   int         name,
                   void const* value,
                   socklen_t   length) {
        std::unique_lock<std::mutex> lock{mutex_};
        if(fd < 0 || static_cast<std::size_t>(fd) >= descriptors_.size()
           || descriptors_[static_cast<std::size_t>(fd)].kind == Descriptor::Kind::free)
        {
            return fail(EBADF);
        }
        auto& d = descriptors_[static_cast<std::size_t>(fd)];
        if(level == SOL_SOCKET && (name == SO_REUSEADDR || name == SO_SNDBUF || name == SO_RCVBUF))
        {
            return 0;
        }
        if(level == IPPROTO_TCP && name == TCP_NODELAY && length >= sizeof(int)) {
            int on = 0;
            std::memcpy(&on, value, sizeof on);
            d.nodelay = on != 0;
            if(d.conn != nullptr) { d.conn->setNodelay(d.nodelay); }
            return 0;
        }
        return fail(ENOPROTOOPT);
    }

    int fcntl(int fd,
              int command,
              int argument) {
        std::unique_lock<std::mutex> lock{mutex_};
        if(fd < 0 || static_cast<std::size_t>(fd) >= descriptors_.size()
           || descriptors_[static_cast<std::size_t>(fd)].kind == Descriptor::Kind::free)
        {
            return fail(EBADF);
        }
        auto& d = descriptors_[static_cast<std::size_t>(fd)];
        if(command == F_GETFL) { return O_RDWR | (d.nonblocking ? O_NONBLOCK : 0); }
        if(command == F_SETFL) {
            d.nonblocking = (argument & O_NONBLOCK) != 0;
            return 0;
        }
        return fail(EINVAL);
    }

    // SIOCINQ: what a read would get now.
    int inq(int  fd,
            int* count) {
        std::unique_lock<std::mutex> lock{mutex_};
        auto*                        d = find(fd, Descriptor::Kind::connection);
        if(d == nullptr) { return fail(EBADF); }
        *count = static_cast<int>(d->conn->available());
        return 0;
    }

private:
    // packetdrill's clock starts at a time of day: any fixed one serves.
    static constexpr std::chrono::microseconds epoch{std::chrono::seconds{1'000'000'000}};
    static constexpr std::chrono::microseconds patience{std::chrono::seconds{300}};

    // Whose turn it is while a call waits: `waiting` - the main thread's; `looking` - the call's, to see whether what
    // it waits for is there; `returned` - it was, and packetdrill has not yet asked the time the call returned at.
    enum class Turn : std::uint8_t { none, waiting, looking, returned };

    // One blocking system call, from its thread's first look at the stack to its return.
    class BlockingCall {
    public:
        BlockingCall(Harness&                      harness,
                     std::unique_lock<std::mutex>& lock)
          : harness_{harness}
          , lock_{lock} {}

        BlockingCall(BlockingCall const&)            = delete;
        BlockingCall& operator=(BlockingCall const&) = delete;

        // Declared after the lock, so it still holds it here. The main thread stays in giveTurn() until the time of
        // the return is read (gettimeofday above): packetdrill does that first of all, on the call's thread.
        ~BlockingCall() {
            if(harness_.turn_ == Turn::looking) { harness_.turn_ = Turn::returned; }
        }

        void wait() {
            harness_.turn_ = Turn::waiting;
            harness_.answered_.notify_one();
            harness_.toLook_.wait(lock_, [this] { return harness_.turn_ == Turn::looking; });
        }

    private:
        Harness&                      harness_;
        std::unique_lock<std::mutex>& lock_;
    };

    bool                       counters_;
    bool                       reported_{false};
    bool                       trace_;
    std::mutex                 mutex_{};
    Turn                       turn_{Turn::none};
    std::condition_variable    toLook_{};     // to the call that waits
    std::condition_variable    answered_{};   // to the main thread
    Stack                      stack_;
    NetFuzz::NeighborResponder neighbors_{};
    // What the stack sent and when, until the script asks for it.
    std::deque<std::pair<std::chrono::microseconds, std::vector<std::byte>>> sent_{};
    std::chrono::microseconds                                                now_{0};
    std::array<Descriptor, 256>                                              descriptors_{};

    bool sink(Packet<Config::Traits>&& frame) {
        auto const d = frame.data();
        NetFuzz::requireWellFormed(d, stack_.host.mac);
        neighbors_.look(d);
        if(trace_) { traceSent(d); }
        sent_.emplace_back(now_, std::vector<std::byte>{d.begin(), d.end()});
        return true;
    }

    // With `trace` among the flags: every TCP segment the stack sends, when, on the standard error - all of them,
    // where packetdrill shows only the one a line did not expect.
    void traceSent(std::span<std::byte const> frame) const {
        if(frame.size() < ethHeader + 40 || loadBigEndian<std::uint16_t>(frame, 12) != 0x0800) {
            return;
        }
        auto const ip     = frame.subspan(ethHeader);
        auto const header = (std::to_integer<std::size_t>(ip[0]) & 0xf) * 4;
        if(std::to_integer<unsigned>(ip[9]) != 6 || ip.size() < header + 20) { return; }
        auto const segment = ip.subspan(header);
        auto const offset  = (std::to_integer<std::size_t>(segment[12]) >> 4) * 4;
        auto const length  = loadBigEndian<std::uint16_t>(ip, 2) - header - offset;
        auto const flags   = std::to_integer<unsigned>(segment[13]);
        std::fprintf(
          stderr,
          "packetdrill_stack: %lld.%06lld sent %s%s%s%s%s seq %u len %zu ack %u win %u\n",
          static_cast<long long>(now_.count() / 1'000'000),
          static_cast<long long>(now_.count() % 1'000'000),
          (flags & 0x02U) != 0 ? "S" : "",
          (flags & 0x01U) != 0 ? "F" : "",
          (flags & 0x04U) != 0 ? "R" : "",
          (flags & 0x08U) != 0 ? "P" : "",
          (flags & 0x10U) != 0 ? "." : "",
          loadBigEndian<std::uint32_t>(segment, 4),
          length,
          loadBigEndian<std::uint32_t>(segment, 8),
          static_cast<unsigned>(loadBigEndian<std::uint16_t>(segment, 14)));
    }

    // The stack has moved: a call that waits looks at it, and the main thread, whose lock this is, goes on when the
    // call waits again or its return is on the clock.
    void giveTurn(std::unique_lock<std::mutex>& lock) {
        if(turn_ != Turn::waiting) { return; }
        turn_ = Turn::looking;
        toLook_.notify_one();
        answered_.wait(lock, [this] { return turn_ == Turn::none || turn_ == Turn::waiting; });
    }

    // Moves the clock; one pass of the stack for each millisecond it crosses, and a waiting call's turn after it.
    void advance(std::unique_lock<std::mutex>& lock,
                 std::chrono::microseconds     by) {
        auto const target = now_ + by;
        while(std::chrono::duration_cast<std::chrono::milliseconds>(target)
              > std::chrono::duration_cast<std::chrono::milliseconds>(now_))
        {
            now_ = std::chrono::duration_cast<std::chrono::milliseconds>(now_)
                 + std::chrono::milliseconds{1};
            neighbors_.answer(stack_);
            FuzzClock::advance(std::chrono::milliseconds{1});
            stack_.serviceFast(FuzzClock::now());
            stack_.serviceSlow(FuzzClock::now());
            giveTurn(lock);
        }
        now_ = target;
    }

    // TCP and ICMP over IPv4 or IPv6 - what a script can expect; neighbour discovery and group reports are the link's.
    [[nodiscard]] static bool forTheScript(std::span<std::byte const> frame) {
        if(frame.size() < ethHeader + 20) { return false; }
        auto const type = loadBigEndian<std::uint16_t>(frame, 12);
        auto const ip   = frame.subspan(ethHeader);
        if(type == 0x0800) {
            auto const protocol = std::to_integer<unsigned>(ip[9]);
            return protocol == 6 || protocol == 1;
        }
        if(type == 0x86dd && ip.size() >= 41) {
            auto const next = std::to_integer<unsigned>(ip[6]);
            if(next == 6) { return true; }
            // ICMPv6 errors (types below 128) only: echo and neighbour discovery are not the script's.
            return next == 58 && std::to_integer<unsigned>(ip[40]) < 128;
        }
        return false;
    }

    // A descriptor number for a new socket: a real one of this process, on /dev/null, so that the number is the
    // lowest free one as a kernel's would be - and so that packetdrill, which at the end of a script close()s the
    // descriptors still open with the real call (socket.c, socket_close), closes one that exists.
    [[nodiscard]] std::optional<std::size_t> lowestFree() const {
        int const fd = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
        if(fd < 0) { return std::nullopt; }
        if(static_cast<std::size_t>(fd) >= descriptors_.size()
           || descriptors_[static_cast<std::size_t>(fd)].kind != Descriptor::Kind::free)
        {
            (void)::close(fd);
            return std::nullopt;
        }
        return static_cast<std::size_t>(fd);
    }

    [[nodiscard]] Descriptor* find(int              fd,
                                   Descriptor::Kind kind) {
        if(fd < 0 || static_cast<std::size_t>(fd) >= descriptors_.size()) { return nullptr; }
        auto& d = descriptors_[static_cast<std::size_t>(fd)];
        return d.kind == kind ? &d : nullptr;
    }

    static int fail(int error) {
        errno = error;
        return -1;
    }

    [[nodiscard]] static std::optional<std::uint16_t> portOf(sockaddr const* address,
                                                             socklen_t       length) {
        auto const endpoint = endpointOf(address, length);
        if(!endpoint) { return std::nullopt; }
        return endpoint->second;
    }

    [[nodiscard]] static std::optional<std::pair<IpAddr,
                                                 std::uint16_t>>
    endpointOf(sockaddr const* address,
               socklen_t       length) {
        if(address == nullptr) { return std::nullopt; }
        if(address->sa_family == AF_INET && length >= sizeof(sockaddr_in)) {
            sockaddr_in in{};
            std::memcpy(&in, address, sizeof in);
            std::array<std::byte, 4> octets{};
            std::memcpy(octets.data(), &in.sin_addr, octets.size());
            return std::pair{IpAddr{Ipv4Address{octets.begin(), octets.end()}}, ntohs(in.sin_port)};
        }
        if(address->sa_family == AF_INET6 && length >= sizeof(sockaddr_in6)) {
            sockaddr_in6 in{};
            std::memcpy(&in, address, sizeof in);
            std::array<std::byte, 16> octets{};
            std::memcpy(octets.data(), &in.sin6_addr, octets.size());
            return std::pair{IpAddr{Ipv6Address{std::span<std::byte const, 16>{octets}}},
                             ntohs(in.sin6_port)};
        }
        return std::nullopt;
    }

    static void writeAddress(Conn const& c,
                             sockaddr*   address,
                             socklen_t*  length) {
        if(address == nullptr || length == nullptr) { return; }
        if(!c.remoteIp.isV6() && *length >= sizeof(sockaddr_in)) {
            sockaddr_in in{};
            in.sin_family = AF_INET;
            in.sin_port   = htons(c.remotePort);
            std::memcpy(&in.sin_addr, c.remoteIp.v4().octets.data(), 4);
            std::memcpy(address, &in, sizeof in);
            *length = sizeof in;
        }
    }
};

Harness& harness(void* userdata) { return *static_cast<Harness*>(userdata); }

// The one harness of this process, for the report at exit.
Harness* running = nullptr;

void reportAtExit() {
    if(running != nullptr) { running->report(); }
}

std::span<std::byte> bytes(void*  buffer,
                           size_t count) {
    return {static_cast<std::byte*>(buffer), count};
}

std::span<std::byte const> bytes(void const* buffer,
                                 size_t      count) {
    return {static_cast<std::byte const*>(buffer), count};
}

int unsupported() {
    errno = ENOSYS;
    return -1;
}

// The interface's functions, each a thin step into the harness.
void pdFree(void* userdata) {
    running = nullptr;
    // packetdrill owned it since packetdrillInterfaceInit (userdata); it is ours again to end.
    std::unique_ptr<Harness> const owned{static_cast<Harness*>(userdata)};
}

int pdSocket(void* userdata,
             int   domain,
             int   type,
             int /* protocol */) {
    return harness(userdata).socket(domain, type);
}

int pdBind(void*           userdata,
           int             fd,
           sockaddr const* address,
           socklen_t       length) {
    return harness(userdata).bind(fd, address, length);
}

int pdListen(void* userdata,
             int   fd,
             int /* backlog */) {
    return harness(userdata).listen(fd);
}

int pdAccept(void*      userdata,
             int        fd,
             sockaddr*  address,
             socklen_t* length) {
    return harness(userdata).accept(fd, address, length);
}

int pdConnect(void*           userdata,
              int             fd,
              sockaddr const* address,
              socklen_t       length) {
    return harness(userdata).connect(fd, address, length);
}

ssize_t pdRead(void*  userdata,
               int    fd,
               void*  buffer,
               size_t count) {
    return harness(userdata).read(fd, bytes(buffer, count));
}

ssize_t pdRecv(void*  userdata,
               int    fd,
               void*  buffer,
               size_t count,
               int /* flags */) {
    return harness(userdata).read(fd, bytes(buffer, count));
}

ssize_t pdWrite(void*       userdata,
                int         fd,
                void const* buffer,
                size_t      count) {
    return harness(userdata).write(fd, bytes(buffer, count));
}

ssize_t pdSend(void*       userdata,
               int         fd,
               void const* buffer,
               size_t      count,
               int /* flags */) {
    return harness(userdata).write(fd, bytes(buffer, count));
}

ssize_t pdReadv(void*,
                int,
                iovec const*,
                int) {
    return unsupported();
}

ssize_t pdRecvfrom(void*,
                   int,
                   void*,
                   size_t,
                   int,
                   sockaddr*,
                   socklen_t*) {
    return unsupported();
}

ssize_t pdRecvmsg(void*,
                  int,
                  msghdr*,
                  int) {
    return unsupported();
}

ssize_t pdWritev(void*,
                 int,
                 iovec const*,
                 int) {
    return unsupported();
}

ssize_t pdSendto(void*,
                 int,
                 void const*,
                 size_t,
                 int,
                 sockaddr const*,
                 socklen_t) {
    return unsupported();
}

ssize_t pdSendmsg(void*,
                  int,
                  msghdr const*,
                  int) {
    return unsupported();
}

}   // namespace

extern "C" int pdFcntl(void* userdata,
                       int   fd,
                       int   command,
                       ...) {
    va_list arguments;
    va_start(arguments, command);
    int const argument = command == F_SETFL ? va_arg(arguments, int) : 0;
    va_end(arguments);
    return harness(userdata).fcntl(fd, command, argument);
}

extern "C" int pdIoctl(void*         userdata,
                       int           fd,
                       unsigned long request,
                       ...) {
    if(request != SIOCINQ) { return unsupported(); }
    va_list arguments;
    va_start(arguments, request);
    auto* const count = va_arg(arguments, int*);
    va_end(arguments);
    return harness(userdata).inq(fd, count);
}

namespace {

int pdClose(void* userdata,
            int   fd) {
    return harness(userdata).close(fd);
}

int pdShutdown(void* userdata,
               int   fd,
               int   how) {
    return harness(userdata).shutdown(fd, how);
}

int pdGetsockopt(void*,
                 int,
                 int,
                 int,
                 void*,
                 socklen_t*) {
    errno = ENOPROTOOPT;
    return -1;
}

int pdSetsockopt(void*       userdata,
                 int         fd,
                 int         level,
                 int         name,
                 void const* value,
                 socklen_t   length) {
    return harness(userdata).setsockopt(fd, level, name, value, length);
}

int pdPoll(void*,
           pollfd*,
           nfds_t,
           int) {
    return unsupported();
}

int pdNetdevSend(void*       userdata,
                 void const* buffer,
                 size_t      count) {
    return harness(userdata).netdevSend(bytes(buffer, count));
}

int pdNetdevReceive(void*      userdata,
                    void*      buffer,
                    size_t*    count,
                    long long* at) {
    return harness(userdata).netdevReceive(bytes(buffer, *count), *count, *at);
}

int pdUsleep(void*      userdata,
             useconds_t microseconds) {
    return harness(userdata).usleep(std::chrono::microseconds{microseconds});
}

int pdGettimeofday(void*    userdata,
                   timeval* time,
                   struct timezone* /* zone */) {
    return harness(userdata).gettimeofday(time);
}

int pdEpollCreate(void*,
                  int) {
    return unsupported();
}

int pdEpollCtl(void*,
               int,
               int,
               int,
               epoll_event*) {
    return unsupported();
}

int pdEpollWait(void*,
                int,
                epoll_event*,
                int,
                int) {
    return unsupported();
}

int pdPipe(void*,
           int*) {
    return unsupported();
}

int pdSplice(void*,
             int,
             loff_t*,
             int,
             loff_t*,
             size_t,
             unsigned int) {
    return unsupported();
}

// `name=A.B.C.D` among the flags (separated by spaces or commas): `ip=` the node's address, `peer=` the script's.
Ipv4Address addressFrom(char const*      flags,
                        std::string_view name,
                        Ipv4Address      otherwise) {
    std::string_view rest = flags == nullptr ? std::string_view{} : std::string_view{flags};
    while(!rest.empty()) {
        auto const end  = rest.find_first_of(" ,");
        auto const word = rest.substr(0, end);
        rest            = end == std::string_view::npos ? std::string_view{} : rest.substr(end + 1);
        if(word.starts_with(name) && word.substr(name.size()).starts_with('=')) {
            if(auto const address = Ipv4Address::fromText(word.substr(name.size() + 1))) {
                return *address;
            }
            std::fprintf(stderr,
                         "packetdrill_stack: not an address: %.*s\n",
                         static_cast<int>(word.size()),
                         word.data());
        }
    }
    return otherwise;
}

bool hasFlag(char const*      flags,
             std::string_view name) {
    std::string_view rest = flags == nullptr ? std::string_view{} : std::string_view{flags};
    while(!rest.empty()) {
        auto const end = rest.find_first_of(" ,");
        if(rest.substr(0, end) == name) { return true; }
        rest = end == std::string_view::npos ? std::string_view{} : rest.substr(end + 1);
    }
    return false;
}

}   // namespace

extern "C" void packetdrillInterfaceInit(char const*           flags,
                                         PacketdrillInterface* interface) {
    auto owned = std::make_unique<Harness>(addressFrom(flags, "ip", Config::ipConfig.ownIp),
                                           addressFrom(flags, "peer", Ipv4Address{"192.0.2.1"}),
                                           hasFlag(flags, "counters"),
                                           hasFlag(flags, "trace"));
    // packetdrill owns it from here, until it calls free (pdFree); `running` names it for the report at exit.
    running = owned.release();
    (void)std::atexit(reportAtExit);
    *interface = PacketdrillInterface{.userdata      = running,
                                      .free          = pdFree,
                                      .socket        = pdSocket,
                                      .bind          = pdBind,
                                      .listen        = pdListen,
                                      .accept        = pdAccept,
                                      .connect       = pdConnect,
                                      .read          = pdRead,
                                      .readv         = pdReadv,
                                      .recv          = pdRecv,
                                      .recvfrom      = pdRecvfrom,
                                      .recvmsg       = pdRecvmsg,
                                      .write         = pdWrite,
                                      .writev        = pdWritev,
                                      .send          = pdSend,
                                      .sendto        = pdSendto,
                                      .sendmsg       = pdSendmsg,
                                      .fcntl         = pdFcntl,
                                      .ioctl         = pdIoctl,
                                      .close         = pdClose,
                                      .shutdown      = pdShutdown,
                                      .getsockopt    = pdGetsockopt,
                                      .setsockopt    = pdSetsockopt,
                                      .poll          = pdPoll,
                                      .netdevSend    = pdNetdevSend,
                                      .netdevReceive = pdNetdevReceive,
                                      .usleep        = pdUsleep,
                                      .gettimeofday  = pdGettimeofday,
                                      .epollCreate   = pdEpollCreate,
                                      .epollCtl      = pdEpollCtl,
                                      .epollWait     = pdEpollWait,
                                      .pipe          = pdPipe,
                                      .splice        = pdSplice};
}
