#pragma once
// Where FdLink's descriptor comes from on Linux: a TAP device, a macvtap device, a packet socket, or a descriptor a
// parent process handed over. Each of them reads and writes whole Ethernet frames without a frame check sequence,
// which is all FdLink asks for (drivers/Linux/FdLink.hpp).
//
//   TAP        a virtual Ethernet interface whose other end is this descriptor: the kernel's own stack is the peer.
//              Created beforehand (`ip tuntap add dev <name> mode tap user <user>`), it opens without a privilege.
//   macvtap    a second hardware address on a real interface: the process is a host of its own on that network.
//   packet     every frame of an interface, as a capture sees it. Needs CAP_NET_RAW.
//   adopt      a descriptor opened by somebody else (a parent that had the privilege and dropped it).
//
// The key and the clock a process gives the stack are here too: the kernel's random numbers, and
// std::chrono::steady_clock as it is (it models the stack's ClockLike).

#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/Isn.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <fcntl.h>
#include <linux/if.h>
#include <linux/if_packet.h>
#include <linux/if_tun.h>
#include <net/ethernet.h>
#include <optional>
#include <string_view>
#include <sys/ioctl.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <unistd.h>
#include <utility>

namespace Kvasir::Linux {

// A descriptor that closes itself.
class Descriptor {
public:
    Descriptor() = default;

    explicit Descriptor(int descriptor) : descriptor_{descriptor} {}

    Descriptor(Descriptor const&)            = delete;
    Descriptor& operator=(Descriptor const&) = delete;

    Descriptor(Descriptor&& other) noexcept
      : descriptor_{std::exchange(other.descriptor_,
                                  -1)} {}

    Descriptor& operator=(Descriptor&& other) noexcept {
        if(this != &other) {
            reset();
            descriptor_ = std::exchange(other.descriptor_, -1);
        }
        return *this;
    }

    ~Descriptor() { reset(); }

    [[nodiscard]] int get() const { return descriptor_; }

    [[nodiscard]] explicit operator bool() const { return descriptor_ >= 0; }

    void reset() {
        if(descriptor_ >= 0) { (void)::close(descriptor_); }
        descriptor_ = -1;
    }

private:
    int descriptor_{-1};
};

// Why an open failed: the step that refused, and the system's reason (an errno value).
struct OpenError {
    std::string_view step;
    int              error{};
};

using Opened = std::expected<Descriptor, OpenError>;

namespace Detail {
    [[nodiscard]] inline std::unexpected<OpenError> failed(std::string_view step) {
        return std::unexpected{
          OpenError{step, errno}
        };
    }

    // An interface name as the kernel takes it: at most IFNAMSIZ - 1 characters, then a zero.
    [[nodiscard]] inline bool nameInto(std::string_view name,
                                       ifreq&           request) {
        if(name.empty() || name.size() >= IFNAMSIZ) { return false; }
        std::ranges::copy(name, request.ifr_name);
        return true;
    }

    [[nodiscard]] inline std::unexpected<OpenError> badName() {
        return std::unexpected{
          OpenError{"interface name", ENAMETOOLONG}
        };
    }

    // The interface's index, asked through any socket.
    [[nodiscard]] inline std::expected<int,
                                       OpenError>
    indexOf(std::string_view interface) {
        ifreq request{};
        if(!nameInto(interface, request)) { return badName(); }
        Descriptor const query{::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
        if(!query) { return failed("socket"); }
        if(::ioctl(query.get(), SIOCGIFINDEX, &request) != 0) { return failed("interface index"); }
        return request.ifr_ifindex;
    }

    // Frames as they are: a TAP flag set of "Ethernet frames, no packet information header, no virtio header".
    [[nodiscard]] inline bool plainFrames(int              descriptor,
                                          std::string_view name) {
        ifreq request{};
        if(!name.empty() && !nameInto(name, request)) {
            errno = ENAMETOOLONG;
            return false;
        }
        request.ifr_flags = IFF_TAP | IFF_NO_PI;
        return ::ioctl(descriptor, TUNSETIFF, &request) == 0;
    }
}   // namespace Detail

// The TAP device `name`. It exists already (opening one that somebody created for this user needs no privilege) or
// is created by this call, which needs CAP_NET_ADMIN in the network namespace.
[[nodiscard]] inline Opened openTap(std::string_view name) {
    Descriptor tap{::open("/dev/net/tun", O_RDWR | O_NONBLOCK | O_CLOEXEC)};
    if(!tap) { return Detail::failed("open /dev/net/tun"); }
    if(!Detail::plainFrames(tap.get(), name)) { return Detail::failed("attach to the TAP device"); }
    return tap;
}

// The macvtap interface `interface`: its character device is /dev/tap<interface index>. A macvtap hands out frames
// behind a virtio header unless told otherwise; this tells it otherwise.
[[nodiscard]] inline Opened openMacvtap(std::string_view interface) {
    auto const index = Detail::indexOf(interface);
    if(!index) { return std::unexpected{index.error()}; }

    std::array<char, 32> path{};
    auto const           prefix = std::string_view{"/dev/tap"};
    std::ranges::copy(prefix, path.begin());
    // The index in decimal, written from its last digit backwards.
    std::array<char, 12> digits{};
    std::size_t          count = 0;
    for(auto value = static_cast<unsigned>(*index); value != 0 || count == 0; value /= 10) {
        digits[count++] = static_cast<char>('0' + value % 10);
    }
    for(std::size_t i = 0; i < count; ++i) { path[prefix.size() + i] = digits[count - 1 - i]; }

    Descriptor tap{::open(path.data(), O_RDWR | O_NONBLOCK | O_CLOEXEC)};
    if(!tap) { return Detail::failed("open the macvtap device"); }
    if(!Detail::plainFrames(tap.get(), {})) {
        return Detail::failed("switch the virtio header off");
    }
    return tap;
}

// Every frame of `interface`, as a capture sees it, and a way to send frames on it. Frames this process sends do
// not come back. Needs CAP_NET_RAW.
[[nodiscard]] inline Opened openPacket(std::string_view interface) {
    auto const index = Detail::indexOf(interface);
    if(!index) { return std::unexpected{index.error()}; }

    Descriptor packet{
      ::socket(AF_PACKET, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, htons(ETH_P_ALL))};
    if(!packet) { return Detail::failed("packet socket"); }

    sockaddr_ll address{};
    address.sll_family   = AF_PACKET;
    address.sll_protocol = htons(ETH_P_ALL);
    address.sll_ifindex  = *index;
    // sockaddr_ll is what bind() takes for a packet socket; the cast is the socket API's.
    if(::bind(packet.get(), reinterpret_cast<sockaddr const*>(&address), sizeof(address)) != 0) {
        return Detail::failed("bind to the interface");
    }
    int const ignore = 1;
    if(::setsockopt(packet.get(), SOL_PACKET, PACKET_IGNORE_OUTGOING, &ignore, sizeof(ignore)) != 0)
    {
        return Detail::failed("ignore outgoing frames");
    }
    return packet;
}

// A descriptor somebody else opened: made non-blocking, as FdLink needs it, and owned from here on.
[[nodiscard]] inline Opened adopt(int descriptor) {
    int const flags = ::fcntl(descriptor, F_GETFL);
    if(flags < 0) { return Detail::failed("read the descriptor's flags"); }
    if(::fcntl(descriptor, F_SETFL, flags | O_NONBLOCK) != 0) {
        return Detail::failed("make it non-blocking");
    }
    return Descriptor{descriptor};
}

// The hardware address of `interface`: a macvtap's is the one its frames must carry.
[[nodiscard]] inline std::expected<Kvasir::Net::MacAddress,
                                   OpenError>
hardwareAddressOf(std::string_view interface) {
    ifreq request{};
    if(!Detail::nameInto(interface, request)) { return Detail::badName(); }
    Descriptor const query{::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
    if(!query) { return Detail::failed("socket"); }
    if(::ioctl(query.get(), SIOCGIFHWADDR, &request) != 0) {
        return Detail::failed("hardware address");
    }
    Kvasir::Net::MacAddress address{};
    for(std::size_t i = 0; i < address.octets.size(); ++i) {
        address.octets[i] = static_cast<std::byte>(request.ifr_hwaddr.sa_data[i]);
    }
    return address;
}

// A key for NetStack from the kernel's random numbers; nothing when the kernel gives none.
[[nodiscard]] inline std::optional<Kvasir::Net::SecretKey> randomKey() {
    std::array<std::uint64_t, 2> words{};
    if(::getrandom(words.data(), sizeof(words), 0) != static_cast<ssize_t>(sizeof(words))) {
        return std::nullopt;
    }
    return Kvasir::Net::SecretKey{.k0 = words[0], .k1 = words[1]};
}

}   // namespace Kvasir::Linux
