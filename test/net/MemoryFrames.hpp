#pragma once
// Frame queues inside the process that behave as a non-blocking SOCK_SEQPACKET socket pair does - which is what the
// link driver (FdLink) and the simulation's wire ask of a descriptor - without a system call. A run of the
// simulation is then function calls only, and a fuzzer gets its thousands of runs (fuzz_sim).
//
// The contract, as the kernel's socket pair has it (test_memory_frames.cpp runs both side by side):
//
//   write   the whole frame goes into the other end's queue. A full queue refuses it: -1, EAGAIN. The other end
//           closed: -1, EPIPE.
//   read    one whole frame. What does not fit the buffer is cut off and gone. Nothing waiting: -1, EAGAIN -
//           or 0, once the other end is closed.
//   close   the end is gone, and what waited in its queue with it. What it had sent can still be read.
//
// The "descriptors" are numbers of its own, from `first` on - never one of the kernel's, so that a mix-up is a
// failed call and not a read from somebody's file.

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstddef>
#include <deque>
#include <span>
#include <sys/types.h>
#include <vector>

namespace NetSim {

struct MemoryIo {
    static constexpr int first = 1 << 20;
    // How many frames wait in one end's queue before a write is refused: a socket's buffer, counted in frames. The
    // kernel's default takes a few hundred small ones.
    static constexpr std::size_t queueFrames = 256;

    static int pair(std::array<int,
                               2>& ends) {
        std::size_t const a = fresh(none);
        std::size_t const b = fresh(a);
        table()[a]          = End{.inbox = {}, .peer = b, .open = true};
        table()[b]          = End{.inbox = {}, .peer = a, .open = true};
        ends                = {first + static_cast<int>(a), first + static_cast<int>(b)};
        return 0;
    }

    static ssize_t read(int                  descriptor,
                        std::span<std::byte> into) {
        End* const end = find(descriptor);
        if(end == nullptr) {
            errno = EBADF;
            return -1;
        }
        if(end->inbox.empty()) {
            if(!table()[end->peer].open) { return 0; }
            errno = EAGAIN;
            return -1;
        }
        auto const&       frame = end->inbox.front();
        std::size_t const count = std::min(frame.size(), into.size());
        std::copy_n(frame.begin(), count, into.begin());
        end->inbox.pop_front();
        return static_cast<ssize_t>(count);
    }

    static ssize_t write(int                        descriptor,
                         std::span<std::byte const> from) {
        End* const end = find(descriptor);
        if(end == nullptr) {
            errno = EBADF;
            return -1;
        }
        End& peer = table()[end->peer];
        if(!peer.open) {
            errno = EPIPE;
            return -1;
        }
        if(peer.inbox.size() >= queueFrames) {
            errno = EAGAIN;
            return -1;
        }
        peer.inbox.emplace_back(from.begin(), from.end());
        return static_cast<ssize_t>(from.size());
    }

    static void close(int descriptor) {
        End* const end = find(descriptor);
        if(end == nullptr) { return; }
        end->open = false;
        end->inbox.clear();
    }

private:
    struct End {
        std::deque<std::vector<std::byte>> inbox{};
        std::size_t                        peer{0};
        bool                               open{false};
    };

    [[nodiscard]] static std::vector<End>& table() {
        static std::vector<End> ends;
        return ends;
    }

    [[nodiscard]] static End* find(int descriptor) {
        if(descriptor < first) { return nullptr; }
        auto const index = static_cast<std::size_t>(descriptor - first);
        if(index >= table().size() || !table()[index].open) { return nullptr; }
        return &table()[index];
    }

    static constexpr std::size_t none = ~std::size_t{0};

    // A slot nobody refers to any more - closed, and its other end closed too (an open other end still asks for it
    // by number) - that is not `taken`; otherwise a new one.
    [[nodiscard]] static std::size_t fresh(std::size_t taken) {
        auto& ends = table();
        for(std::size_t index = 0; index < ends.size(); ++index) {
            if(index != taken && !ends[index].open
               && (ends[index].peer >= ends.size() || !ends[ends[index].peer].open))
            {
                return index;
            }
        }
        ends.emplace_back();
        ends.back().peer = none;   // nobody yet
        return ends.size() - 1;
    }
};

}   // namespace NetSim
