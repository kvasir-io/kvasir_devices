// MemoryIo (MemoryFrames.hpp) against the thing it stands in for: every step of one script is done on a socket
// pair of the kernel's and on a pair of queues in memory, and what each call returned - the count, the errno, the
// bytes - has to be the same. What "behaves as a socket pair" means is then the kernel's to say, not this file's.

#include "MemoryFrames.hpp"
#include "SimWire.hpp"

#include <array>
#include <cerrno>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <vector>

using namespace NetSim;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// What one call gave: its count, the errno when that is negative, and the bytes a read brought.
struct Step {
    long                   count{};
    int                    error{};
    std::vector<std::byte> bytes{};

    [[nodiscard]] bool operator==(Step const&) const = default;
};

[[nodiscard]] std::vector<std::byte> frameOf(std::size_t  size,
                                             std::uint8_t first) {
    std::vector<std::byte> frame(size);
    for(std::size_t i = 0; i < size; ++i) { frame[i] = static_cast<std::byte>(first + i); }
    return frame;
}

template<typename Io>
struct Pair {
    std::array<int, 2> ends{-1, -1};
    std::vector<Step>  steps{};

    Pair() { (void)Io::pair(ends); }

    Pair(Pair const&)            = delete;
    Pair& operator=(Pair const&) = delete;

    ~Pair() {
        for(int& end : ends) {
            if(end >= 0) { Io::close(end); }
        }
    }

    Step const& write(std::size_t                   end,
                      std::vector<std::byte> const& frame) {
        errno            = 0;
        auto const count = Io::write(ends[end], std::span<std::byte const>{frame});
        steps.push_back(
          Step{.count = static_cast<long>(count), .error = count < 0 ? errno : 0, .bytes = {}});
        return steps.back();
    }

    Step const& read(std::size_t end,
                     std::size_t room) {
        std::vector<std::byte> into(room);
        errno            = 0;
        auto const count = Io::read(ends[end], std::span<std::byte>{into});
        into.resize(count > 0 ? static_cast<std::size_t>(count) : 0);
        steps.push_back(Step{.count = static_cast<long>(count),
                             .error = count < 0 ? errno : 0,
                             .bytes = std::move(into)});
        return steps.back();
    }

    void close(std::size_t end) {
        Io::close(ends[end]);
        ends[end] = -1;
    }
};

// The script. Each part says what it expects of the memory pair; main() then asks that the kernel's pair gave the
// same, step for step.
template<typename Io>
[[nodiscard]] std::vector<Step> script(bool say) {
    auto const expect = [&](bool ok, char const* what) {
        if(say) { check(ok, what); }
    };
    std::vector<Step> all;
    auto const        keep
      = [&](Pair<Io>& pair) { all.insert(all.end(), pair.steps.begin(), pair.steps.end()); };
    {
        Pair<Io>   pair;
        auto const nothing = pair.read(1, 2048);
        expect(nothing.count == -1 && nothing.error == EAGAIN, "nothing sent: a read says EAGAIN");
        auto const sent = pair.write(0, frameOf(100, 1));
        auto const got  = pair.read(1, 2048);
        expect(sent.count == 100 && got.count == 100 && got.bytes == frameOf(100, 1),
               "a frame arrives at the other end, whole");
        (void)pair.write(0, frameOf(60, 2));
        (void)pair.write(0, frameOf(1500, 3));
        auto const firstOne  = pair.read(1, 2048);
        auto const secondOne = pair.read(1, 2048);
        expect(firstOne.bytes == frameOf(60, 2) && secondOne.bytes == frameOf(1500, 3),
               "two frames are two reads, in order: the boundaries are kept");
        (void)pair.write(1, frameOf(70, 4));
        auto const back = pair.read(0, 2048);
        expect(back.bytes == frameOf(70, 4) && pair.read(1, 2048).error == EAGAIN,
               "and the other way, to the other end only");
        (void)pair.write(0, frameOf(300, 5));
        auto const cut  = pair.read(1, 100);
        auto const rest = pair.read(1, 2048);
        expect(cut.count == 100 && cut.bytes == frameOf(100, 5) && rest.count == -1
                 && rest.error == EAGAIN,
               "a frame longer than the buffer is cut, and the rest of it is gone");
        keep(pair);
    }
    {
        Pair<Io> pair;
        (void)pair.write(0, frameOf(10, 6));
        (void)pair.write(0, frameOf(20, 7));
        pair.close(0);
        auto const one = pair.read(1, 2048);
        auto const two = pair.read(1, 2048);
        auto const end = pair.read(1, 2048);
        expect(one.bytes == frameOf(10, 6) && two.bytes == frameOf(20, 7) && end.count == 0,
               "what an end sent before it closed is still read, and then the read says 0: the "
               "other end is gone");
        auto const into = pair.write(1, frameOf(10, 8));
        expect(into.count == -1 && into.error == EPIPE,
               "a write to an end that is closed says EPIPE");
        keep(pair);
    }
    {
        // A queue that fills. How many frames that takes is the kernel's buffer on one side and queueFrames on the
        // other - not compared; what is: that a write is refused with EAGAIN then, and taken again after a read.
        Pair<Io>    pair;
        std::size_t taken = 0;
        while(taken < 100000
              && Io::write(pair.ends[0], std::span<std::byte const>{frameOf(1000, 9)}) > 0)
        {
            ++taken;
        }
        int const refusal = errno;
        expect(taken > 16 && taken < 100000 && refusal == EAGAIN,
               "a queue that is full refuses the next frame with EAGAIN");
        auto const made  = pair.read(1, 2048);
        auto const again = pair.write(0, frameOf(1000, 9));
        expect(made.count == 1000 && again.count == 1000, "and takes one again when one was read");
        keep(pair);
    }
    return all;
}

}   // namespace

int main() {
    // A write to a closed socket pair is a signal first, and only without it the EPIPE this file asks about.
    (void)std::signal(SIGPIPE, SIG_IGN);

    std::printf("frames in memory, beside a socket pair\n");
    auto const  memory = script<MemoryIo>(true);
    auto const  kernel = script<SocketIo>(false);
    std::size_t same   = 0;
    for(std::size_t i = 0; i < memory.size() && i < kernel.size(); ++i) {
        if(memory[i] == kernel[i]) {
            ++same;
        } else {
            std::printf(
              "  step %zu: memory %ld (errno %d, %zu bytes), the kernel %ld (errno %d, %zu "
              "bytes)\n",
              i,
              memory[i].count,
              memory[i].error,
              memory[i].bytes.size(),
              kernel[i].count,
              kernel[i].error,
              kernel[i].bytes.size());
        }
    }
    check(memory.size() == kernel.size() && same == memory.size() && !memory.empty(),
          "every step gave what the kernel's socket pair gave: " + std::to_string(same) + " of "
            + std::to_string(memory.size()));

    // A pair's numbers are not the kernel's, and a closed pair's place is used again.
    std::array<int, 2> first{};
    std::array<int, 2> second{};
    (void)MemoryIo::pair(first);
    MemoryIo::close(first[0]);
    MemoryIo::close(first[1]);
    (void)MemoryIo::pair(second);
    check(first[0] >= MemoryIo::first && first[0] != first[1] && second == first,
          "its descriptors are numbers of its own, and those of a closed pair are given out again");
    std::array<std::byte, 8> scratch{};
    errno = 0;
    check(MemoryIo::read(0, std::span<std::byte>{scratch}) == -1 && errno == EBADF,
          "a descriptor of the kernel's is not one of its");
    MemoryIo::close(second[0]);
    MemoryIo::close(second[1]);

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}
