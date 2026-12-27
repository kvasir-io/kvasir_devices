#pragma once
// A memory access port: the target's memory through its CSW, TAR and DRW (IHI 0074E C2), on a Dap. Words in runs with
// the address incrementing, bytes at any address, and one word sampled over and over.
//
//   - CSW is read once and written back with only the access size and the address increment changed: its other bits
//     (protection, security, the debug software enable) are the target's, as found.
//   - "Automatic address increment is only guaranteed to operate on the 10 least significant bits of the address"
//     (C2.2.2): a run ends at every 1 KiB boundary and TAR is written again behind it.
//   - A run that stops is taken up where it stopped, with TAR written again: the word the port had read ahead is lost
//     with the flags' clearing (B4.2.2), and a slower clock (damaged data) or idle cycles (WAIT) are in place by then
//     (Dap.hpp). `attempts` counts the tries in a row that got nowhere: a slow memory (an RP2350's flash read in its
//     boot ROM's serial mode) stops a run at every cache miss, and each try that got further starts the count again.
//   - Bytes that do not fill a word go as byte accesses, in the byte lane of their address (Table C2-4).
//   - batch(): a list of accesses as few bursts of the line - for a reader whose every step costs more than its
//     transfers (a probe's own loop over a target's log rings). It waits for nothing and sends nothing again: where the
//     target does not keep up the list ends, and what is left is asked for again by the accesses above.
#include "Dap.hpp"
#include "Protocol.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <type_traits>

namespace Kvasir { namespace Swd {

    /// One access of a list (MemAp::batch()): out.size() bytes read from `address`, or - `out` empty - `value` written
    /// to the word at `address`.
    struct MemAccess {
        std::uint32_t        address{};
        std::span<std::byte> out{};
        std::uint32_t        value{};
        /// A read of one word that clears what it reads (DHCSR's S_RESET_ST): made once on the target, whatever the
        /// answers say (Dap::takeOnce).
        bool clearsOnRead{};

        [[nodiscard]] constexpr bool isRead() const { return !out.empty(); }
    };

    template<typename D>
    class MemAp {
    public:
        static constexpr unsigned attempts
          = 8;   // of one run or access against a busy target or a bad line

        /// `base`: the port's address in the debug address space.
        constexpr MemAp(D&            dap,
                        std::uint32_t base)
          : dap_{dap}
          , base_{base} {}

        /// What this class believes of CSW and TAR is forgotten: after the target was reset or attached again.
        constexpr void forget() {
            keep_.reset();
            csw_.reset();
            tar_.reset();
        }

        Result<std::uint32_t> read32(std::uint32_t address) {
            std::uint32_t value{};
            if(auto const r = read(address, std::span{&value, 1}); !r) {
                return std::unexpected{r.error()};
            }
            return value;
        }

        /// A word that its read clears (MemAccess::clearsOnRead), as read32() waits for a busy target: made once on
        /// the target, and its value not lost to a WAIT (Dap::readOnce). An access the target failed (Error::accessFault)
        /// and one nobody answered are the caller's to ask for again.
        [[SWD_HOT]] Result<std::uint32_t> readOnce(std::uint32_t address) {
            for(unsigned attempt = 0;; ++attempt) {
                Result<std::uint32_t> value{};
                auto                  r = mode(wordIncrementing);
                if(r) { r = at(address); }
                if(r) {
                    value = dap_.readOnce(base_ + MemApRegister::drw);
                    if(value) {
                        moved(address, 4);
                        return value;
                    }
                    r = std::unexpected{value.error()};
                }
                tar_.reset();
                if(!worthAnotherTry(r.error()) || attempt + 1 == attempts) {
                    forget();
                    return std::unexpected{r.error() == Error::wait ? Error::busy : r.error()};
                }
            }
        }

        Result<void> write32(std::uint32_t address,
                             std::uint32_t value) {
            return write(address, std::span{&value, 1});
        }

        /// Words from a word address.
        Result<void> read(std::uint32_t            address,
                          std::span<std::uint32_t> out) {
            while(!out.empty()) {
                auto const n = std::min(out.size(), wordsToBoundary(address));
                if(auto const r = run(address,
                                      out.first(n),
                                      true,
                                      [this](auto part) {
                                          return dap_.readApRun(base_ + MemApRegister::drw, part);
                                      });
                   !r)
                {
                    return r;
                }
                address += static_cast<std::uint32_t>(4U * n);
                out = out.subspan(n);
            }
            return {};
        }

        /// Words to a word address.
        Result<void> write(std::uint32_t                  address,
                           std::span<std::uint32_t const> words) {
            while(!words.empty()) {
                auto const n = std::min(words.size(), wordsToBoundary(address));
                if(auto const r = run(address,
                                      words.first(n),
                                      true,
                                      [this](auto part) {
                                          return dap_.writeApRun(base_ + MemApRegister::drw, part);
                                      });
                   !r)
                {
                    return r;
                }
                address += static_cast<std::uint32_t>(4U * n);
                words = words.subspan(n);
            }
            return {};
        }

        /// The word at `address` out.size() times, as fast as the port reads it: a counter, a sampled program counter.
        Result<void> sample(std::uint32_t            address,
                            std::span<std::uint32_t> out) {
            return run(address, out, false, [this](auto part) {
                return dap_.readApRun(base_ + MemApRegister::drw, part);
            });
        }

        Result<void> readBytes(std::uint32_t        address,
                               std::span<std::byte> out) {
            while(!out.empty() && (address & 3U) != 0) {
                if(auto const r = readByte(address, out.front()); !r) { return r; }
                ++address;
                out = out.subspan(1);
            }
            auto const words = dap_.runBuffer();
            while(out.size() >= 4) {
                auto const n
                  = std::min(out.size() / 4U, words.size());   // the wire's run buffer at a time
                if(auto const r = read(address, words.first(n)); !r) { return r; }
                for(std::size_t i = 0; i < n; ++i) {
                    for(std::size_t b = 0; b < 4; ++b) {
                        out[(4U * i) + b] = static_cast<std::byte>((words[i] >> (8U * b)) & 0xFFU);
                    }
                }
                address += static_cast<std::uint32_t>(4U * n);
                out = out.subspan(4U * n);
            }
            for(; !out.empty(); out = out.subspan(1)) {
                if(auto const r = readByte(address, out.front()); !r) { return r; }
                ++address;
            }
            return {};
        }

        Result<void> writeBytes(std::uint32_t              address,
                                std::span<std::byte const> bytes) {
            while(!bytes.empty() && (address & 3U) != 0) {
                if(auto const r = writeByte(address, bytes.front()); !r) { return r; }
                ++address;
                bytes = bytes.subspan(1);
            }
            auto const words = dap_.runBuffer();
            while(bytes.size() >= 4) {
                auto const n = std::min(bytes.size() / 4U, words.size());
                for(std::size_t i = 0; i < n; ++i) {
                    words[i] = 0;
                    for(std::size_t b = 0; b < 4; ++b) {
                        words[i] |= std::to_integer<std::uint32_t>(bytes[(4U * i) + b]) << (8U * b);
                    }
                }
                if(auto const r = write(address, std::span<std::uint32_t const>{words.first(n)});
                   !r)
                {
                    return r;
                }
                address += static_cast<std::uint32_t>(4U * n);
                bytes = bytes.subspan(4U * n);
            }
            for(; !bytes.empty(); bytes = bytes.subspan(1)) {
                if(auto const r = writeByte(address, bytes.front()); !r) { return r; }
                ++address;
            }
            return {};
        }

        /// Transfers of one burst of batch(), and the longest stretch of reads that goes inside one (a longer one is
        /// a run of its own between two bursts).
        /// Idle cycles batch() puts behind every write to the access port that another transfer follows in the same
        /// burst. A write's access can only begin behind its data, a read's begins behind its request and has the
        /// data phase's 33 periods: a transfer that follows a write at once meets the port still at it and is
        /// answered WAIT (IHI 0074E B4.2.3) - on an RP2350 at 50 MHz the read of DRW right behind a write of TAR every
        /// time (710 lists of 710), behind 33 idle cycles none. Transfers of separate bursts have the time between
        /// the bursts.
        static constexpr std::uint8_t afterWriteIdle = 33;
        static constexpr std::size_t  batchTransfers = 64;
        static constexpr std::size_t  batchReads     = 56;

        /// Idle cycles behind every access port transfer of a list from here on, reads too: for a target whose bus
        /// clock is slow against the line, where an access outlasts what batch() leaves it and every list would end at
        /// its first WAIT. 0, as made: a target that keeps up.
        constexpr void paceLists(std::uint8_t idle) { listIdle_ = idle; }

        /// `list` carried out in order, in as few bursts of the line as it takes (Dap::burst, Dap::readRun): how many
        /// of its accesses were done, from the first on. All of them - or the list ended where the target did not take
        /// a transfer (busy, a failed access, a damaged word, no answer): nothing was sent again and no idle cycle
        /// spent, the Dap has looked into it as behind any transfer, and what the list leaves is the caller's to ask
        /// for again by read / readBytes / write32, which wait for a busy target. An access counts as done when the
        /// target acknowledged what proves it: a read's last value, and for a write the transfer behind it (a failed
        /// write is answered there) - the read of RDBUFF where the write ends a burst (Dap.hpp). A write that is not
        /// counted may have been made all the same: its access outlasted that proof.
        ///
        /// A read is made as the words that cover its bytes, by word accesses only: for memory where reading a
        /// neighbouring byte changes nothing (RAM, the System Control Space's registers at their word addresses). A
        /// write is of a word address. Nothing behind a read whose data arrived damaged is known not to have happened
        /// (Dap::burst): a list in which a write may only follow a good read is two lists.
        ///
        /// A read that clears what it reads (MemAccess::clearsOnRead: one word of a word address) is made between two
        /// bursts, with overrun detection off (Dap::takeOnce): a list that ends in front of it has not made it, and
        /// where it was made its value is there.
        [[SWD_HOT,
          gnu::noinline]] std::size_t
        batch(std::span<MemAccess const> list) {
            if(list.empty()) { return 0; }
            if(!mode(wordIncrementing)) { return 0; }
            Batch batch{*this};
            for(auto const& access : list) {
                if(!(access.clearsOnRead ? batch.readOnce(access)
                     : access.isRead()   ? batch.read(access)
                                         : batch.write(access)))
                {
                    break;
                }
            }
            return batch.finish();
        }

        /// One read as a list of batch() (its accesses, its bursts, its contract): how many bytes of `out` arrived,
        /// from the first on - out.size(), or where the list ended. They arrive in order, so the bytes behind are the
        /// caller's to read on from there (readBytes), and no word in front of them is read on the target again: only
        /// the one the port had read ahead when the transfer behind it was refused, as in a run taken up again. Bytes
        /// behind the count are left as they were.
        [[SWD_HOT,
          gnu::noinline]] std::size_t
        batchRead(std::uint32_t        address,
                  std::span<std::byte> out) {
            if(out.empty() || !mode(wordIncrementing)) { return 0; }
            MemAccess const access{.address = address, .out = out, .value = 0};
            Batch           batch{*this};
            static_cast<void>(batch.read(access));
            if(batch.finish() == 1) { return out.size(); }
            return batch.reached(access);
        }

    private:
        // The list under way: transfers gathered until a burst is full or a run of reads has to go in between, each
        // with where the data of its answer belongs and how many accesses are done once it was acknowledged.
        class Batch {
        public:
            [[SWD_HOT]] explicit constexpr Batch(MemAp& ap)
              : ap_{ap}
              , tar_{ap.tar_} {}

            [[SWD_HOT]] bool write(MemAccess const& access) {
                // the write, TAR in front of it where it is elsewhere, and room behind for the proof (flush())
                if((access.address & 3U) != 0 || !room(tar_ == access.address ? 2U : 3U)) {
                    return false;
                }
                at(access.address);
                add(Transfer{request(Port::access, false, drw), access.value}, {}, false);
                tar_       = behind(access.address, 1);
                openWrite_ = true;   // done once what follows it was acknowledged
                return true;
            }

            [[SWD_HOT]] bool read(MemAccess const& access) {
                std::uint32_t       word = access.address & ~3U;
                std::uint32_t const end
                  = (access.address + static_cast<std::uint32_t>(access.out.size()) + 3U) & ~3U;
                while(word != end) {
                    // by the bytes that are left, not by the lower address: `end` is 0 behind the last word there is
                    std::uint32_t const bytes
                      = std::min(end - word,
                                 addressIncrementSpan - (word & (addressIncrementSpan - 1U)));
                    std::uint32_t const spanEnd = word + bytes;
                    if(!span(access, word, std::size_t{bytes / 4U}, spanEnd == end)) {
                        return false;
                    }
                    word = spanEnd;
                }
                return true;
            }

            [[SWD_HOT]] bool readOnce(MemAccess const& access) {
                if((access.address & 3U) != 0 || access.out.size() != 4) { return false; }
                if constexpr(!std::remove_cvref_t<D>::keepsPosted) {
                    return read(access);
                } else {
                    if(!room(2)) { return false; }
                    at(access.address);
                    add(ap_.dap_.overrunOff(), {}, false);
                    if(!flush()) { return false; }
                    auto const value = ap_.dap_.takeOnce(ap_.base_ + MemApRegister::drw);
                    if(!value) {
                        failed_ = true;
                        return false;
                    }
                    put(Sink{.to = access.out, .skip = 0}, *value);
                    reached_ = access.out.data() + access.out.size();
                    flushed_ = ++index_;
                    tar_     = behind(access.address, 1);
                    add(ap_.dap_.overrunOn(), {}, false);
                    return true;
                }
            }

            /// The list's end - behind a write its proof (flush()), else CTRL/STAT - and what was done.
            [[SWD_HOT]] std::size_t finish() {
                if(count_ != 0 && !openWrite_ && room(1)) {
                    add(Transfer{request(Port::debug, true, Dp::ctrlStat), 0}, {}, false);
                }
                static_cast<void>(flush());
                if(failed_) {
                    ap_.tar_.reset();   // wherever it stopped
                } else {
                    ap_.tar_ = tar_;
                }
                return flushed_;
            }

            /// Of a list of the one `access`: how many of its bytes arrived, from its first on.
            [[nodiscard,
              SWD_HOT]] std::size_t
            reached(MemAccess const& access) const {
                return reached_ == nullptr ? 0
                                           : static_cast<std::size_t>(reached_ - access.out.data());
            }

        private:
            static constexpr std::uint8_t drw = MemApRegister::drw & 0xCU;
            static constexpr std::uint8_t tar = MemApRegister::tar & 0xCU;
            // tries in a row at a run that read nothing before the list is given up (span())
            static constexpr unsigned runTries = 2;

            // where the data of an answer goes: `to.size()` bytes of the word, from its byte `skip` on
            struct Sink {
                std::span<std::byte> to{};
                std::uint8_t         skip{};
            };

            // whether `word` is the access's first one and the access begins behind its first byte
            [[SWD_HOT]] static constexpr bool beginsInside(MemAccess const& access,
                                                           std::uint32_t    word) {
                return word != access.address && word == (access.address & ~3U);
            }

            [[SWD_HOT]] static constexpr Sink sinkOf(MemAccess const& access,
                                                     std::uint32_t    word) {
                // by the word's place in the access, not by its end's address: behind the last word of the address
                // space that is 0
                std::uint32_t const skip = beginsInside(access, word) ? access.address & 3U : 0U;
                std::uint32_t const at   = word + skip - access.address;
                std::uint32_t const n
                  = std::min(4U - skip, static_cast<std::uint32_t>(access.out.size()) - at);
                // (the place by pointer: at and n lie inside the access by the lines above, and a subspan's
                // check is a call of its own in a hardened build - one a transfer)
                return Sink{
                  .to   = std::span<std::byte>{access.out.data() + at, n},
                  .skip = static_cast<std::uint8_t>(skip)
                };
            }

            [[SWD_HOT]] static constexpr void put(Sink const&   sink,
                                                  std::uint32_t value) {
                if(sink.to.size() == 4) {   // a whole word: its four bytes, the lowest first
                    static_assert(std::endian::native == std::endian::little,
                                  "a word's bytes in memory are the target's: the lowest first");
                    auto const bytes = std::bit_cast<std::array<std::byte, 4>>(value);
                    std::ranges::copy(bytes, sink.to.begin());
                    return;
                }
                for(std::size_t i = 0; i != sink.to.size(); ++i) {
                    sink.to[i] = static_cast<std::byte>((value >> (8U * (sink.skip + i))) & 0xFFU);
                }
            }

            // A run's words from `word` on into the access's bytes: the first by put() where the access begins inside
            // it, the others whole as one block (a word's bytes are the memory's, the lowest first). A run never holds
            // the word the access ends inside: that is its span's last word, which RDBUFF brings (span()) - so every
            // word behind the first lies in the access whole (the subspan's bound checks it in a hardened build).
            [[SWD_HOT]] static void putRun(MemAccess const&               access,
                                           std::uint32_t                  word,
                                           std::span<std::uint32_t const> values) {
                if(values.empty()) { return; }   // a run that read nothing
                std::size_t i = 0;
                if(beginsInside(access, word)) {
                    put(sinkOf(access, word), values[0]);
                    i = 1;
                }
                static_assert(std::endian::native == std::endian::little,
                              "a word's bytes in memory are the target's: the lowest first");
                auto const bytes = std::as_bytes(values.subspan(i));
                std::ranges::copy(
                  bytes,
                  access.out
                    .subspan(word + static_cast<std::uint32_t>(4U * i) - access.address,
                             bytes.size())
                    .begin());
            }

            // TAR behind `accesses` word accesses from `address`: known, unless it reached the end of what is
            // guaranteed to count on (C2.2.2)
            [[SWD_HOT]] static constexpr std::optional<std::uint32_t> behind(std::uint32_t address,
                                                                             std::size_t accesses) {
                std::uint32_t const next = address + static_cast<std::uint32_t>(4U * accesses);
                if((next & (addressIncrementSpan - 1U)) == 0) { return std::nullopt; }
                return next;
            }

            // `count` words from `word`, inside one span of the address increment; `last`: the access ends with them
            [[SWD_HOT]] bool span(MemAccess const& access,
                                  std::uint32_t    word,
                                  std::size_t      count,
                                  bool             last) {
                if(count <= batchReads) {
                    if(!room(count + 2)) { return false; }
                    at(word);
                    // a read is answered with the value of the read before it (B4.2.2): the first with nothing
                    add(Transfer{request(Port::access, true, drw), 0}, {}, false);
                    for(std::size_t i = 1; i != count; ++i) {
                        add(Transfer{request(Port::access, true, drw), 0},
                            sinkOf(access, word + static_cast<std::uint32_t>(4U * (i - 1))),
                            false);
                    }
                } else {
                    // A run that a WAIT stops (an access now and then outlasts the transfer behind it: one in a few
                    // thousand of a running RP2350's at 50 MHz) is taken up at the word it stopped at - what it read
                    // is kept, the address written anew, the read of that word made again. Two tries in a row that
                    // read nothing end the list: a port too slow for a run is run()'s to deal with.
                    std::size_t got    = 0;   // of the count - 1 words the run brings
                    unsigned    failed = 0;
                    while(true) {
                        std::uint32_t const from = word + static_cast<std::uint32_t>(4U * got);
                        if(!room(2)) { return false; }
                        at(from);
                        add(Transfer{request(Port::access, true, drw), 0}, {}, false);
                        if(!flush()) { return false; }
                        auto const values = ap_.dap_.runBuffer().first(count - 1 - got);
                        auto const run = ap_.dap_.readRun(ap_.base_ + MemApRegister::drw, values);
                        putRun(access, from, values.first(run.good));
                        if(run.good != 0) {
                            reached_
                              = access.out.data()
                              + (from + static_cast<std::uint32_t>(4U * run.good) - access.address);
                        }
                        got += run.good;
                        if(got == count - 1) { break; }
                        tar_.reset();   // wherever it stopped
                        if(run.good != 0) { failed = 0; }
                        if(run.error != Error::wait || (run.good == 0 && ++failed == runTries)) {
                            failed_ = true;
                            return false;
                        }
                    }
                }
                // the last value, before anything else follows (B4.2.2: a write would not bring it)
                add(Transfer{request(Port::debug, true, Dp::rdbuff), 0},
                    sinkOf(access, word + static_cast<std::uint32_t>(4U * (count - 1))),
                    last);
                tar_ = behind(word, count);
                return true;
            }

            [[SWD_HOT]] constexpr void at(std::uint32_t address) {
                if(tar_ == address) { return; }
                add(Transfer{request(Port::access, false, tar), address}, {}, false);
                tar_ = address;
            }

            // a transfer more; `completes`: the access under way is done with its answer
            [[SWD_HOT]] constexpr void add(Transfer const& transfer,
                                           Sink const&     sink,
                                           bool            completes) {
                if(openWrite_) {
                    openWrite_ = false;
                    ++index_;
                }
                if(completes) { ++index_; }
                transfers_[count_] = transfer;
                // behind a write to the access port in the same burst (afterWriteIdle), and behind every access of a
                // slow target (paceLists())
                if(count_ != 0 && transfers_[count_ - 1].isAccessPort()) {
                    transfers_[count_].idleBefore = transfers_[count_ - 1].isRead()
                                                    ? ap_.listIdle_
                                                    : std::max(afterWriteIdle, ap_.listIdle_);
                }
                sinks_[count_]    = sink;
                doneWith_[count_] = index_;
                ++count_;
            }

            // room for `transfers` more in this burst, the burst so far sent if not
            [[SWD_HOT]] bool room(std::size_t transfers) {
                if(failed_) { return false; }
                if(count_ + transfers <= batchTransfers) { return true; }
                return flush();
            }

            // The burst so far sent. Behind a write the read of RDBUFF ends it, which proves the writes: a port that
            // buffers them can throw away what it has acknowledged, and the burst behind could not take back what was
            // counted here (Dap::burst).
            [[SWD_HOT]] bool flush() {
                if(failed_) { return false; }
                if(count_ == 0) { return true; }
                if(openWrite_) {
                    add(Transfer{request(Port::debug, true, Dp::rdbuff), 0}, {}, false);
                    auto& idle = transfers_[count_ - 1].idleBefore;
                    idle       = std::max(idle, ap_.dap_.settleIdle());
                }
                auto const burst
                  = ap_.dap_.burst(ap_.base_ + MemApRegister::drw,
                                   std::span<Transfer const>{transfers_}.first(count_),
                                   std::span{answers_}.first(count_));
                for(std::size_t i = 0; i != burst.good; ++i) { put(sinks_[i], answers_[i].data); }
                // the end of the last bytes put (reached()): an access's bytes arrive in order
                for(std::size_t i = burst.good; i != 0; --i) {
                    auto const& sink = sinks_[i - 1];
                    if(!sink.to.empty()) {
                        reached_ = sink.to.data() + sink.to.size();
                        break;
                    }
                }
                if(burst.good != 0) { flushed_ = doneWith_[burst.good - 1]; }
                failed_ = burst.good != count_;
                count_  = 0;
                return !failed_;
            }

            MemAp&                       ap_;
            std::optional<std::uint32_t> tar_;
            // not filled: an entry is written before it is read (count_)
            std::array<Transfer, batchTransfers>      transfers_;
            std::array<Answer, batchTransfers>        answers_;
            std::array<Sink, batchTransfers>          sinks_;
            std::array<std::uint16_t, batchTransfers> doneWith_;
            std::size_t                               count_{};
            std::uint16_t
              index_{};   // accesses done once every transfer gathered so far was acknowledged
            std::uint16_t flushed_{};   // accesses done by what the target has acknowledged
            std::byte*    reached_{};   // behind the last byte put (reached())
            bool          openWrite_{};
            bool          failed_{};
        };

        static constexpr std::uint32_t wordIncrementing
          = MemApRegister::Csw::sizeWord | MemApRegister::Csw::addrIncSingle;
        static constexpr std::uint32_t wordInPlace
          = MemApRegister::Csw::sizeWord | MemApRegister::Csw::addrIncOff;
        static constexpr std::uint32_t byteIncrementing
          = MemApRegister::Csw::sizeByte | MemApRegister::Csw::addrIncSingle;

        static constexpr std::size_t wordsToBoundary(std::uint32_t address) {
            return (addressIncrementSpan - (address & (addressIncrementSpan - 1U))) / 4U;
        }

        static constexpr bool worthAnotherTry(Error e) {
            return e == Error::wait || e == Error::parity;
        }

        Result<void> mode(std::uint32_t wanted) {
            if(!keep_) {
                auto const found = dap_.readAp(base_ + MemApRegister::csw);
                if(!found) { return std::unexpected{found.error()}; }
                keep_ = *found & ~(MemApRegister::Csw::sizeMask | MemApRegister::Csw::addrIncMask);
            }
            if(csw_ == wanted) { return {}; }
            csw_.reset();
            if(auto const r = dap_.writeAp(base_ + MemApRegister::csw, *keep_ | wanted); !r) {
                return r;
            }
            csw_ = wanted;
            return {};
        }

        Result<void> at(std::uint32_t address) {
            if(tar_ == address) { return {}; }
            tar_.reset();
            if(auto const r = dap_.writeAp(base_ + MemApRegister::tar, address); !r) { return r; }
            tar_ = address;
            return {};
        }

        // TAR behind an access that moved it: known, unless it reached the end of what is guaranteed to count on.
        constexpr void moved(std::uint32_t address,
                             std::size_t   bytes) {
            std::uint32_t const next = address + static_cast<std::uint32_t>(bytes);
            tar_.reset();
            if((next & (addressIncrementSpan - 1U)) != 0) { tar_ = next; }
        }

        // One run of words inside a 1 KiB span (or of one word in place), taken up again where it stopped.
        template<typename Span,
                 typename Run>
        Result<void> run(std::uint32_t address,
                         Span          words,
                         bool          incrementing,
                         Run           runOf) {
            std::size_t done   = 0;
            unsigned    failed = 0;   // tries in a row that got nowhere
            while(true) {
                std::uint32_t const from
                  = incrementing ? address + static_cast<std::uint32_t>(4U * done) : address;
                auto setUp = mode(incrementing ? wordIncrementing : wordInPlace);
                if(setUp) { setUp = at(from); }
                if(!setUp) {
                    if(!worthAnotherTry(setUp.error()) || ++failed == attempts) {
                        forget();
                        return setUp;
                    }
                    continue;
                }
                unsigned const idle = dap_.idleCycles();   // what goes in front of the run's fetch
                auto const     r    = runOf(words.subspan(done));
                if(r) {
                    if(incrementing) { moved(from, 4U * (words.size() - done)); }
                    return {};
                }
                tar_.reset();   // wherever it stopped
                done += r.error().done;
                // a slow memory stops a run at every slow word (a cache miss): a try that got further is no failed one,
                // and the count of tries that got nowhere starts again behind it;
                // a second try in a row that got nowhere behind a WAIT met a target slower than the line (Dap.hpp) - but
                // a run of one word is an access and its fetch, and idle cycles go in front of that: with more of
                // them left the clock stays (a DHCSR polled while its chip runs on the boot clock)
                if(r.error().error == Error::wait) {
                    if(r.error().done != 0) {
                        failed = 0;
                        continue;
                    }
                    bool const idleHelps
                      = words.size() - done == 1 && idle < std::remove_cvref_t<D>::maxIdle;
                    if(failed != 0 && !idleHelps) { static_cast<void>(dap_.tooSlowForRuns()); }
                }
                if(!worthAnotherTry(r.error().error) || ++failed == attempts) {
                    forget();
                    return std::unexpected{r.error().error == Error::wait ? Error::busy
                                                                          : r.error().error};
                }
            }
        }

        template<typename Access>
        Result<void> byteAccess(std::uint32_t address,
                                Access        access) {
            for(unsigned attempt = 0;; ++attempt) {
                auto r = mode(byteIncrementing);
                if(r) { r = at(address); }
                if(r) { r = access(); }
                if(r) {
                    moved(address, 1);
                    return {};
                }
                tar_.reset();
                if(!worthAnotherTry(r.error()) || attempt + 1 == attempts) {
                    forget();
                    return std::unexpected{r.error() == Error::wait ? Error::busy : r.error()};
                }
            }
        }

        Result<void> readByte(std::uint32_t address,
                              std::byte&    out) {
            return byteAccess(address, [&]() -> Result<void> {
                std::uint32_t lanes{};
                auto const    r = dap_.readApRun(base_ + MemApRegister::drw, std::span{&lanes, 1});
                if(!r) { return std::unexpected{r.error().error}; }
                out = static_cast<std::byte>((lanes >> (8U * (address & 3U))) & 0xFFU);
                return {};
            });
        }

        Result<void> writeByte(std::uint32_t address,
                               std::byte     value) {
            return byteAccess(address, [&]() -> Result<void> {
                return dap_.writeAp(base_ + MemApRegister::drw,
                                    std::to_integer<std::uint32_t>(value) << (8U * (address & 3U)));
            });
        }

        D&                           dap_;
        std::uint32_t                base_;
        std::optional<std::uint32_t> keep_{};   // CSW's bits that are not ours
        std::optional<std::uint32_t> csw_{};    // the size and increment written last
        std::optional<std::uint32_t> tar_{};
        std::uint8_t                 listIdle_{};   // paceLists()
    };

}}   // namespace Kvasir::Swd
