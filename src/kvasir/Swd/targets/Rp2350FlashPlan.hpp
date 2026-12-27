#pragma once
// What a flashing of the RP2350's flash decides before it erases anything, as pure functions (Rp2350Flash.hpp's
// FlashWriter does the reads they stand on): the unit of the image (one 64 KiB block of the flash), the erase kind of
// each of its halves, which sectors are then written, the erase and program calls of the boot ROM that do it, the
// padding block of a SHA-256 message, the sector pairs that prove a flash part's size.
//
// Units. A unit is one 64 KiB block of the flash - the block a 64 KiB block erase (D8h) erases: "the 64KB Block Erase
// instruction sets all memory within a specified block (16 sectors) to the erased state of all 1s (FFh)" (W25Q32JV
// "64KB Block Erase (D8h)"; W25Q16JV, W25Q128JV the same; PY25Q128HA 10.28 "Block Erase (BE) (D8H)") - and a half is
// the 32 KiB the 32KB block erase (52h) erases. A sector is the 4 KiB of a sector erase (20h). A mask holds one bit a
// sector of a unit, bit 0 the lowest.
//
// The erase kind (eraseKinds) is a function of the part's typical times and of what it costs to bring the data of a
// sector into the target's RAM (a "stage"), nothing else:
//   - every wanted sector is erased before it is programmed, blank or not: "Page Program ... at previously erased
//     (FFh) memory locations" (W25Q32JV "Page Program (02h)") - a sector that reads FFh behind an erase that was cut
//     is not that;
//   - sectors cost n x (tSE + 16 tPP); a half tBE1 + 8 x 16 tPP for the image's sectors in it, a block tBE2 + 16 x 16
//     tPP the same, each plus the part of staging those sectors that does not fit inside the erase; the larger erase
//     is taken only where it costs less by more than one sector's cost - it rewrites sectors that were equal, and they
//     become wanted. With the W25Q rows (tSE 45, tBE1 120, tBE2 150, tPP 0.4 ms typical; W25Q32JV 8.6 "AC Electrical
//     Characteristics") and a stage of 8.1 ms a sector: 52h from 5 differing sectors of a half, D8h from 6 of a block
//     spread over both halves (the static_asserts below);
//   - ownership first: D8h only where every sector of the block is the image's or proven blank, 52h the same for its
//     half; a part without a row erases by sectors alone.
#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace Kvasir { namespace Swd { namespace Rp2350 { namespace FlashPlan {

    inline constexpr std::uint32_t sectorBytes = 4096;
    inline constexpr std::uint32_t unitSectors = 16;
    inline constexpr std::uint32_t unitBytes   = sectorBytes * unitSectors;
    inline constexpr std::uint32_t halfSectors = unitSectors / 2U;
    inline constexpr std::uint32_t halfBytes   = sectorBytes * halfSectors;
    inline constexpr std::uint32_t pageBytes
      = 256;   // flash_range_program's unit (RP2350 datasheet 5.4.8.11)
    inline constexpr std::uint32_t pagesPerSector = sectorBytes / pageBytes;

    /// One bit a sector of a unit, bit 0 the lowest address.
    using Mask = std::uint16_t;

    inline constexpr Mask allSectors = 0xFFFF;

    /// The sectors of half `h` (0: the lower 32 KiB).
    [[nodiscard]] constexpr Mask halfOf(unsigned h) {
        return static_cast<Mask>(h == 0 ? 0x00FFU : 0xFF00U);
    }

    [[nodiscard]] constexpr unsigned count(Mask m) {
        return static_cast<unsigned>(std::popcount(static_cast<unsigned>(m)));
    }

    /// The commands (W25Q32JV "Instructions"; PY25Q128HA 10.26 - 10.28).
    inline constexpr std::uint8_t sectorErase = 0x20;
    inline constexpr std::uint8_t halfErase   = 0x52;
    inline constexpr std::uint8_t blockErase  = 0xD8;

    using Nanoseconds = std::chrono::duration<std::uint64_t, std::nano>;

    /// A typical and a maximum time of an "AC Electrical Characteristics" row.
    struct PartTime {
        Nanoseconds typical{};
        Nanoseconds maximum{};
    };

    /// A part's program and erase times: tPP (a page), tSE (20h), tBE1 (52h), tBE2 (D8h).
    struct PartTimes {
        PartTime page{};
        PartTime sector{};
        PartTime half{};
        PartTime block{};
    };

    /// How a half of a unit is erased; a block erase (D8h) is `block` in both halves. The values are the order of the
    /// wire's FlashErase.
    enum class Erase : std::uint8_t {
        none,      // nothing in it is erased
        sectors,   // its wanted sectors, by 20h
        half,      // the half, by 52h
        block      // the unit, by D8h
    };

    /// What the kind is chosen by: the part's typical times and a sector's stage.
    struct Costs {
        Nanoseconds sector{};   // tSE
        Nanoseconds half{};     // tBE1
        Nanoseconds block{};    // tBE2
        Nanoseconds page{};     // tPP
        Nanoseconds stage{};    // a sector's data into the target's RAM
    };

    [[nodiscard]] constexpr Costs costsOf(PartTimes const& t,
                                          Nanoseconds      stage) {
        return Costs{.sector = t.sector.typical,
                     .half   = t.half.typical,
                     .block  = t.block.typical,
                     .page   = t.page.typical,
                     .stage  = stage};
    }

    /// A unit's plan: the image's sectors in it (`present`), those of them whose content differs from the image
    /// (`differ`), those the larger erases may cover (`owned`: present or proven blank), and what is decided - the
    /// kind of each half and the sectors then written (`wanted`).
    struct UnitPlan {
        std::uint32_t        offset{};   // the unit's first byte in the flash
        Mask                 present{};
        Mask                 differ{};
        Mask                 owned{};
        std::array<Erase, 2> erase{};
        Mask                 wanted{};
        bool                 operator==(UnitPlan const&) const = default;
    };

    /// A sector's cost: its erase and its 16 pages.
    [[nodiscard]] constexpr Nanoseconds sectorCost(Costs const& c) {
        return c.sector + (pagesPerSector * c.page);
    }

    /// A larger erase over `programmed` sectors: the erase, their pages, and what staging them takes beyond the
    /// erase's own time (the stages are written while the chip erases).
    [[nodiscard]] constexpr Nanoseconds largerCost(Nanoseconds  erase,
                                                   unsigned     programmed,
                                                   Costs const& c) {
        Nanoseconds const staging = programmed * c.stage;
        return erase + (programmed * pagesPerSector * c.page)
             + (staging > erase ? staging - erase : Nanoseconds{});
    }

    /// The kinds and the wanted sectors of `plan` (its present, differ and owned are read); `sectorsOnly`: a part
    /// without a row. The larger erase is taken where it is permitted and costs less than the smaller choice by more
    /// than one sector's cost; the sectors of the image under it become wanted.
    [[nodiscard]] constexpr UnitPlan decided(UnitPlan     plan,
                                             Costs const& c,
                                             bool         sectorsOnly) {
        Mask const                 differ = plan.differ & plan.present;
        std::array<Nanoseconds, 2> best{};
        std::array<bool, 2>        halfTaken{};
        for(unsigned h = 0; h < 2; ++h) {
            Mask const        hm        = halfOf(h);
            Nanoseconds const sectors   = count(differ & hm) * sectorCost(c);
            bool const        permitted = !sectorsOnly && (plan.owned & hm) == hm;
            Nanoseconds const half      = largerCost(c.half, count(plan.present & hm), c);
            halfTaken[h] = permitted && (differ & hm) != 0 && half + sectorCost(c) < sectors;
            best[h]      = halfTaken[h] ? half : sectors;
        }
        bool const blockPermitted = !sectorsOnly && plan.owned == allSectors;
        bool const block
          = blockPermitted && differ != 0
         && largerCost(c.block, count(plan.present), c) + sectorCost(c) < best[0] + best[1];
        plan.wanted = 0;
        for(unsigned h = 0; h < 2; ++h) {
            Mask const hm = halfOf(h);
            if(block) {
                plan.erase[h] = Erase::block;
                plan.wanted |= static_cast<Mask>(plan.present & hm);
            } else if(halfTaken[h]) {
                plan.erase[h] = Erase::half;
                plan.wanted |= static_cast<Mask>(plan.present & hm);
            } else {
                plan.erase[h] = (differ & hm) != 0 ? Erase::sectors : Erase::none;
                plan.wanted |= static_cast<Mask>(differ & hm);
            }
        }
        return plan;
    }

    /// The present sectors of `plan` that need no hash any more, `hashed` of them hashed and `plan.differ` of those
    /// found differing: those of a half that a larger erase covers whatever the rest holds. More differing sectors
    /// never make a sector erase cheaper, so the decision with the rest taken as equal stands for any rest. Only
    /// where the larger erase is permitted (`plan.owned`), and only for a half, never sectors elsewhere.
    [[nodiscard]] constexpr Mask settled(UnitPlan const& plan,
                                         Mask            hashed,
                                         Costs const&    c,
                                         bool            sectorsOnly) {
        UnitPlan assumed = plan;
        assumed.differ   = static_cast<Mask>(plan.differ & hashed);
        UnitPlan const d = decided(assumed, c, sectorsOnly);
        Mask           s = 0;
        for(unsigned h = 0; h < 2; ++h) {
            if(d.erase[h] == Erase::half || d.erase[h] == Erase::block) {
                s |= static_cast<Mask>(plan.present & halfOf(h) & ~hashed);
            }
        }
        return s;
    }

    /// The sectors an erase kind of `plan` covers: a whole half for 52h and D8h, the wanted ones for sectors.
    [[nodiscard]] constexpr Mask erasedBy(UnitPlan const& plan) {
        Mask m = 0;
        for(unsigned h = 0; h < 2; ++h) {
            if(plan.erase[h] == Erase::half || plan.erase[h] == Erase::block) {
                m |= halfOf(h);
            } else if(plan.erase[h] == Erase::sectors) {
                m |= static_cast<Mask>(plan.wanted & halfOf(h));
            }
        }
        return m;
    }

    /// The sectors the larger erases of `plan` cover (52h, D8h): those that must be owned.
    [[nodiscard]] constexpr Mask largerErasedBy(UnitPlan const& plan) {
        Mask m = 0;
        for(unsigned h = 0; h < 2; ++h) {
            if(plan.erase[h] == Erase::half || plan.erase[h] == Erase::block) { m |= halfOf(h); }
        }
        return m;
    }

    /// flash_range_erase(addr, count, block_size, block_cmd)'s arguments (RP2350 datasheet 5.4.8.10: "will use the
    /// larger block erase where possible"; a chip sent exactly the block command for an aligned block wholly inside
    /// the range and 20h else).
    struct EraseCall {
        std::uint32_t offset{};
        std::uint32_t bytes{};
        std::uint32_t blockBytes{};
        std::uint8_t  command{};
        bool          operator==(EraseCall const&) const = default;
    };

    /// Runs of 20h at most this many sectors a call (4 x tSE 400 ms x 1.25 = 2 s: one call's bound stays at or below
    /// the block erase's).
    inline constexpr unsigned eraseRunMost = 4;

    /// The erase calls of a unit, at most this many: one a sector (a part without a row erases one a call).
    inline constexpr std::size_t eraseCallsMost = unitSectors;

    struct EraseCalls {
        std::array<EraseCall, eraseCallsMost> calls{};
        std::size_t                           size{};
    };

    /// The erase calls of `plan`, `runMost` sectors a run of 20h at most; the call that covers the sector `first`
    /// (an index in the unit; none: 16 or more) comes first - the image's first sector is erased by the flashing's
    /// first chip call.
    [[nodiscard]] constexpr EraseCalls eraseCalls(UnitPlan const& plan,
                                                  unsigned        first,
                                                  unsigned        runMost) {
        EraseCalls out{};
        auto       add = [&out](EraseCall const& call) {
            if(out.size < out.calls.size()) { out.calls[out.size++] = call; }
        };
        if(plan.erase[0] == Erase::block) {
            add(EraseCall{.offset     = plan.offset,
                          .bytes      = unitBytes,
                          .blockBytes = unitBytes,
                          .command    = blockErase});
        } else {
            for(unsigned h = 0; h < 2; ++h) {
                std::uint32_t const at = plan.offset + (h * halfBytes);
                if(plan.erase[h] == Erase::half) {
                    add(EraseCall{.offset     = at,
                                  .bytes      = halfBytes,
                                  .blockBytes = halfBytes,
                                  .command    = halfErase});
                    continue;
                }
                if(plan.erase[h] != Erase::sectors) { continue; }
                for(unsigned s = h * halfSectors; s < (h + 1U) * halfSectors;) {
                    if((plan.wanted & (1U << s)) == 0) {
                        ++s;
                        continue;
                    }
                    unsigned n = 0;
                    while(s + n < (h + 1U) * halfSectors && n < runMost
                          && (plan.wanted & (1U << (s + n))) != 0)
                    {
                        ++n;
                    }
                    add(EraseCall{.offset     = plan.offset + (s * sectorBytes),
                                  .bytes      = n * sectorBytes,
                                  .blockBytes = sectorBytes,
                                  .command    = sectorErase});
                    s += n;
                }
            }
        }
        for(std::size_t i = 0; i < out.size; ++i) {
            std::uint32_t const at = plan.offset + (first * sectorBytes);
            if(first < unitSectors && out.calls[i].offset <= at
               && at < out.calls[i].offset + out.calls[i].bytes)
            {
                EraseCall const covering = out.calls[i];
                for(std::size_t j = i; j > 0; --j) { out.calls[j] = out.calls[j - 1U]; }
                out.calls[0] = covering;
                break;
            }
        }
        return out;
    }

    /// The sectors of the unit at `unitOffset` that `call` erases (its commands as the ROM sends them; the part erases
    /// the whole block or half a command's address lies in) - none when it reaches outside the unit or is off a
    /// sector.
    [[nodiscard]] constexpr std::optional<Mask> sectorsOf(EraseCall const& call,
                                                          std::uint32_t    unitOffset) {
        if(call.offset % sectorBytes != 0 || call.bytes % sectorBytes != 0 || call.bytes == 0
           || call.offset < unitOffset || call.offset + call.bytes > unitOffset + unitBytes)
        {
            return std::nullopt;
        }
        bool const known = (call.command == sectorErase && call.blockBytes == sectorBytes)
                        || (call.command == halfErase && call.blockBytes == halfBytes)
                        || (call.command == blockErase && call.blockBytes == unitBytes);
        if(!known) { return std::nullopt; }
        Mask                m     = 0;
        std::uint32_t const first = (call.offset - unitOffset) / sectorBytes;
        for(std::uint32_t s = first; s < first + (call.bytes / sectorBytes); ++s) {
            m |= static_cast<Mask>(1U << s);
        }
        return m;
    }

    /// Whether `call` may be made for `plan`: inside the unit, a command the plan chose for the sectors it covers,
    /// and every sector it erases either wanted or under a larger erase the plan chose (owned) - the check before every
    /// erase call.
    [[nodiscard]] constexpr bool eraseAllowed(EraseCall const& call,
                                              UnitPlan const&  plan) {
        auto const covered = sectorsOf(call, plan.offset);
        if(!covered || (*covered & ~erasedBy(plan)) != 0) { return false; }
        for(unsigned h = 0; h < 2; ++h) {
            if((*covered & halfOf(h)) == 0) { continue; }
            Erase const kind = plan.erase[h];
            bool const  fits = (kind == Erase::block && call.command == blockErase)
                            || (kind == Erase::half && call.command == halfErase)
                            || (kind == Erase::sectors && call.command == sectorErase);
            if(!fits) { return false; }
        }
        return call.command == sectorErase || (*covered & ~plan.owned) == 0;
    }

    /// flash_range_program(addr, data, count) for a run of wanted sectors (RP2350 datasheet 5.4.8.11), the data in the
    /// unit's stage at the same sector index.
    struct ProgramCall {
        std::uint32_t offset{};
        std::uint32_t sectors{};
        bool          operator==(ProgramCall const&) const = default;
    };

    inline constexpr std::size_t programCallsMost = unitSectors;

    struct ProgramCalls {
        std::array<ProgramCall, programCallsMost> calls{};
        std::size_t                               size{};
    };

    /// The program calls of `plan`: one a run of wanted sectors, `runMost` sectors at most, the sector `first` (an
    /// index in the unit; none: 16 or more) left out - it has a call of its own, the flashing's last.
    [[nodiscard]] constexpr ProgramCalls programCalls(UnitPlan const& plan,
                                                      unsigned        first,
                                                      unsigned        runMost) {
        ProgramCalls out{};
        Mask const   wanted
          = first < unitSectors ? static_cast<Mask>(plan.wanted & ~(1U << first)) : plan.wanted;
        for(unsigned s = 0; s < unitSectors;) {
            if((wanted & (1U << s)) == 0) {
                ++s;
                continue;
            }
            unsigned n = 0;
            while(s + n < unitSectors && n < runMost && (wanted & (1U << (s + n))) != 0) { ++n; }
            if(out.size < out.calls.size()) {
                out.calls[out.size++]
                  = ProgramCall{.offset = plan.offset + (s * sectorBytes), .sectors = n};
            }
            s += n;
        }
        return out;
    }

    /// The SHA-256 padding block for a message of `bytes` bytes, a multiple of 64 (FIPS 180-4 5.1.1, RP2350
    /// datasheet 12.13.1): 80h, zeros, the bit length as 64 bits most significant byte first - the sixteen
    /// little-endian words the target's RAM holds it in (the accelerator's BSWAP turns each into the message's
    /// big-endian word, Table 1390).
    [[nodiscard]] constexpr std::array<std::uint32_t,
                                       16>
    shaPadding(std::uint64_t bytes) {
        std::array<std::uint32_t, 16> w{};
        w[0]                     = 0x0000'0080U;
        std::uint64_t const bits = bytes * 8U;
        w[14]                    = std::byteswap(static_cast<std::uint32_t>(bits >> 32U));
        w[15]                    = std::byteswap(static_cast<std::uint32_t>(bits));
        return w;
    }

    /// The distance of the sector pairs that prove a part larger than it (design of the flashing: an image whose last
    /// byte lies at `lastOffset` fits a part larger than the largest power of two not above it - a part of that size or
    /// less reads both sectors of a pair the same, its address wrapping). A sector at least.
    [[nodiscard]] constexpr std::uint32_t aliasDistance(std::uint32_t lastOffset) {
        return std::max(std::bit_floor(lastOffset), sectorBytes);
    }

    /// Pairs read for a proof of size, at most: one of them differing proves it.
    inline constexpr unsigned sizeProofPairs = 4;

    /// The first sector of pair `i` (its partner `aliasDistance` above).
    [[nodiscard]] constexpr std::uint32_t pairAt(std::uint32_t distance,
                                                 unsigned      i) {
        std::uint32_t const step = std::max(distance / sizeProofPairs, sectorBytes);
        return (i * step) % distance;
    }

    // ---- a choice about a part without a row (the writer's own; whether a flashing that writes nothing writes its
    // first sector, and whether a failed one lets the target run, are the caller's: they concern both ends of its
    // protocol)

    /// A part without a row is bounded by the size the caller states or the alias pairs prove, sectors past it
    /// refused. false: the whole 16 MiB window, an image larger than the part caught by the SHA-256 pass only.
    inline constexpr bool boundUnknownPart = true;

    /// What bringing one sector's data into the target's RAM costs a flashing (a stage, written over the debug port
    /// while the chip erases): the figure the erase kinds are chosen with.
    inline constexpr Nanoseconds stageTime = std::chrono::microseconds{8100};

    // ---- pinned with the W25Q rows' typical times (W25Q32JV 8.6) and a stage of 8.1 ms a sector

    namespace Pin {
        inline constexpr PartTimes w25q{
          .page   = {std::chrono::microseconds{400},    std::chrono::milliseconds{3}},
          .sector = { std::chrono::milliseconds{45},  std::chrono::milliseconds{400}},
          .half   = {std::chrono::milliseconds{120}, std::chrono::milliseconds{1600}},
          .block  = {std::chrono::milliseconds{150}, std::chrono::milliseconds{2000}}
        };
        inline constexpr Costs costs = costsOf(w25q, stageTime);

        [[nodiscard]] constexpr UnitPlan full(Mask differ) {
            return decided(UnitPlan{.present = allSectors, .differ = differ, .owned = allSectors},
                           costs,
                           false);
        }
    }   // namespace Pin

    static_assert(Pin::full(0x0707).erase[0] == Erase::block,
                  "D8h from 6 of 16 (3 + 3)");
    static_assert(Pin::full(0x0307).erase[0] == Erase::sectors,
                  "not from 5 of 16 (3 + 2)");
    static_assert(Pin::full(0x001F).erase[0] == Erase::half,
                  "52h from 5 of 8");
    static_assert(Pin::full(0x000F).erase[0] == Erase::sectors,
                  "not from 4 of 8");
    static_assert(Pin::full(0x1F1F).erase[0] == Erase::block,
                  "two halves of 5: one D8h");
    static_assert(Pin::full(0x0101).wanted == 0x0101,
                  "sectors: the differing ones alone");
    static_assert(Pin::full(0x0707).wanted == allSectors,
                  "under a D8h every present sector is wanted");
    static_assert(decided(UnitPlan{.present = allSectors,
                                   .differ  = 0x0707,
                                   .owned   = allSectors},
                          costsOf(Pin::w25q,
                                  std::chrono::milliseconds{20}),
                          false)
                      .erase[0]
                    == Erase::sectors,
                  "staging that outlasts the erase counts: a slow stage keeps 3 + 3 on sectors");

}}}}   // namespace Kvasir::Swd::Rp2350::FlashPlan
