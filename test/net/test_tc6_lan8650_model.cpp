// The TC6 driver, its LAN8650 policy included, on the register-level chip model of Lan8650Model.hpp.
//
// test_tc6_lan8650 checks the bring-up sequence against the driver's own constants, test_tc6_datapath the data path
// against a scripted bus. Neither can see a constant that is wrong in the driver. Here the driver runs against a chip
// written from the data sheet, and the case ends with the model's list of violations empty: every address, every
// reserved field, every order the documents ask for.
//
// First the model by itself, each of its rules seen refusing: a rule that never says no checks nothing.
#include "Lan8650Model.hpp"
#include "LinkContract.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650.hpp"

#include <deque>
#include <memory>
#include <utility>

namespace {

using namespace std::chrono_literals;
using Lan8650Model::at;
using Lan8650Model::chip;
using Lan8650Model::Clock;
using Lan8650Model::controlHeader;
using Lan8650Model::exchange;
using Lan8650Model::sealed;
using LinkContract::Bytes;
using LinkContract::check;
namespace Reg     = Lan8650Model::Reg;
namespace Status0 = Lan8650Model::Status0;
namespace Status1 = Lan8650Model::Status1;

void checkEqual(std::uint32_t      got,
                std::uint32_t      want,
                std::string const& what) {
    check(got == want,
          got == want
            ? what
            : what + " (got " + Lan8650Model::hex(got) + ", want " + Lan8650Model::hex(want) + ")");
}

// Everything the documents forbid that happened since the last look.
void checkNoViolation(std::string const& what) {
    auto const said = std::exchange(chip.violations, {});
    check(said.empty(), what + ": no violation of the data sheet");
    for(auto const& line : said) { std::printf("      %s\n", line.c_str()); }
}

// The model says it: exactly one line, about `about`.
void checkRefused(std::string_view about) {
    auto const said = std::exchange(chip.violations, {});
    bool const one  = said.size() == 1 && said.front().contains(about);
    check(one, "refused: " + std::string{about});
    if(one) { return; }
    for(auto const& line : said) { std::printf("      %s\n", line.c_str()); }
}

// ---------------------------------------------------------------------------------------------------------------------
// The model itself
// ---------------------------------------------------------------------------------------------------------------------

void clearResetComplete() { Lan8650Model::write(Reg::oaStatus0, Status0::resetc); }

// A part whose SYNC is set without the configuration, for the cases about transactions only.
void synchronise() {
    clearResetComplete();
    Lan8650Model::write(Reg::oaImask0, 0x0100);
    Lan8650Model::write(Reg::macNcfgr, 0x000A0010);
    Lan8650Model::write(Reg::macNcr, 0x0C);
    Lan8650Model::write(Reg::oaConfig0, 0x9006);
    chip.violations.clear();   // the missing AN1760 configuration, refused in its own case
}

void synchronised() {
    Lan8650Model::powerUp();
    synchronise();
}

constexpr std::uint32_t idleHeader = sealed(1U << 31U);

// One chunk with `header` and a payload of zeros; its footer.
std::uint32_t chunk(std::uint32_t header) {
    std::vector<std::uint32_t> words(17, 0);
    words.front() = header;
    return exchange(words).back();
}

constexpr std::uint32_t dataValid  = 1U << 21U;
constexpr std::uint32_t startValid = 1U << 20U;
constexpr std::uint32_t endValid   = 1U << 14U;

constexpr std::uint32_t dataHeader(std::uint32_t fields) { return sealed((1U << 31U) | fields); }

void modelControlTransactions() {
    std::printf("model: control transactions (TC6 7.4, 7.5)\n");
    Lan8650Model::powerUp();
    checkEqual(Lan8650Model::read(Reg::oaStatus0),
               Status0::resetc,
               "after a reset STATUS0 holds RESETC");
    auto const header = controlHeader(false, Reg::oaPhyId);
    auto const reply  = exchange({header, 0, 0});
    checkEqual(reply[1], header, "a read echoes its header one word behind");
    checkEqual(reply[2], 0x0007C1B3, "  and the register behind it");

    auto const several = exchange({controlHeader(false, Reg::oaId, 2), 0, 0, 0, 0});
    checkEqual(several[2], 0x11, "LEN reads consecutive registers");
    checkEqual(several[4], 0x05E5, "  each in its word");

    // Bad header parity: the constant from the second word on, nothing written, HDRE.
    auto const bad = exchange({controlHeader(true, Reg::oaImask0) ^ 1U, 0, 0});
    checkEqual(bad[1], 0xC0000001, "a header with bad parity is answered 0xC0000001");
    checkEqual(bad[2], 0xC0000001, "  to the end of the transaction");
    checkEqual(chip.peek(Reg::oaImask0), 0x3FBF, "  and writes nothing");
    checkEqual(chip.peek(Reg::oaStatus0), Status0::resetc | Status0::hdre, "  HDRE set");

    // Write-one-to-clear: a zero clears nothing, a one its own bit.
    Lan8650Model::write(Reg::oaStatus0, 0);
    checkEqual(chip.peek(Reg::oaStatus0),
               Status0::resetc | Status0::hdre,
               "writing zeros to STATUS0 clears nothing");
    Lan8650Model::write(Reg::oaStatus0, Status0::hdre);
    checkEqual(chip.peek(Reg::oaStatus0), Status0::resetc, "a one clears its bit, no other");
    clearResetComplete();

    chip.cutNextAt = 6;
    (void)exchange({controlHeader(true, Reg::oaImask0), 0x0100, 0});
    checkEqual(chip.peek(Reg::oaImask0), 0x3FBF, "CS_N high inside a write: nothing written");
    checkEqual(chip.peek(Reg::oaStatus0), Status0::lofe, "  LOFE set (TC6 7.5.2)");
    Lan8650Model::write(Reg::oaStatus0, Status0::lofe);

    // Protected transactions: each data word with its complement behind it.
    Lan8650Model::write(Reg::oaConfig0, 0x0026);
    (void)exchange({controlHeader(true, Reg::macTi), 0x28, ~0x28U, 0});
    checkEqual(chip.peek(Reg::macTi), 0x28, "with PROTE set a word and its complement are written");
    (void)exchange({controlHeader(true, Reg::macTi), 0x29, ~0x28U, 0});
    checkEqual(chip.peek(Reg::macTi), 0x28, "  a word whose complement does not fit is not");
    checkEqual(chip.peek(Reg::oaStatus0), Status0::cpde, "  CPDE set (TC6 7.4.4)");
    auto const guarded = exchange({controlHeader(false, Reg::macTi), 0, 0, 0});
    checkEqual(guarded[3], ~guarded[2], "  a read carries the complement too");
    (void)exchange({controlHeader(true, Reg::macTi), 0x30, 0});
    checkEqual(chip.peek(Reg::macTi), 0x28, "  an unprotected write is not taken");
    checkEqual(chip.peek(Reg::oaStatus0) & Status0::lofe, Status0::lofe, "  and is short: LOFE");
    checkNoViolation("all of it");

    // OA_RESET: at the end of the transaction, everything back.
    Lan8650Model::powerUp();
    clearResetComplete();
    Lan8650Model::ChipSelect::high = false;
    Bytes mosi(12);
    Bytes miso(12);
    Lan8650Model::putWord(mosi, 0, controlHeader(true, Reg::oaReset));
    Lan8650Model::putWord(mosi, 4, 1);
    chip.transaction(mosi, miso);
    check(chip.resets == 1, "SWRESET does nothing while CS_N is low");
    Lan8650Model::ChipSelect::high = true;
    check(chip.resets == 2, "  the reset begins with CS_N high (DS 11.1.4)");
    checkEqual(chip.peek(Reg::oaStatus0), Status0::resetc, "  RESETC set again");
}

void modelDataTransactions() {
    std::printf("model: data transactions (TC6 7.3, 7.5, 7.6)\n");
    Lan8650Model::powerUp();
    std::vector<std::uint32_t> words(17, 0);
    words.front()      = idleHeader;
    auto const early   = exchange(words);
    auto const unready = sealed(
      (1U << 31U) | (31U << 1U));   // EXST for RESETC, SYNC clear, the credits' five bits full
    checkEqual(early[1], unready, "before SYNC the footer comes from the second word on");
    checkEqual(early[16], unready, "  and repeats to the end");

    synchronised();
    checkEqual(chunk(idleHeader),
               sealed((1U << 29U) | (31U << 1U)),
               "with SYNC an idle chunk's footer: SYNC, 31 credits");
    Lan8650Model::write(Reg::oaConfig0, 0x0006);
    check((chip.peek(Reg::oaConfig0) & Lan8650Model::syncBit) != 0,
          "SYNC cannot be written back to zero");

    (void)chunk(dataHeader(dataValid));
    checkEqual(chip.peek(Reg::oaStatus0), Status0::txpe, "data without a frame start: TXPE");
    Lan8650Model::write(Reg::oaStatus0, Status0::txpe);

    (void)chunk(dataHeader(dataValid | startValid));
    checkEqual(static_cast<std::uint32_t>(chip.transmitFree()),
               47,
               "a chunk of a frame takes one of 48 blocks");
    (void)chunk(idleHeader ^ 1U);
    checkEqual(static_cast<std::uint32_t>(chip.transmitFree()),
               48,
               "a bad header drops the frame begun");
    (void)chunk(dataHeader(dataValid | endValid | (9U << 8U)));
    check(chip.sent.empty(), "  whose rest is ignored until the next start");
    checkEqual(chip.peek(Reg::oaStatus0), Status0::hdre, "  HDRE, and no TXPE");
    Lan8650Model::write(Reg::oaStatus0, Status0::hdre);

    // 48 blocks filled in less than the medium empties one: the 49th chunk finds none.
    std::uint32_t last = chunk(dataHeader(dataValid | startValid));
    for(int i = 1; i < 48; ++i) { last = chunk(dataHeader(dataValid)); }
    checkEqual((last >> 1U) & 0x1FU, 0, "48 chunks of one frame use every credit");
    (void)chunk(dataHeader(dataValid));
    checkEqual(chip.peek(Reg::oaStatus0), Status0::txboe, "  one more: TXBOE, the frame dropped");
    checkEqual(static_cast<std::uint32_t>(chip.transmitFree()), 48, "  its blocks free again");
    Lan8650Model::write(Reg::oaStatus0, Status0::txboe);

    Bytes const minimum(60, std::byte{0xAA});
    for(int i = 0; i < 49; ++i) { chip.fromMedium(minimum); }
    check(chip.receiveWaiting() == 48, "48 minimum frames wait for the host");
    checkEqual(chip.peek(Reg::oaStatus0), Status0::rxboe, "  the 49th is dropped: RXBOE");
    Lan8650Model::write(Reg::oaStatus0, Status0::rxboe);
    checkNoViolation("all of it");
}

// Errors the chip meets by itself, and what noise does to one chosen transaction.
void modelInternalErrors() {
    std::printf("model: OA_STATUS1 (DS 11.1.7, 4.6.2)\n");
    constexpr std::uint32_t exst = 1U << 31U;
    synchronised();
    chip.raiseStatus1(Status1::buser);
    check((chunk(idleHeader) & exst) == 0, "masked, as a reset leaves it, BUSER raises no EXST");
    Lan8650Model::write(Reg::oaImask1, 0x3FEE0003);
    auto const first  = chunk(idleHeader);
    auto const second = chunk(idleHeader);
    check((first & exst) != 0 && (second & exst) != 0,
          "  unmasked it does, in every footer while the bit is set");
    checkEqual(Lan8650Model::read(Reg::oaStatus1), Status1::buser, "  and STATUS1 says it");
    Lan8650Model::write(Reg::oaStatus1, Status1::buser);
    check((chunk(idleHeader) & exst) == 0 && chip.status1Reads == 1, "  a one clears it");
    Lan8650Model::write(Reg::oaImask1, 0x1FFE0003);
    checkRefused("changes a reserved bit from its default");

    Bytes const minimum(60, std::byte{0xAA});
    auto const  minimumFrame = dataHeader(dataValid | startValid | endValid | (59U << 8U));
    synchronised();
    chip.raiseStatus1(Status1::txner);
    Lan8650Model::write(Reg::oaStatus1, Status1::txner);
    (void)chunk(minimumFrame);
    Clock::advance(100ms);
    chip.settle();
    check(chip.sent.empty() && chip.transmitFree() == 47,
          "TXNER: no frame leaves and no credit comes back, the bit cleared or not");
    chip.reset();
    synchronise();
    (void)chunk(minimumFrame);
    Clock::advance(100ms);
    chip.settle();
    check(chip.sent.size() == 1, "  after a reset it does");

    for(bool const counts : {true, false}) {
        synchronised();
        chip.haltedReceiveCounts = counts;
        chip.raiseStatus1(Status1::rxner);
        Lan8650Model::write(Reg::oaStatus1, Status1::rxner);
        chip.fromMedium(minimum);
        auto const footer = chunk(idleHeader);
        check((footer & dataValid) == 0 && ((footer >> 24U) & 0x1FU) == (counts ? 1U : 0U),
              counts ? "RXNER: a frame waits and is not given out, its block counted"
                     : "  or not counted");
        for(int i = 0; i < 48; ++i) { chip.fromMedium(minimum); }
        checkEqual(chip.peek(Reg::oaStatus0), Status0::rxboe, "  until the buffer is full: RXBOE");
    }

    synchronised();
    auto const now = chip.transactions;
    chip.upsetAt   = {.transaction = now + 2, .status1 = Status1::fsmster};
    (void)chunk(idleHeader);
    checkEqual(chip.peek(Reg::oaStatus1), 0, "an upset two transactions ahead: not at the first");
    (void)chunk(idleHeader);
    checkEqual(chip.peek(Reg::oaStatus1), Status1::fsmster, "  at the second");
    Lan8650Model::write(Reg::oaStatus1, Status1::fsmster);
    checkEqual(chip.peek(Reg::oaStatus1), 0, "  once");
    chip.defect = Status1::fsmster;
    Lan8650Model::write(Reg::oaStatus1, Status1::fsmster);
    checkEqual(Lan8650Model::read(Reg::oaStatus1), Status1::fsmster, "a defect: back at once");
    chip.reset();
    checkEqual(Lan8650Model::read(Reg::oaStatus1), Status1::fsmster, "  after a reset too");
    synchronised();
    chip.flood = minimum;
    for(int i = 0; i < 3; ++i) { (void)Lan8650Model::read(Reg::oaPhyId); }
    check(chip.receiveWaiting() == 3, "a flood: a frame with each transaction");

    synchronised();
    using Flip    = Lan8650Model::Chip::Flip;
    chip.flipMiso = Flip{.octet = 11, .mask = 1, .onlyReadOf = Reg::oaPhyId, .skip = 1};
    checkEqual(Lan8650Model::read(Reg::oaId),
               0x11,
               "a flip for one register's read: not another's");
    checkEqual(Lan8650Model::read(Reg::oaPhyId), 0x0007C1B3, "  nor the first, which it skips");
    checkEqual(Lan8650Model::read(Reg::oaPhyId), 0x0007C1B2, "  the second");
    checkEqual(Lan8650Model::read(Reg::oaPhyId), 0x0007C1B3, "  and no more");
    checkNoViolation("all of it");
}

// Each rule refusing the transaction it is there for: a list that stays empty over these would check nothing.
void modelRefuses() {
    std::printf("model: what the documents forbid is said\n");
    auto const ready = [] {
        Lan8650Model::powerUp();
        clearResetComplete();
        chip.violations.clear();
    };
    ready();
    (void)Lan8650Model::read(at(1, 0x0290));
    checkRefused("read of MMS1 0x0290, a reserved address");
    Lan8650Model::write(at(4, 0x0083), 0);
    checkRefused("write to MMS4 0x0083 = 0x0000, a reserved address");
    Lan8650Model::write(Reg::oaPhyId, 0);
    checkRefused("a read-only register");
    Lan8650Model::write(Reg::macNcfgr, 0x00020010);
    checkRefused("MAC_NCFGR = 0x20010 changes a reserved bit from its default");
    Lan8650Model::write(Reg::oaImask0, 0x4000);
    checkRefused("sets a read-only bit");
    Lan8650Model::write(Reg::cdctl0, 0x0000);
    checkRefused("CDCTL0 = 0x0000 changes a reserved bit");
    Lan8650Model::write(at(4, 0x00D0), 0x3F30);
    checkRefused("not the 0x3F31 of AN1760");
    Lan8650Model::write(at(4, 0x0084), 0x3123);
    checkRefused("before the part's OTP was read");
    Lan8650Model::write(Reg::oaConfig0, 0x0005);
    checkRefused("BPS does not match");
    Lan8650Model::write(Reg::plcaCtrl0, 0x8000);
    checkRefused("before PLCA_CTRL1 names this node");
    Lan8650Model::write(Reg::plcaCtrl1, 0x0808);
    Lan8650Model::write(Reg::plcaCtrl0, 0x8000);
    checkRefused("PLCA node 8 of 8 has no transmit opportunity");
    Lan8650Model::write(Reg::macNcr, 0x0C);
    // MAC_NCFGR was written above, so only its second write, now with the MAC on, is out of order.
    Lan8650Model::write(Reg::macNcfgr, 0x000A0010);
    checkRefused("with the MAC enabled");

    Lan8650Model::powerUp();
    Lan8650Model::write(Reg::oaImask0, 0x0100);
    checkRefused("with RESETC not cleared");

    ready();
    Lan8650Model::write(Reg::macNcr, 0x0C);
    checkRefused("before MAC_NCFGR");
    // All of AN's constants, two neighbours exchanged, the OTP's five left out.
    for(auto const& [where, value] : Lan8650Model::constantConfiguration) {
        if(where == at(4, 0x00F5)) { continue; }
        Lan8650Model::write(where, value);
        if(where == at(4, 0x00F4)) { Lan8650Model::write(at(4, 0x00F5), 0x1CF8); }
    }
    chip.violations.clear();   // MAC_TI with the MAC enabled, checked above for MAC_NCFGR
    Lan8650Model::write(Reg::oaConfig0, 0x9006);
    auto const said  = std::exchange(chip.violations, {});
    auto const count = [&](std::string_view text) {
        return std::ranges::count_if(said,
                                     [&](std::string const& line) { return line.contains(text); });
    };
    check(said.size() == 6 && count("out of the order") == 1 && count("SYNC set without") == 5,
          "refused: SYNC over an exchanged pair and five registers left out");

    // The computed five from the part's OTP, the first two exchanged.
    ready();
    for(std::uint32_t const index : {4U, 8U}) {
        Lan8650Model::write(Reg::otpIndex, index);
        Lan8650Model::write(Reg::otpRead, 2);
    }
    for(auto const& [where, value] : Lan8650Model::constantConfiguration) {
        Lan8650Model::write(where, value);
    }
    for(std::size_t const i : {1U, 0U, 2U, 3U, 4U}) {
        auto const where = Lan8650Model::trimRegisters.at(i);
        Lan8650Model::write(where, chip.trim(where));
    }
    Lan8650Model::write(Reg::oaConfig0, 0x9006);
    checkRefused("0x008A (AN cfgparam2) out of the order");

    synchronised();
    (void)chunk(dataHeader(dataValid | startValid | (63U << 8U)));
    checkRefused("EBO without EV");
    (void)chunk(dataHeader(1U << 24U));
    checkRefused("sets a reserved bit");
    // The frame begun above ends at octet 3, the next one starts at word 1.
    (void)chunk(dataHeader(dataValid | startValid | endValid | (1U << 16U) | (3U << 8U)));
    checkRefused("one frame's end and the next one's start");
    (void)exchange(
      {controlHeader(false, Reg::oaId), 0, 0, controlHeader(false, Reg::oaPhyId), 0, 0});
    checkRefused("a second control command under one CS_N");
    Lan8650Model::ChipSelect::high = false;
    Bytes const mosi(12, std::byte{0});
    Bytes       miso(12);
    // A word of zeros has even parity: refused as a header, and no violation by itself.
    chip.transaction(mosi, miso);
    chip.transaction(mosi, miso);
    Lan8650Model::ChipSelect::high = true;
    checkRefused("clocked again with CS_N low since the last transaction");
}

// ---------------------------------------------------------------------------------------------------------------------
// The driver
// ---------------------------------------------------------------------------------------------------------------------

struct Config : LinkContract::Config {
    static constexpr auto spiCeiling = Kvasir::Units::hertz(25'000'000);   // DS Table 9-9
};

using Driver = Kvasir::Tc6::Lan8650Raw<Lan8650Model::Clock,
                                       Lan8650Model::Spi,
                                       Lan8650Model::ChipSelect,
                                       Lan8650Model::Reset,
                                       Config>;

constexpr std::string_view dataPathLine = "tc6: chip reported a data-path error";
constexpr std::string_view syncLostLine = "tc6: SYNC lost - the chip reset itself, re-initialising";
constexpr std::string_view echoLine     = "tc6: control echo mismatch";
constexpr std::string_view chipLine     = "tc6: internal chip error (STATUS1";
constexpr std::string_view againLine    = "tc6: internal chip error again";
constexpr std::string_view failedLine   = "tc6: bring-up failed - {}";

struct Rig {
    using Clock = Lan8650Model::Clock;

    std::unique_ptr<Driver> eth;

    explicit Rig(std::array<std::uint8_t,
                            16> const& otp = Lan8650Model::Chip{}.otp) {
        Kvasir::Net::FaultInjectorT<true>::instance().disarm();
        Lan8650Model::powerUp();
        chip.otp = otp;
        chip.beacon(false);
        eth = std::make_unique<Driver>(NetFuzz::testKey());
    }

    Driver& driver() { return *eth; }

    void pass() {
        eth->poll();
        Clock::current += 200us;
        chip.settle();
    }

    void start() {}

    static void inject(Bytes const& frame) { chip.fromMedium(frame); }

    static std::vector<Bytes> sent() { return std::exchange(chip.sent, {}); }

    // Frames of the test's own, found again among what the stack says by itself.
    bool stage(std::uint8_t marker,
               std::size_t  size) {
        auto packet = eth->stack.host.pool->allocate(size);
        if(!packet) { return false; }
        std::ranges::copy(frameOf(marker, size), packet.data().begin());
        return eth->stagePacket(std::move(packet));
    }

    static Bytes frameOf(std::uint8_t marker,
                         std::size_t  size) {
        Bytes frame(size);
        for(std::size_t i = 0; i < size; ++i) {
            frame[i] = static_cast<std::byte>((i * 7) + marker);
        }
        frame[12]
          = std::byte{0x88};   // an EtherType nothing here speaks: local experimental, IEEE 802
        frame[13] = std::byte{0xB5};
        return frame;
    }

    static std::size_t countOf(std::vector<Bytes> const& frames,
                               Bytes const&              wanted) {
        return static_cast<std::size_t>(std::ranges::count(frames, wanted));
    }
};

bool up(Rig& rig) { return LinkContract::bringUp(rig); }

// One of the driver's counters by its report name; -1 when there is no such row.
[[nodiscard]] long counter(Rig&             rig,
                           std::string_view name) {
    auto const health = rig.driver().health();
    for(auto const& field : decltype(health)::fields()) {
        if(field.name == name) { return static_cast<long>(health.*field.value); }
    }
    return -1;
}

void link(Rig&         rig,
          std::uint8_t node,
          std::uint8_t count) {
    auto options = rig.driver().linkOptions();
    options.plca = {.enable            = true,
                    .nodeIdentifier    = node,
                    .nodeCount         = count,
                    .maximumBurstCount = 2,
                    .burstTimer        = 0x81};
    rig.driver().configureLink(options);
}

// One datagram from the medium reaches the application, one frame of `size` the medium.
void checkTraffic(Rig&               rig,
                  std::uint8_t       marker,
                  std::string const& what) {
    auto socket = rig.driver().openUdp(LinkContract::ourUdpPort);
    check(static_cast<bool>(socket) && LinkContract::burstArrivesOnce(rig, socket, marker, 2),
          what + ": it receives");
    (void)Rig::sent();
    check(rig.stage(marker, 200), "  it stages");
    LinkContract::runFor(rig, 20ms);
    check(Rig::countOf(Rig::sent(), Rig::frameOf(marker, 200)) == 1,
          "  and sends, once, octet for octet");
}

// ---------------------------------------------------------------------------------------------------------------------
// Every wrong word a bring-up could send
// ---------------------------------------------------------------------------------------------------------------------

struct Expected {
    std::uint32_t    where;
    std::uint32_t    value;
    std::string_view what;
};

// What a configured chip holds that the model's own rules leave to the host: choices the documents allow, so a wrong
// one is no violation. Numbers from the data sheet's fields, for the address 02:00:00:00:00:01.
constexpr std::array configured{
  Expected{  Reg::oaConfig0,     0x9006,                       "CONFIG0: SYNC, ZARFE, blocks of 64"},
  Expected{  Reg::oaStatus0,          0,                 "STATUS0: RESETC cleared, nothing pending"},
  // Every error of STATUS0 raises EXST; masked is only the time stamp nobody asks for (TTSCAA).
  Expected{   Reg::oaImask0,     0x2100,                             "IMASK0: every error unmasked"},
  // Of STATUS1 the four that ask for a reset: BUSER 20, FSMSTER 17, TXNER 1, RXNER 0 (DS 11.1.7, 11.1.10).
  Expected{   Reg::oaImask1, 0x3FEC0000,  "IMASK1: BUSER, FSMSTER, TXNER, RXNER unmasked, no other"},
  Expected{     Reg::macNcr,       0x0C,                     "MAC_NCR: transmitter and receiver on"},
  Expected{   Reg::macNcfgr, 0x000A0010,     "MAC_NCFGR: CAF, RFCS, reserved bit 19 at its default"},
  Expected{    Reg::macSab1, 0x01000000, "SAB1: the address's last four octets, the backoff's seed"},
  Expected{Reg::macSab1 + 1,          0,                                           "SAT1: as reset"},
  Expected{    Reg::macSab2, 0x00000002,       "SAB2: the address's first four octets (DS 6.5.1.2)"},
  Expected{    Reg::macSat2, 0x00000100,                                   "SAT2: and its last two"},
};

constexpr std::array withoutPlca{
  Expected{   Reg::cdctl0, 0x8083, "CDCTL0: collision detection on (DS 8.5)"},
  Expected{Reg::plcaCtrl0,      0,                         "PLCA_CTRL0: off"},
  Expected{Reg::plcaCtrl1, 0x08FF,                    "PLCA_CTRL1: as reset"},
  Expected{Reg::plcaBurst, 0x0080,                    "PLCA_BURST: as reset"},
};

constexpr std::array asNodeThreeOfFive{
  Expected{   Reg::cdctl0, 0x0083, "CDCTL0: collision detection off (AN Table 3)"},
  Expected{Reg::plcaCtrl0, 0x8000,                               "PLCA_CTRL0: EN"},
  Expected{Reg::plcaCtrl1, 0x0503,           "PLCA_CTRL1: five nodes, this one 3"},
  Expected{Reg::plcaBurst, 0x0281,      "PLCA_BURST: two more frames, timer 0x81"},
};

[[nodiscard]] bool holds(std::span<Expected const> wanted) {
    return std::ranges::all_of(wanted,
                               [](Expected const& e) { return chip.peek(e.where) == e.value; });
}

// What a bring-up sends, changed: transaction `at` of it sent with these bits of its address and value turned over,
// not sent at all, or sent behind the one after it.
struct Change {
    std::size_t   transaction{~std::size_t{0}};
    std::uint32_t address{};   // of the 20-bit MMS and offset
    std::uint32_t value{};
    bool          omitted{};
    bool          swapped{};
};

struct Sent {
    Kvasir::Tc6::Lan8650::ControlOperation operation{};
};

struct Run {
    bool              passed{};
    std::vector<Sent> sent{};
};

// The driver's bring-up state machine on the chip, each of its transactions with a CS_N of its own. Passed when the
// driver would have gone on with a chip nobody complained about: it finished, the model has no violation and the
// chip holds what it should.
Run bringUpWith(Kvasir::Tc6::Lan8650::Options const& options,
                std::span<Expected const>            plca,
                Change const&                        change,
                bool                                 goodPart = true) {
    Run run;
    Lan8650Model::powerUp();
    if(!goodPart) { chip.otp[5] = 0; }
    clearResetComplete();
    Kvasir::Tc6::Lan8650::BringUp bringUp{options};
    std::optional<Sent>           held;
    auto const perform = [](Sent const& sent, std::uint32_t address, std::uint32_t value) {
        auto const where
          = at(static_cast<unsigned>(sent.operation.address.map), sent.operation.address.offset)
          ^ address;
        return exchange(
                 {controlHeader(sent.operation.write, where), sent.operation.value ^ value, 0})
          .back();
    };
    for(std::size_t n = 0; n < 200; ++n) {
        auto const operation = bringUp.next();
        if(!operation) { break; }
        Sent const sent{*operation};
        run.sent.push_back(sent);
        bool const changed = n == change.transaction;
        if(changed && (change.omitted || change.swapped)) {
            if(change.swapped) { held = sent; }
            bringUp.complete(0);
            continue;
        }
        auto const reply = perform(sent, changed ? change.address : 0, changed ? change.value : 0);
        if(held) {
            (void)perform(*held, 0, 0);
            held.reset();
        }
        bringUp.complete(reply);
        if(!chip.violations.empty()) { break; }
    }
    bool const quiet = std::exchange(chip.violations, {}).empty();
    run.passed
      = quiet && bringUp.finished() && holds(configured) && holds(plca) && chip.addressActive(2);
    return run;
}

// The changes that change nothing, each with its reason. One the test notices all the same is a stale entry and fails.
struct Harmless {
    std::uint32_t                where;
    bool                         write;
    std::optional<std::uint32_t> word;     // of the driver's, where a register is written twice
    Change                       change;   // `address` and `value` as masks: any one bit of them
    std::string_view             why;
};

constexpr std::uint32_t firstConfig0 = 0x0006;
constexpr std::uint32_t lastConfig0  = 0x9006;

constexpr std::string_view unordered = "no document orders it against the next one";
// Two places where the driver keeps the order of Microchip's own driver, which runs on the part, and not the
// documents'. No frame is given to the chip before SYNC and the MAC's enable are both written.
constexpr std::string_view vendorOrderEnable
  = "DS 6.5.1.4 enables the MAC before SYNC, Microchip's driver after it";
constexpr std::string_view vendorOrderCollision
  = "AN Table 3 writes CDCTL0 behind the PLCA registers, Microchip's driver before";

constexpr std::array harmless{
  Harmless{
           Reg::oaConfig0,
           true, firstConfig0,
           {.address = 1U << 3U, .value = 0x7FC0, .omitted = true, .swapped = true},
           "a reset leaves blocks of 64 octets (DS 11.1.5) and the last CONFIG0 writes every field; "
    "address bit 3 is IMASK0, written later"},
  Harmless{Reg::oaImask0,
           true, {},
           {.value = 1U << 13U, .swapped = true},
           "bit 13 is read-only and reads as one"},
  Harmless{Reg::oaImask1, true, {}, {.swapped = true}, unordered},
  Harmless{at(4, 0x00AD),
           false, {},
           {.address = 1U << 1U},
           "all that is kept of the three are bits 7:6, zero in each"},
  Harmless{at(4, 0x00AE), false, {}, {.address = 1U << 0U}, "the same"},
  Harmless{at(4, 0x00AF), false, {}, {.address = 3U}, "the same"},
  Harmless{Reg::otpData,
           false, {},
           {.address = 1U << 5U},
           "0x00F9 (AN Table 1) has bit 6 set too, all the part's own check asks for; that it is "
           "the wrong register is "
           "what the other reading says of a part that failed it"},
  Harmless{Reg::cdctl0,
           true, 0x8083,
           {.omitted = true},
           "without PLCA it is the reset value (DS 11.5)"},
  Harmless{Reg::cdctl0, true, {}, {.swapped = true}, vendorOrderCollision},
  Harmless{at(4, 0x00BB), true, {}, {.swapped = true}, unordered},
  Harmless{Reg::macSat2, true, {}, {.swapped = true}, unordered},
  Harmless{Reg::macSab1, true, {}, {.swapped = true}, unordered},
  Harmless{Reg::macNcfgr, true, {}, {.swapped = true}, unordered},
  Harmless{at(4, 0x00AF), true, {}, {.swapped = true}, unordered},
  Harmless{Reg::plcaCtrl1, true, {}, {.swapped = true}, unordered},
  Harmless{Reg::plcaBurst, true, {}, {.swapped = true}, unordered},
  Harmless{Reg::oaConfig0, true, lastConfig0, {.swapped = true}, vendorOrderEnable},
  Harmless{Reg::macNcr, true, {}, {.swapped = true}, unordered},
};

[[nodiscard]] bool covers(Harmless const&                               entry,
                          Kvasir::Tc6::Lan8650::ControlOperation const& operation,
                          Change const&                                 change) {
    return at(static_cast<unsigned>(operation.address.map), operation.address.offset) == entry.where
        && operation.write == entry.write && entry.word.value_or(operation.value) == operation.value
        && (change.address & ~entry.change.address) == 0
        && (change.value & ~entry.change.value) == 0 && (!change.omitted || entry.change.omitted)
        && (!change.swapped || entry.change.swapped);
}

// Each transaction of the bring-up, and each way to get its word wrong by a bit - every constant the driver holds for
// this chip is one of them. All are noticed but the harmless ones.
void everyWrongWordIsNoticed() {
    std::printf("driver: every bit of every word of the bring-up\n");
    auto options = Kvasir::Tc6::Lan8650Device<LinkContract::Config>::options();
    std::array<bool, harmless.size()> used{};
    for(bool const plca : {false, true}) {
        std::string const mode                 = plca ? "as node 3 of 5" : "without PLCA";
        options.plca                           = {.enable            = plca,
                                                  .nodeIdentifier    = 3,
                                                  .nodeCount         = 5,
                                                  .maximumBurstCount = 2,
                                                  .burstTimer        = 0x81};
        std::span<Expected const> const wanted = plca ? std::span<Expected const>{asNodeThreeOfFive}
                                                      : std::span<Expected const>{withoutPlca};
        auto const [passed, sent]              = bringUpWith(options, wanted, {});
        check(passed, mode + ": the bring-up as it is passes");
        std::size_t              changes = 0;
        std::vector<std::string> missed;
        auto const               judge = [&](Change const& change, std::string const& how) {
            ++changes;
            if(!bringUpWith(options, wanted, change).passed) { return; }
            // A part that failed its own check must still be refused.
            if(bringUpWith(options, wanted, change, false).passed) { return; }
            auto const& operation = sent.at(change.transaction).operation;
            bool        known     = false;
            for(std::size_t i = 0; i < harmless.size(); ++i) {
                if(!covers(harmless[i], operation, change)) { continue; }
                used[i] = true;
                known   = true;
            }
            if(known) { return; }
            missed.push_back((operation.write ? "write " : "read ")
                             + std::to_string(static_cast<unsigned>(operation.address.map)) + ":"
                             + Lan8650Model::hex(operation.address.offset) + " " + how);
        };
        for(std::size_t n = 0; n < sent.size(); ++n) {
            for(unsigned bit = 0; bit < 20; ++bit) {
                judge({.transaction = n, .address = 1U << bit},
                      "address bit " + std::to_string(bit));
            }
            if(!sent[n].operation.write) { continue; }
            for(unsigned bit = 0; bit < 32; ++bit) {
                judge({.transaction = n, .value = 1U << bit}, "value bit " + std::to_string(bit));
            }
            judge({.transaction = n, .omitted = true}, "left out");
            if(n + 1 < sent.size()) {
                judge({.transaction = n, .swapped = true}, "behind the next");
            }
        }
        for(auto const& line : missed) { std::printf("      not noticed: %s\n", line.c_str()); }
        std::printf("      %zu transactions, %zu changes\n", sent.size(), changes);
        check(missed.empty(), mode + ": every change noticed, but the harmless ones");
    }
    for(std::size_t i = 0; i < harmless.size(); ++i) {
        if(!used[i]) {
            std::printf("      stale: %s (%s)\n",
                        Lan8650Model::hex(harmless[i].where).c_str(),
                        std::string{harmless[i].why}.c_str());
        }
    }
    check(std::ranges::all_of(used, std::identity{}),
          "each harmless change listed was made and changed nothing");
}

void bringUpFollowsTheDataSheet() {
    std::printf("driver: bring-up without PLCA\n");
    Rig rig;
    check(up(rig), "the driver brings the model up");
    checkNoViolation("bring-up");
    check(chip.resets == 3, "reset by the pin and by OA_RESET, once each");
    checkEqual(static_cast<std::uint32_t>(rig.driver().chipRevision()), 2, "DEVID's revision");

    for(auto const& [where, value, what] : configured) {
        checkEqual(chip.peek(where), value, std::string{what});
    }
    for(auto const& [where, value, what] : withoutPlca) {
        checkEqual(chip.peek(where), value, std::string{what});
    }
    check(chip.addressActive(2), "Specific Address 2 takes part: bottom written, then top");
    checkTraffic(rig, 1, "up");
    LinkContract::runFor(rig, 3s);
    checkNoViolation("three seconds with their link polls");
    check(rig.driver().healthy(), "and the driver counts nothing");
}

// The offsets' whole range (AN: -5 to 15), the bits above them set as noise.
void bringUpTrimsEveryPart() {
    std::printf("driver: the trim values of other parts (AN1760)\n");
    for(auto const& [one, two] :
        {
          std::pair<std::uint8_t, std::uint8_t>{0xFB, 0x10},
          {0x0F, 0xEF},
          {0x00, 0x20}
    })
    {
        auto otp = Lan8650Model::Chip{}.otp;
        otp[4]   = one;
        otp[8]   = two;
        Rig rig{otp};
        check(up(rig), "OTP " + Lan8650Model::hex(one) + ", " + Lan8650Model::hex(two) + ": up");
        for(auto const where : Lan8650Model::trimRegisters) {
            checkEqual(chip.peek(where),
                       chip.trim(where),
                       "  " + Lan8650Model::hex(where & 0xFFFFU));
        }
        checkNoViolation("  bring-up");
    }
}

void plcaIsConfigured() {
    std::printf("driver: PLCA (DS 7.2, 8.5, AN1760)\n");
    Rig rig;
    check(up(rig), "up without PLCA");
    link(rig, 0, 5);
    check(up(rig), "up again as coordinator of five");
    checkEqual(chip.peek(Reg::plcaCtrl1), 0x0500, "PLCA_CTRL1: five nodes, this one 0");
    checkEqual(chip.peek(Reg::plcaBurst), 0x0281, "PLCA_BURST: two more frames, timer 0x81");
    checkEqual(chip.peek(Reg::plcaCtrl0), 0x8000, "PLCA_CTRL0: EN");
    LinkContract::runFor(rig, 1100ms);
    check(rig.driver().linkUp(), "a coordinator is active by itself");
    checkEqual(chip.peek(Reg::cdctl0), 0x0083, "  and detects no collisions");
    checkTraffic(rig, 5, "coordinator");

    link(rig, 3, 5);
    check(up(rig), "up again as follower 3");
    checkEqual(chip.peek(Reg::plcaCtrl1) & 0xFFU, 3, "PLCA_CTRL1: node 3");
    LinkContract::runFor(rig, 1100ms);
    check(!rig.driver().linkUp(), "no coordinator: no link");
    checkEqual(chip.peek(Reg::cdctl0), 0x8083, "  CSMA/CD, so collision detection is on (DS 8.5)");
    checkTraffic(rig, 7, "follower without a beacon");
    chip.beacon(true);
    LinkContract::runFor(rig, 1100ms);
    check(rig.driver().linkUp(), "a beacon: link");
    checkEqual(chip.peek(Reg::cdctl0), 0x0083, "  PLCA active, collision detection off");
    auto const quiet = chip.written.size();
    LinkContract::runFor(rig, 5s);
    check(chip.written.size() == quiet, "  nothing is written while it stays so");
    chip.beacon(false);
    LinkContract::runFor(rig, 1100ms);
    check(!rig.driver().linkUp(), "the beacon gone: no link");
    checkEqual(chip.peek(Reg::cdctl0), 0x8083, "  collision detection on again");
    checkNoViolation("all of it");

    // The one write of a change, its value corrupted: the echo of the data says so, and the next poll writes it again.
    chip.flipMosi = Lan8650Model::Chip::Flip{.octet = 6, .mask = 0x80, .onlyWriteTo = Reg::cdctl0};
    chip.beacon(true);
    LinkContract::runFor(rig, 2100ms);
    check(rig.driver().linkUp() && !chip.flipMosi, "a beacon, and the write it causes corrupted");
    checkEqual(chip.peek(Reg::cdctl0), 0x0083, "  written again, as it should be");
    check(rig.driver().health().controlEchoErrors == 1, "  counted in control_echo");
    (void)UcLogShim::taken(echoLine);
}

void framesOfEverySizePass() {
    std::printf("driver: frames across chunks, both ways\n");
    Rig rig;
    check(up(rig), "up");
    std::vector<Bytes> wanted;
    std::vector<Bytes> out;
    std::uint8_t       marker = 10;
    for(std::size_t const size : {60U, 63U, 64U, 65U, 127U, 128U, 129U, 1513U, 1514U}) {
        check(rig.stage(marker, size), std::to_string(size) + " octets staged");
        wanted.push_back(Rig::frameOf(marker++, size));
        LinkContract::runFor(rig, 3ms);
        std::ranges::move(Rig::sent(), std::back_inserter(out));
    }
    std::size_t whole = 0;
    for(auto const& frame : wanted) { whole += Rig::countOf(out, frame); }
    check(whole == wanted.size(), "each on the medium once, octet for octet");

    auto socket = rig.driver().openUdp(LinkContract::ourUdpPort);
    check(static_cast<bool>(socket), "a socket");
    // Frames of 60 octets and more, their ends all over the last chunk.
    std::size_t arrived = 0;
    for(std::size_t const size : {18U, 21U, 22U, 23U, 85U, 86U, 87U, 1470U, 1472U}) {
        auto const payload = LinkContract::payloadOf(marker++, size);
        Rig::inject(LinkContract::datagramToUs(rig.driver().host.mac, payload));
        LinkContract::runFor(rig, 3ms);
        auto const datagram = socket.receive();
        if(datagram && std::ranges::equal(datagram->pkt.data(), payload)) { ++arrived; }
    }
    check(arrived == 9,
          "nine datagrams arrive, each octet for octet (" + std::to_string(arrived) + ")");
    check(chip.peek(Reg::oaStatus0) == 0 && rig.driver().healthy(), "no error on either side");
    checkNoViolation("all of it");
}

// More than the chip's 48 blocks staged at once: the driver sends what the credits allow and no chunk more.
void creditsAreKept() {
    std::printf("driver: transmit credits\n");
    Rig rig;
    check(up(rig), "up");
    std::size_t staged = 0;
    std::size_t out    = 0;
    for(int pass = 0; staged < 200 && pass < 10'000; ++pass) {
        // Of every size, so that the credits run out at every place of an exchange.
        if(rig.stage(static_cast<std::uint8_t>(staged), 60 + ((staged * 317) % 1455))) { ++staged; }
        rig.pass();
        out += Rig::sent().size();
    }
    LinkContract::runFor(rig, 100ms);
    out += Rig::sent().size();
    check(staged == 200 && out >= staged,
          "two hundred frames in a row leave (" + std::to_string(out) + ")");
    check(rig.driver().health().dataPathErrors == 0, "no overflow, no protocol error");
    check(rig.driver().health().transmitStalls == 0, "no stall");
    checkNoViolation("all of it");
}

// credit_polls: every exchange made with a frame staged and no credit, and no other.
void waitingForCreditIsCounted() {
    std::printf("driver: polls for transmit credit\n");
    Rig rig;
    check(up(rig), "up");
    LinkContract::runFor(rig, 20ms);
    // The announcement of our address is staged before the chip has told of any credit.
    check(counter(rig, "credit_polls") == 1, "the first frame waits for the first footer");
    LinkContract::runFor(rig, 20ms);
    check(counter(rig, "credit_polls") == 1, "an idle chip is polled, none of it for credit");
    chip.haltTransmit();
    LinkContract::runFor(rig, 1ms);   // a footer that grants nothing
    check(counter(rig, "credit_polls") == 1, "  nor while nothing is staged");
    check(rig.stage(1, 200), "a frame staged, no credit");
    auto const exchanges = chip.dataTransactions;
    LinkContract::runFor(rig, 20ms);
    auto const made = chip.dataTransactions - exchanges;
    check(made > 0 && counter(rig, "credit_polls") == 1 + made,
          "each exchange counted, once (" + std::to_string(made) + ")");
    checkNoViolation("all of it");
}

// Each error bit of STATUS0: read once behind EXST, cleared by what was read, and EXST gone with it.
void everyStatusBitIsCleared() {
    std::printf("driver: STATUS0 (DS 11.1.6)\n");
    Rig rig;
    check(up(rig), "up");

    struct Case {
        std::uint32_t    bit;
        std::string_view name;
        bool             dataPath;
    };

    for(auto const& [bit, name, dataPath] :
        {
          Case{  Status0::cpde,   "CPDE", false},
          Case{Status0::txfcse, "TXFCSE", false},
          Case{  Status0::hdre,   "HDRE", false},
          Case{  Status0::lofe,   "LOFE",  true},
          Case{ Status0::rxboe,  "RXBOE",  true},
          Case{ Status0::txbue,  "TXBUE",  true},
          Case{ Status0::txboe,  "TXBOE",  true},
          Case{  Status0::txpe,   "TXPE",  true}
    })
    {
        auto const errors = rig.driver().health().dataPathErrors;
        auto const reads  = chip.statusReads;
        chip.raise(bit);
        LinkContract::runFor(rig, 5ms);
        std::string const what{name};
        checkEqual(chip.peek(Reg::oaStatus0), 0, what + " cleared");
        check(chip.statusReads == reads + 1, "  by one read of STATUS0");
        check(rig.driver().health().dataPathErrors == errors + (dataPath ? 1 : 0),
              dataPath ? "  counted in data_path, once" : "  not a data-path error");
    }
    (void)UcLogShim::taken(dataPathLine);
    // Two at once, and an event between the read and the write-back: only what was read is cleared.
    chip.raise(Status0::rxboe | Status0::txboe);
    LinkContract::runFor(rig, 5ms);
    checkEqual(chip.peek(Reg::oaStatus0), 0, "two at once cleared");
    check(rig.driver().ready() && chip.resets == 3, "and none of it was a reason to start over");
    checkNoViolation("all of it");
}

// The receive buffer overflows for real: what fits arrives, the rest is counted, and it goes on.
void receiveOverflow() {
    std::printf("driver: a receive buffer that overflows\n");
    Rig rig;
    check(up(rig), "up");
    auto socket = rig.driver().openUdp(LinkContract::ourUdpPort);
    for(std::uint8_t i = 0; i < 4; ++i) {
        Rig::inject(
          LinkContract::datagramToUs(rig.driver().host.mac, LinkContract::payloadOf(i, 1472)));
    }
    LinkContract::runFor(rig, 20ms);
    std::size_t arrived = 0;
    while(socket.receive()) { ++arrived; }
    check(arrived == 2, "of four full frames in one burst the buffer holds two");
    check(rig.driver().health().dataPathErrors == 1, "the overflow counted");
    checkEqual(chip.peek(Reg::oaStatus0), 0, "RXBOE cleared");
    check(LinkContract::burstArrivesOnce(rig, socket, 30, 3), "the frames after it arrive");
    checkNoViolation("all of it");
    (void)UcLogShim::taken(dataPathLine);
}

// A bit of a data header turned over on the bus: TC6 7.5.1. The chip answers 0xC0000001 - its SYNC bit clear, which
// is not the chip's - drops the frame coming in and ends the one going out. One frame may be lost; nothing else.
void aCorruptDataHeader() {
    std::printf("driver: a data header corrupted on the bus (TC6 7.5.1)\n");
    Rig rig;
    check(up(rig), "up");
    auto const resets = chip.resets;
    auto       socket = rig.driver().openUdp(LinkContract::ourUdpPort);

    chip.flipMosi = Lan8650Model::Chip::Flip{.octet = 1, .mask = 0x20};   // an idle chunk's
    LinkContract::runFor(rig, 5ms);
    check(rig.driver().health().headerBad == 1, "counted once");
    check(chip.resets == resets && rig.driver().ready(),
          "the chip was not reset and the driver starts nothing over");
    check(rig.driver().health().syncLosses == 0, "  SYNC was not lost");
    checkEqual(chip.peek(Reg::oaStatus0), 0, "  HDRE cleared");

    // The first chunk of a frame of 24, and the second exchange's: the frame begun is sent again, whole.
    for(std::size_t const octet : {std::size_t{1}, (5 * Lan8650Model::Chip::chunkBytes) + 1}) {
        auto const marker = static_cast<std::uint8_t>(octet);
        check(rig.stage(marker, 1514), "a full frame staged");
        chip.flipMosi = Lan8650Model::Chip::Flip{.octet = octet, .mask = 0x04};
        LinkContract::runFor(rig, 10ms);
        check(Rig::countOf(Rig::sent(), Rig::frameOf(marker, 1514)) == 1,
              "chunk " + std::to_string(octet / Lan8650Model::Chip::chunkBytes)
                + "'s header corrupted: it still leaves, once");
    }

    // While the second of two frames comes in: the first is complete and counts, the second is ended and nothing of it
    // reaches the socket, the ones after it arrive.
    Rig::inject(
      LinkContract::datagramToUs(rig.driver().host.mac, LinkContract::payloadOf(1, 1472)));
    rig.pass();   // the idle chunk that finds it, and the batches behind it
    Rig::inject(
      LinkContract::datagramToUs(rig.driver().host.mac, LinkContract::payloadOf(2, 1472)));
    check(rig.stage(99, 60), "a frame staged beside the ones coming in");
    chip.flipMosi
      = Lan8650Model::Chip::Flip{.octet = (3 * Lan8650Model::Chip::chunkBytes) + 2, .mask = 0x01};
    LinkContract::runFor(rig, 10ms);
    std::vector<Bytes> arrived;
    while(auto datagram = socket.receive()) {
        auto const data = datagram->pkt.data();
        arrived.emplace_back(data.begin(), data.end());
    }
    check(arrived == std::vector<Bytes>{LinkContract::payloadOf(1, 1472)},
          "the frame before it arrived whole, nothing of the ended one ("
            + std::to_string(arrived.size()) + ")");
    check(LinkContract::burstArrivesOnce(rig, socket, 40, 3),
          "reception goes on after a frame it ended");
    check(chip.resets == resets, "no reset in all of it");
    check(rig.driver().health().headerBad == 4, "four corrupt headers, four counted");
    check(rig.driver().health().dataPathErrors == 0, "  no protocol error behind them");
    checkNoViolation("all of it");
}

// The transactions of one bring-up that nothing disturbs. Counted, not passes: many of those only wait for the reset.
[[nodiscard]] std::size_t transactionsOfABringUp(Rig& rig) {
    rig.driver().configureLink(rig.driver().linkOptions());
    auto const before = chip.transactions;
    for(std::size_t i = 0; i < 1000 && !rig.driver().ready(); ++i) { rig.pass(); }
    return chip.transactions - before;
}

// The bring-up from its start, its transaction `victim` corrupted by `flip`; back when the driver is ready again, or
// after three seconds. True if the driver was not ready before that transaction, which then was the bring-up's.
[[nodiscard]] bool restartWith(Rig&                     rig,
                               std::size_t              victim,
                               Lan8650Model::Chip::Flip flip) {
    rig.driver().configureLink(rig.driver().linkOptions());
    auto const target = chip.transactions + victim;
    for(std::size_t i = 0; i < 1000 && chip.transactions < target && !rig.driver().ready(); ++i) {
        rig.pass();
    }
    bool const inTime = chip.transactions == target && !rig.driver().ready();
    chip.flipMosi     = flip;
    LinkContract::runUntil(rig, [&] { return !chip.flipMosi && rig.driver().ready(); }, 3s);
    bool const hit = !chip.flipMosi;
    chip.flipMosi.reset();
    return inTime && hit;
}

// The five computed registers as this part's OTP wants them.
[[nodiscard]] bool trimmedRight() {
    return std::ranges::all_of(Lan8650Model::trimRegisters, [](std::uint32_t where) {
        return chip.peek(where) == chip.trim(where);
    });
}

// Every register of a bring-up without PLCA, as the documents and this part's OTP want it.
[[nodiscard]] bool configuredRight() {
    return holds(configured) && holds(withoutPlca) && chip.addressActive(2)
        && std::ranges::all_of(
             Lan8650Model::constantConfiguration,
             [](auto const& entry) { return chip.peek(entry.where) == entry.value; })
        && trimmedRight();
}

void aCorruptControlTransaction() {
    std::printf("driver: control transactions corrupted on the bus\n");
    Rig rig;
    check(up(rig), "up");
    auto const resets = chip.resets;
    // STATUS0's read behind EXST: the header corrupt (the chip answers the constant), then the echo (the reply is not
    // the read's). Either way nothing is cleared on its word, and the next read is believed.
    for(bool const reply : {false, true}) {
        auto const echoes = rig.driver().health().controlEchoErrors;
        chip.raise(Status0::rxboe);
        check(LinkContract::runUntil(
                rig,
                [&] { return rig.driver().extendedStatusPending_; },
                100ms),
              "EXST seen");
        if(reply) {
            chip.flipMiso = Lan8650Model::Chip::Flip{.octet = 6, .mask = 0x10};
        } else {
            chip.flipMosi = Lan8650Model::Chip::Flip{.octet = 2, .mask = 0x10};
        }
        LinkContract::runFor(rig, 5ms);
        check(rig.driver().health().controlEchoErrors == echoes + 1,
              reply ? "a corrupt echo is counted"
                    : "a corrupt header's answer is no echo: counted");
        checkEqual(chip.peek(Reg::oaStatus0), 0, "  and the status cleared by a second read");
    }
    check(chip.resets == resets, "no reset");
    checkNoViolation("all of it");
    (void)UcLogShim::taken(echoLine);
    (void)UcLogShim::taken(dataPathLine);

    // Through the bring-up: each of its transactions in turn, its header corrupted; it still ends configured right.
    std::size_t const transactions = transactionsOfABringUp(rig);
    std::size_t       good         = 0;
    for(std::size_t victim = 0; victim < transactions; ++victim) {
        bool const corrupted = restartWith(rig, victim, {.octet = 1, .mask = 0x02});
        LinkContract::runFor(rig, 1ms);   // HDRE is read and cleared
        if(corrupted && rig.driver().ready() && chip.violations.empty() && configuredRight()) {
            ++good;
        } else {
            std::printf("      transaction %zu\n", victim);
        }
    }
    check(good == transactions,
          "a corrupt header anywhere in the bring-up: configured all the same ("
            + std::to_string(good) + " of " + std::to_string(transactions) + ")");
    checkNoViolation("all of it");
    (void)UcLogShim::taken(echoLine);
}

// The other word of a control write. The chip takes a corrupt value (no PROTE: DS 5.3.2) and says it only in the
// echo of the data; its header's echo is good. One bit in each octet of each value of the bring-up, 0x20 of the last
// one: in CONFIG0 that is PROTE, and a chip that has it takes none of the driver's plain writes any more, so that the
// bring-up starts over at its deadline.
void aCorruptValueWord() {
    std::printf("driver: the value of a control write corrupted on the bus (DS 5.3.2)\n");
    Rig rig;
    check(up(rig), "up");
    std::size_t const inOne        = transactionsOfABringUp(rig);
    std::size_t       transactions = 0;
    std::size_t       good         = 0;
    for(auto const flip :
        {
          Lan8650Model::Chip::Flip{.octet = 4, .mask = 0x80},
          Lan8650Model::Chip::Flip{.octet = 5, .mask = 0x01},
          Lan8650Model::Chip::Flip{.octet = 6, .mask = 0x40},
          Lan8650Model::Chip::Flip{.octet = 7, .mask = 0x20}
    })
    {
        for(std::size_t victim = 0; victim < inOne; ++victim) {
            bool const corrupted = restartWith(rig, victim, flip);
            LinkContract::runFor(rig, 1ms);
            ++transactions;
            // The model said what it thought of the corrupt word; what counts is what the chip holds now.
            chip.violations.clear();
            if(corrupted && rig.driver().ready() && configuredRight()) {
                ++good;
            } else {
                std::printf("      octet %zu, transaction %zu: %s\n",
                            flip.octet,
                            victim,
                            rig.driver().ready() ? "configured wrong" : "not ready");
            }
        }
    }
    check(good == transactions,
          "a corrupt value anywhere in the bring-up: configured all the same ("
            + std::to_string(good) + " of " + std::to_string(transactions) + ")");
    checkTraffic(rig, 90, "after it");
    (void)UcLogShim::taken(echoLine);
    (void)UcLogShim::taken("tc6: bring-up failed - {}");
}

// CS_N high inside a transaction (TC6 7.5.2).
void lossOfFraming() {
    std::printf("driver: loss of framing (TC6 7.5.2)\n");
    Rig rig;
    check(up(rig), "up");
    auto const resets = chip.resets;
    check(rig.stage(1, 1514) && rig.stage(2, 300), "two frames staged");
    chip.cutNextAt = (3 * Lan8650Model::Chip::chunkBytes) + 10;
    LinkContract::runFor(rig, 20ms);
    auto const out = Rig::sent();
    check(Rig::countOf(out, Rig::frameOf(1, 1514)) == 0, "the frame cut is lost");
    check(Rig::countOf(out, Rig::frameOf(2, 300)) == 1, "the one behind it leaves whole");
    checkEqual(chip.peek(Reg::oaStatus0), 0, "LOFE cleared");
    check(rig.driver().health().dataPathErrors == 1, "  and counted");
    check(chip.resets == resets, "no reset");
    checkTraffic(rig, 50, "after it");
    checkNoViolation("all of it");
    (void)UcLogShim::taken(dataPathLine);
}

// The chip resets by itself, frames going both ways (TC6 7.6: SYNC clear, RESETC set).
void aResetUnderTraffic() {
    std::printf("driver: the chip resets under traffic (TC6 7.6)\n");
    Rig rig;
    check(up(rig), "up");
    link(rig, 2, 4);
    chip.beacon(true);
    check(up(rig), "up as node 2");
    for(int round = 0; round < 5; ++round) {
        auto const losses = rig.driver().health().syncLosses;
        auto const wanted = static_cast<std::uint8_t>(60 + round);
        check(rig.stage(wanted, 1514), "a frame under way");
        Rig::inject(
          LinkContract::datagramToUs(rig.driver().host.mac, LinkContract::payloadOf(1, 1472)));
        for(int i = 0; i < round; ++i) { rig.pass(); }
        chip.reset();
        chip.sent.clear();
        LinkContract::runFor(rig, 1ms);
        check(rig.driver().health().syncLosses == losses + 1 && !rig.driver().ready(),
              "SYNC gone is seen, once ("
                + std::to_string(rig.driver().health().syncLosses - losses) + ")");
        check(LinkContract::runUntil(
                rig,
                [&] { return rig.driver().ready(); },
                100ms),
              "  and the chip configured again within 100 ms");
        checkEqual(chip.peek(Reg::plcaCtrl1), 0x0402, "  as the node it was");
        checkEqual(chip.peek(Reg::oaStatus0), 0, "  RESETC cleared");
        LinkContract::knowThePeer(rig);
        checkTraffic(rig, static_cast<std::uint8_t>(80 + (3 * round)), "  after it");
        checkNoViolation("  the round");
        (void)UcLogShim::taken(syncLostLine);
    }
    check(chip.unsynchronisedData == 5,
          "one data transaction each met the chip without SYNC ("
            + std::to_string(chip.unsynchronisedData) + ")");
}

// ER s4: transmission halts after excessive collisions, TXAIE says so, and only a new initialisation ends it.
void aTransmitHaltIsEnded() {
    std::printf("driver: erratum s4, transmission halts\n");
    Rig rig;
    check(up(rig), "up");
    chip.excessiveCollision();
    LinkContract::runFor(rig, 1100ms);
    check(rig.driver().health().excessiveCollisions == 1, "STATS10.XCOL read with the link poll");
    (void)UcLogShim::taken("tc6: {} frame(s) dropped after 16 collisions");
    auto const resets = chip.resets;
    chip.haltTransmit();
    LinkContract::runFor(rig, 1ms);   // a footer that grants nothing
    check(rig.stage(1, 200), "a frame staged");
    check(LinkContract::runUntil(
            rig,
            [&] { return chip.resets > resets; },
            1s),
          "the chip is reset within a second");
    check(rig.driver().health().transmitAborts == 1, "  for STATS8.TXAIE");
    (void)UcLogShim::taken("tc6: MAC aborted a transmission internally");
    check(LinkContract::runUntil(rig, [&] { return rig.driver().ready(); }, 100ms), "  up again");
    LinkContract::knowThePeer(rig);
    checkTraffic(rig, 20, "after it");
    checkNoViolation("all of it");
}

// ---------------------------------------------------------------------------------------------------------------------
// The errors of STATUS1 that ask for a reset (DS 11.1.7)
// ---------------------------------------------------------------------------------------------------------------------

struct ChipError {
    std::uint32_t    bit;
    std::string_view name;
};

constexpr std::array chipErrors{
  ChipError{  Status1::buser,   "BUSER"},
  ChipError{Status1::fsmster, "FSMSTER"},
  ChipError{  Status1::txner,   "TXNER"},
  ChipError{  Status1::rxner,   "RXNER"}
};

// Longer than the driver leaves between two resets for a chip error.
constexpr auto pastTheRestartInterval = 1100ms;

// A reset for a chip error is over: the chip up, configured right, nothing pending.
[[nodiscard]] bool healed(Rig& rig) {
    return rig.driver().ready() && chip.resets > 3 && configuredRight()
        && chip.peek(Reg::oaStatus1) == 0;
}

void aChipErrorIsAnsweredWithAReset() {
    std::printf("driver: BUSER, FSMSTER, TXNER, RXNER on an idle chip\n");
    Rig  rig;
    bool rowThere = up(rig) && counter(rig, "chip_errors") == 0;
    check(rowThere, "up, and a counter for them that is zero");
    long errors = 0;
    for(auto const& [bit, name] : chipErrors) {
        LinkContract::runFor(rig, pastTheRestartInterval);
        std::string const what{name};
        auto const        resets = chip.resets;
        chip.raiseStatus1(bit);
        LinkContract::runFor(rig, 1ms);
        check(!rig.driver().ready(), what + ": seen within a millisecond, the driver starts over");
        check(LinkContract::runUntil(
                rig,
                [&] { return healed(rig); },
                100ms),
              "  configured again within 100 ms, STATUS1 clear");
        check(chip.resets == resets + 2, "  one restart: a pulse on the pin, one OA_RESET");
        check(counter(rig, "chip_errors") == ++errors, "  counted, once");
        check(UcLogShim::taken(chipLine) == 1, "  and said, once");
        LinkContract::knowThePeer(rig);
        checkTraffic(rig, static_cast<std::uint8_t>(10 * errors), "  after it");
    }
    check(counter(rig, "sync_losses") == 0 && counter(rig, "data_path") == 0
            && counter(rig, "bringup_failures") == 0,
          "none of it counted as anything else");
    check(!rig.driver().healthy(), "a driver that met one is not healthy()");
    checkNoViolation("all of it");
}

// Every other bit of STATUS1 stays what it was: masked, never a reason for anything - alone, and beside an event of
// STATUS0, behind which STATUS1 is read.
void theRestOfStatus1IsLeftAlone() {
    std::printf("driver: the bits of STATUS1 that ask for nothing\n");
    Rig rig;
    check(up(rig), "up");
    auto const resets = chip.resets;
    for(auto const& [bit, name] :
        {
          ChipError{     Status1::sev,     "SEV"},
          ChipError{  Status1::ttscmc,  "TTSCMC"},
          ChipError{  Status1::ttscmb,  "TTSCMB"},
          ChipError{  Status1::ttscma,  "TTSCMA"},
          ChipError{ Status1::ttscofc, "TTSCOFC"},
          ChipError{ Status1::ttscofb, "TTSCOFB"},
          ChipError{ Status1::ttscofa, "TTSCOFA"},
          ChipError{    Status1::uv18,    "UV18"},
          ChipError{Status1::eccError,     "ECC"}
    })
    {
        std::string const what{name};
        auto const        reads = chip.statusReads + chip.status1Reads;
        chip.raiseStatus1(bit);
        LinkContract::runFor(rig, 20ms);
        check(chip.statusReads + chip.status1Reads == reads, what + ": nobody asks");
        chip.raise(Status0::rxboe);
        LinkContract::runFor(rig, 20ms);
        check(chip.statusReads + chip.status1Reads == reads + 2 && rig.driver().ready()
                && chip.peek(Reg::oaStatus0) == 0,
              "  with RXBOE beside it: each status read once, RXBOE cleared");
    }
    check(chip.resets == resets && counter(rig, "chip_errors") == 0, "no reset, nothing counted");
    checkTraffic(rig, 1, "with all of them set");
    checkNoViolation("all of it");
    (void)UcLogShim::taken(dataPathLine);
}

// The error at each transaction of a bring-up, and of the bring-up that answers another error. One behind the reset
// shows in the first footer after SYNC; the second of two waits for the interval between restarts.
void aChipErrorAtEveryStep() {
    std::printf("driver: a chip error at every transaction of a bring-up\n");
    Rig rig;
    check(up(rig), "up");
    std::size_t const inOne        = transactionsOfABringUp(rig);
    std::size_t       good         = 0;
    std::size_t       answered     = 0;
    std::size_t       cases        = 0;
    long              mostRestarts = 0;
    for(auto const& [bit, name] : chipErrors) {
        for(std::size_t step = 1; step <= inOne; ++step) {
            LinkContract::runFor(rig, pastTheRestartInterval);
            auto const errors = counter(rig, "chip_errors");
            rig.driver().configureLink(rig.driver().linkOptions());
            chip.upsetAt = {.transaction = chip.transactions + step, .status1 = bit};
            bool const over
              = LinkContract::runUntil(rig, [&] { return !chip.upsetAt && healed(rig); }, 100ms);
            LinkContract::runFor(rig, 5ms);   // an error the first footers have yet to say
            bool const stays = LinkContract::runUntil(rig, [&] { return healed(rig); }, 100ms);
            auto const met   = counter(rig, "chip_errors") - errors;
            ++cases;
            mostRestarts = std::max(mostRestarts, met);
            if(met == 1) { ++answered; }
            if(over && stays && chip.violations.empty()) {
                ++good;
            } else {
                std::printf("      %s at transaction %zu\n", std::string{name}.c_str(), step);
                chip.violations.clear();
            }
        }
    }
    check(good == cases,
          "in a bring-up: up within 200 ms, configured right (" + std::to_string(good) + " of "
            + std::to_string(cases) + ")");
    // Before OA_RESET's own reset takes it along the error is nobody's business.
    check(mostRestarts == 1 && answered > cases * 9 / 10,
          "  one more restart, counted, for each error the bring-up did not reset itself ("
            + std::to_string(answered) + ")");

    good = 0;
    for(std::size_t step = 1; step <= inOne; ++step) {
        LinkContract::runFor(rig, pastTheRestartInterval);
        chip.raiseStatus1(Status1::rxner);
        LinkContract::runUntil(rig, [&] { return !rig.driver().ready(); }, 5ms);
        chip.upsetAt = {.transaction = chip.transactions + step, .status1 = Status1::txner};
        LinkContract::runFor(rig, 50ms);
        bool const over = LinkContract::runUntil(rig, [&] { return healed(rig); }, 1200ms);
        if(over && !chip.upsetAt && chip.violations.empty()) {
            ++good;
        } else {
            std::printf("      transaction %zu\n", step);
            chip.violations.clear();
        }
    }
    check(good == inOne,
          "in the restart for another: up and clean within 1.3 s (" + std::to_string(good) + " of "
            + std::to_string(inOne) + ")");
    checkTraffic(rig, 1, "after it");
    (void)UcLogShim::taken(chipLine);
    (void)UcLogShim::taken(againLine);
}

// The receive side halted on a medium so busy that a frame arrives before every transaction: once its buffer is full
// STATUS0 has an overflow to report at every look, and STATUS1 is what matters.
void aHaltedReceiverUnderAFlood() {
    std::printf("driver: RXNER under a flood\n");
    for(bool const counts : {true, false}) {
        Rig rig;
        check(up(rig), "up");
        chip.haltedReceiveCounts = counts;
        chip.raiseStatus1(Status1::rxner);
        chip.flood
          = LinkContract::datagramToUs(rig.driver().host.mac, LinkContract::payloadOf(1, 1472));
        check(LinkContract::runUntil(
                rig,
                [&] { return !rig.driver().ready(); },
                10ms),
              counts ? "found within 10 ms, the footers counting what waits"
                     : "found within 10 ms, the footers silent about it");
        chip.flood.reset();
        check(LinkContract::runUntil(rig, [&] { return healed(rig); }, 100ms), "  up again");
        LinkContract::knowThePeer(rig);
        checkTraffic(rig, 1, "  after it");
        check(counter(rig, "chip_errors") == 1, "  counted once");
        checkNoViolation("  all of it");
        (void)UcLogShim::taken(chipLine);
        (void)UcLogShim::taken(dataPathLine);
    }
}

// A chip whose error is back with every transaction, whatever is done: a bounded number of resets, a bounded number
// of transactions, no end to the trying - and no longer than it lasts.
void anErrorThatReturnsAtOnce() {
    std::printf("driver: a chip error that returns at once\n");
    Rig rig;
    check(up(rig), "up");
    chip.haltedReceiveCounts = false;
    auto const inOne         = transactionsOfABringUp(rig);
    LinkContract::runFor(rig, 100ms);
    auto before = chip.transactions;
    LinkContract::runFor(rig, 10500ms);
    auto const quiet = chip.transactions - before;
    for(auto const& [bit, name] : chipErrors) {
        LinkContract::runFor(rig, pastTheRestartInterval);
        std::string const what{name};
        auto const        resets = chip.resets;
        auto const        errors = counter(rig, "chip_errors");
        before                   = chip.transactions;
        chip.defect              = bit;
        std::size_t     passes   = 0;
        std::size_t     ready    = 0;
        Clock::duration longest{0};
        auto const      end = Clock::now() + 10500ms;
        while(Clock::now() < end) {
            auto const begins = Clock::now();
            rig.driver().poll();
            longest = std::max(longest, Clock::now() - begins);
            Clock::current += 200us;
            chip.settle();
            ++passes;
            if(rig.driver().ready()) { ++ready; }
        }
        auto const restarts = (chip.resets - resets) / 2;
        check(restarts >= 10 && restarts <= 11,
              what + ": a restart a second for ten and a half seconds (" + std::to_string(restarts)
                + ")");
        check(counter(rig, "chip_errors") - errors == restarts, "  each counted");
        auto const lines = UcLogShim::taken(chipLine) + UcLogShim::taken(againLine);
        check(lines <= 2 * 11 && lines >= 10, "  two lines a second at most");
        auto const cost = chip.transactions - before;
        check(cost <= quiet + (11 * (inOne + 20)),
              "  on the bus no more than an idle chip and the bring-ups (" + std::to_string(cost)
                + ", idle " + std::to_string(quiet) + ")");
        check(ready >= passes * 95 / 100,
              "  the chip in use between them (" + std::to_string(ready * 100 / passes) + " %)");
        check(longest < 1ms, "  no pass of the loop longer than a millisecond");
        checkEqual(chip.peek(Reg::oaImask1),
                   0x3FFE0003,
                   "  its STATUS1 masked until the next one, as a reset leaves IMASK1");
        // What STATUS0 has to say is heard all the same.
        auto const overflows = counter(rig, "data_path");
        chip.raise(Status0::rxboe);
        LinkContract::runFor(rig, 5ms);
        check(chip.peek(Reg::oaStatus0) == 0 && counter(rig, "data_path") == overflows + 1,
              "  STATUS0 is still read and cleared");
        if(bit == Status1::buser || bit == Status1::fsmster) {
            LinkContract::knowThePeer(rig);
            checkTraffic(rig, 1, "  frames still pass");
        }
        chip.defect = 0;
        check(LinkContract::runUntil(
                rig,
                [&] { return healed(rig); },
                1200ms),
              "  the defect gone: clean within 1.2 s");
        auto const after = chip.resets;
        LinkContract::runFor(rig, 5s);
        check(chip.resets == after && rig.driver().ready(), "  and no reset any more");
        LinkContract::knowThePeer(rig);
        checkTraffic(rig, 100, "  after it");
        checkNoViolation("  all of it");
        (void)UcLogShim::taken(chipLine);
        (void)UcLogShim::taken(againLine);
        (void)UcLogShim::taken(dataPathLine);
    }
    // A halted receiver that goes on saying what it holds has the driver ask for it until the restart is due: a loop
    // as busy as one that receives at line rate, each pass held to Timing::chunkBudget.
    {
        LinkContract::runFor(rig, pastTheRestartInterval);
        chip.haltedReceiveCounts = true;
        chip.defect              = Status1::rxner;
        auto const      resets   = chip.resets;
        Clock::duration longest{0};
        auto const      end = Clock::now() + 5s;
        while(Clock::now() < end) {
            Rig::inject(
              LinkContract::datagramToUs(rig.driver().host.mac, LinkContract::payloadOf(1, 1472)));
            auto const begins = Clock::now();
            rig.driver().poll();
            longest = std::max(longest, Clock::now() - begins);
            Clock::current += 200us;
        }
        auto const restarts = (chip.resets - resets) / 2;
        check(restarts >= 4 && restarts <= 6,
              "RXNER at once and always, frames waiting: a restart a second ("
                + std::to_string(restarts) + ")");
        check(
          longest < 3ms,
          "  no pass of the loop longer than 3 ms ("
            + std::to_string(std::chrono::duration_cast<std::chrono::microseconds>(longest).count())
            + " us)");
        chip.defect = 0;
        check(LinkContract::runUntil(
                rig,
                [&] { return healed(rig); },
                1200ms),
              "  the defect gone: clean within 1.2 s");
        LinkContract::knowThePeer(rig);
        checkTraffic(rig, 1, "  after it");
        (void)UcLogShim::taken(chipLine);
        (void)UcLogShim::taken(againLine);
        (void)UcLogShim::taken(dataPathLine);
    }
    // Slower than the interval each is answered at once; faster, when the interval is over.
    for(auto const& [every, atOnce] :
        {
          std::pair{1500ms,  true},
          std::pair{ 300ms, false}
    })
    {
        LinkContract::runFor(rig, 2s);
        auto const errors = counter(rig, "chip_errors");
        for(int i = 0; i < 10; ++i) {
            chip.raiseStatus1(Status1::buser);
            LinkContract::runFor(rig, every);
        }
        auto const met = counter(rig, "chip_errors") - errors;
        check(atOnce ? met == 10 : met >= 3 && met <= 4,
              "ten errors, one every " + std::to_string(every.count())
                + " ms: " + std::to_string(met) + " restarts");
    }
    (void)UcLogShim::taken(chipLine);
    (void)UcLogShim::taken(againLine);
}

// The words that carry it, corrupted: the value of a read has no protection (DS 5.3 with PROTE off), an echo and the
// value of a write are checked. One bit must neither reset a chip that is well nor hide an error.
void theWordsOfAChipErrorCorrupted() {
    std::printf("driver: STATUS1 and IMASK1 corrupted on the bus\n");
    using Flip = Lan8650Model::Chip::Flip;
    Rig rig;
    check(up(rig), "up");
    auto const resets = chip.resets;
    // A reply: a word of nothing, the header's echo, the value: octets 8 to 11, high octet first.
    for(auto const& [octet, mask] :
        {
          std::pair<std::size_t, std::uint8_t>{ 9, 0x10},
          std::pair<std::size_t, std::uint8_t>{ 9, 0x02},
          std::pair<std::size_t, std::uint8_t>{11, 0x02},
          std::pair<std::size_t, std::uint8_t>{11, 0x01}
    })
    {
        auto const reads = chip.status1Reads;
        chip.flipMiso    = Flip{.octet = octet, .mask = mask, .onlyReadOf = Reg::oaStatus1};
        chip.raise(Status0::rxboe);
        LinkContract::runFor(rig, 20ms);
        check(!chip.flipMiso && chip.resets == resets && rig.driver().ready(),
              "an error the chip does not have, in octet " + std::to_string(octet) + ": no reset");
        check(chip.status1Reads == reads + 3, "  asked again, and once more from the start");
    }
    check(counter(rig, "chip_errors") == 0, "  none counted");

    // Hidden by the noise, in the first look at it and in the one that confirms it; then the echo of either.
    long errors = 0;
    long echoes = counter(rig, "control_echo");
    for(auto const& [octet, mask, skip, echo, what] :
        {
          std::tuple{std::size_t{9},
                     std::uint8_t{0x10},
                     std::size_t{0},
                     false,  "the first look hides it"},
          std::tuple{std::size_t{9},
                     std::uint8_t{0x10},
                     std::size_t{1},
                     false, "the second look hides it"},
          std::tuple{std::size_t{6},
                     std::uint8_t{0x10},
                     std::size_t{0},
                     true,   "the first echo corrupt" },
          std::tuple{std::size_t{6},
                     std::uint8_t{0x10},
                     std::size_t{1},
                     true,  "the second echo corrupt" }
    })
    {
        LinkContract::runFor(rig, pastTheRestartInterval);
        chip.flipMiso
          = Flip{.octet = octet, .mask = mask, .onlyReadOf = Reg::oaStatus1, .skip = skip};
        chip.raiseStatus1(Status1::buser);
        LinkContract::runFor(rig, 1ms);
        check(!chip.flipMiso && !rig.driver().ready(), std::string{what} + ": found all the same");
        LinkContract::runUntil(rig, [&] { return healed(rig); }, 100ms);
        check(healed(rig) && counter(rig, "chip_errors") == ++errors, "  one restart");
        echoes += echo ? 1 : 0;
        check(counter(rig, "control_echo") == echoes,
              echo ? "  counted in control_echo" : "  no echo error");
    }
    (void)UcLogShim::taken(chipLine);
    (void)UcLogShim::taken(echoLine);

    LinkContract::runFor(rig, pastTheRestartInterval);
    auto const idle = chip.transactions;
    LinkContract::runFor(rig, 100ms);
    auto const quiet = chip.transactions - idle;

    // The write that masks an error come back too soon: written again until the chip has it. Its header, its value -
    // the chip then holds a wrong mask - and the echo of a write the chip did take.
    for(auto const& [mosi, flip, what] :
        {
          std::tuple{ true,
                     Flip{.octet = 2, .mask = 0x10, .onlyWriteTo = Reg::oaImask1, .skip = 0},
                     "the mask's header"    },
          std::tuple{ true,
                     Flip{.octet = 5, .mask = 0x10, .onlyWriteTo = Reg::oaImask1, .skip = 0},
                     "the mask's value"     },
          std::tuple{false,
                     Flip{.octet = 9, .mask = 0x10, .onlyWriteTo = Reg::oaImask1, .skip = 0},
                     "the echo of its value"}
    })
    {
        LinkContract::runFor(rig, pastTheRestartInterval);
        chip.raiseStatus1(Status1::buser);
        LinkContract::runFor(rig, 1ms);
        LinkContract::runUntil(rig, [&] { return healed(rig); }, 100ms);
        (mosi ? chip.flipMosi : chip.flipMiso) = flip;
        chip.raiseStatus1(Status1::buser);
        LinkContract::runFor(rig, 20ms);
        check(!chip.flipMosi && !chip.flipMiso, std::string{what} + " corrupt");
        checkEqual(chip.peek(Reg::oaImask1), 0x3FFE0003, "  masked by a second write");
        check(counter(rig, "control_echo") == ++echoes, "  counted in control_echo");
        auto const before = chip.transactions;
        LinkContract::runFor(rig, 100ms);
        check(chip.transactions - before <= quiet + 5, "  and the bus as quiet as an idle chip's");
        LinkContract::runUntil(rig, [&] { return healed(rig); }, 1s);
        errors += 2;
        check(healed(rig) && counter(rig, "chip_errors") == errors, "  the restart when it is due");
    }
    chip.violations.clear();   // the model on the corrupt value of the mask
    checkTraffic(rig, 1, "after it");
    checkNoViolation("  and that");
    (void)UcLogShim::taken(chipLine);
    (void)UcLogShim::taken(againLine);
    (void)UcLogShim::taken(echoLine);
    (void)UcLogShim::taken(dataPathLine);
}

// ---------------------------------------------------------------------------------------------------------------------
// A connection through all of it
// ---------------------------------------------------------------------------------------------------------------------

using Kvasir::Net::operator""_mac;
using Kvasir::Net::operator""_ip;
using Kvasir::Net::operator""_gateway;
using Kvasir::Net::operator""_subnet_mask;

struct PeerConfig {
    using Traits = Kvasir::Net::ResolvedTraits<LinkContract::Sizing>;

    static constexpr Kvasir::Net::MacAddress mac = "02:00:00:00:00:02"_mac;

    static constexpr std::string_view hostname = "peer";

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.60"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

// The host at the other end of the segment, a stack of its own: what the chip sends reaches it, and its frames reach
// the chip one after the other at 10 Mbit/s.
class Peer {
public:
    using Stack = Kvasir::Net::NetStack<Clock, PeerConfig>;

    Stack stack{NetFuzz::testKey()};

    Peer() {
        stack.host.packetSink
          = Kvasir::Net::PacketSink<PeerConfig::Traits>::bind<&Peer::sink>(*this);
        stack.host.ip            = PeerConfig::ipConfig.ownIp;
        stack.host.gateway       = PeerConfig::ipConfig.gateway;
        stack.host.subnet        = PeerConfig::ipConfig.subnetMask;
        stack.host.mac           = PeerConfig::mac;
        stack.host.v6LinkLocal   = Kvasir::Net::linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
    }

    Peer(Peer const&)            = delete;
    Peer& operator=(Peer const&) = delete;

    ~Peer() = default;

    void pass() {
        for(auto& frame : Rig::sent()) { stack.onFrame(std::span<std::byte>{frame}, Clock::now()); }
        stack.serviceFast(Clock::now());
        stack.serviceSlow(Clock::now());
        while(!out_.empty() && out_.front().at <= Clock::now()) {
            chip.fromMedium(out_.front().bytes);
            out_.pop_front();
        }
    }

private:
    struct Leaving {
        Clock::time_point at{};
        Bytes             bytes{};
    };

    std::deque<Leaving> out_{};

    bool sink(Kvasir::Net::Packet<PeerConfig::Traits>&& frame) {
        auto const data = frame.data();
        auto const from = out_.empty() ? Clock::now() : std::max(Clock::now(), out_.back().at);
        out_.push_back({
          .at    = from + std::chrono::microseconds{((data.size() + 24) * 8) / 10},
          .bytes = Bytes{data.begin(), data.end()}
        });
        return true;
    }
};

// One direction of a connection: octets that say where in the stream they belong.
struct Flow {
    static constexpr std::size_t total = 120'000;

    std::size_t       written{0};
    std::size_t       read{0};
    bool              right{true};
    Clock::time_point progress{};

    static std::byte octetAt(std::size_t position) {
        return static_cast<std::byte>((position * 31U) ^ (position >> 8U));
    }

    void feed(auto& stream) {
        std::array<std::byte, 512> block{};
        auto const                 count = std::min(block.size(), total - written);
        for(std::size_t i = 0; i < count; ++i) { block.at(i) = octetAt(written + i); }
        written += stream.send(std::span<std::byte const>{block}.first(count));
    }

    void drain(auto& stream) {
        std::array<std::byte, 512> block{};
        for(auto const octet : stream.receive(std::span<std::byte>{block})) {
            right    = right && octet == octetAt(read);
            progress = Clock::now();
            ++read;
        }
    }
};

struct Outcome {
    bool                      whole{};
    std::chrono::milliseconds longestPause{};
};

// A connection full both ways, `disturb` called once a quarter, half and three quarters of the way.
template<typename Disturb>
Outcome streamThrough(Disturb disturb) {
    Rig  rig;
    Peer peer;
    if(!up(rig) || !peer.stack.tcpListen(7)) { return {}; }
    auto client = rig.driver().connectTcp(LinkContract::peerAddress(), 7);
    auto server = peer.stack.accept(7);
    Flow there;
    Flow back;
    there.progress = back.progress = Clock::now();
    std::size_t               done = 0;
    std::chrono::microseconds longest{0};
    auto const                end = Clock::now() + 60s;
    while(Clock::now() < end && (there.read < Flow::total || back.read < Flow::total)) {
        rig.pass();
        peer.pass();
        if(!server) { server = peer.stack.accept(7); }
        there.feed(client);
        back.drain(client);
        if(server) {
            back.feed(server);
            there.drain(server);
        }
        for(auto const* flow : {&there, &back}) {
            if(flow->read < Flow::total) {
                longest = std::max(longest, Clock::now() - flow->progress);
            }
        }
        if(done < 3 && there.read + back.read > (Flow::total / 2) * (done + 1)) {
            disturb();
            ++done;
        }
    }
    chip.defect = 0;
    return {.whole        = done == 3 && there.right && back.right && there.read == Flow::total
                         && back.read == Flow::total && !client.closed(),
            .longestPause = std::chrono::duration_cast<std::chrono::milliseconds>(longest)};
}

// Whatever ends in a restart of the chip, a connection comes through it as it does through a reset of the chip's own:
// whole, in order, after a pause its retransmission timer ends.
void aConnectionComesThrough() {
    std::printf("driver: a connection, full both ways, over a restart of the chip\n");
    auto const undisturbed = streamThrough([] {});
    check(undisturbed.whole && undisturbed.longestPause < 100ms,
          "nothing happens: whole, no pause (" + std::to_string(undisturbed.longestPause.count())
            + " ms)");
    auto const itself = streamThrough([] { chip.reset(); });
    check(itself.whole,
          "the chip resets itself three times: whole, paused for "
            + std::to_string(itself.longestPause.count()) + " ms");
    (void)UcLogShim::taken(syncLostLine);
    for(auto const& [bit, name] : chipErrors) {
        std::string const what{name};
        auto const        once = streamThrough([bit] { chip.raiseStatus1(bit); });
        check(once.whole && once.longestPause <= itself.longestPause + 1300ms,
              what + " three times: whole, paused for " + std::to_string(once.longestPause.count())
                + " ms");
        (void)UcLogShim::taken(
          dataPathLine);   // RXNER: what comes in until the reset finds no room
        (void)UcLogShim::taken(chipLine);
        (void)UcLogShim::taken(againLine);
    }
    for(auto const bit : {Status1::buser, Status1::fsmster}) {
        auto const held = streamThrough([bit] { chip.defect = bit; });
        check(held.whole,
              std::string{bit == Status1::buser ? "BUSER" : "FSMSTER"}
                + " from the first quarter on, back after every reset: whole, paused for "
                + std::to_string(held.longestPause.count()) + " ms");
        (void)UcLogShim::taken(chipLine);
        (void)UcLogShim::taken(againLine);
    }
    checkNoViolation("all of it");
}

// ---------------------------------------------------------------------------------------------------------------------
// The factory's trims, read over a bus without protection
// ---------------------------------------------------------------------------------------------------------------------

// Every bit of every reply the five trim values are computed from, turned over once - in the first reading and in the
// second. A bit the values use must start the bring-up over, one they do not use must not; the chip ends trimmed right
// either way.
void everyTrimReadCorrupted() {
    std::printf("driver: each read of OTP and trim registers, each bit of it corrupted\n");

    struct Read {
        std::uint32_t where;
        std::size_t   skip;   // of its reads in a bring-up, those before it
        std::uint32_t used;   // the bits that reach a trim value or the part's own check
    };

    // AN1760's indirect_read() of index 4 and 8, five bits each, behind the check at index 5; then the low eight bits
    // of the five registers, as much of them as Microchip's driver keeps.
    std::vector<Read> reads;
    for(std::size_t const round : {0U, 1U}) {
        reads.push_back({Reg::otpData, (round * 3) + 0, 0x40});
        reads.push_back({Reg::otpData, (round * 3) + 1, 0x1F});
        reads.push_back({Reg::otpData, (round * 3) + 2, 0x1F});
        for(auto const& [index, used] :
            {
              std::pair<std::size_t, std::uint32_t>{0, 0x0F},
              std::pair<std::size_t, std::uint32_t>{1, 0xFF},
              std::pair<std::size_t, std::uint32_t>{2, 0xC0},
              std::pair<std::size_t, std::uint32_t>{3, 0xC0},
              std::pair<std::size_t, std::uint32_t>{4, 0xC0}
        })
        {
            reads.push_back({Lan8650Model::trimRegisters.at(index), round, used});
        }
    }
    Rig rig;
    check(up(rig), "up");
    std::size_t made        = 0;
    std::size_t struck      = 0;
    std::size_t trimmed     = 0;
    std::size_t asExpected  = 0;
    std::size_t mustRestart = 0;
    for(auto const& [where, skip, used] : reads) {
        for(unsigned bit = 0; bit < 32; ++bit) {
            auto const before = counter(rig, "bringup_failures");
            rig.driver().configureLink(rig.driver().linkOptions());
            chip.flipMiso
              = Lan8650Model::Chip::Flip{.octet      = 11 - (bit / 8),
                                         .mask       = static_cast<std::uint8_t>(1U << (bit % 8)),
                                         .onlyReadOf = where,
                                         .skip       = skip};
            bool const isUp = LinkContract::runUntil(rig, [&] { return rig.driver().ready(); }, 2s);
            ++made;
            if(!chip.flipMiso) { ++struck; }
            chip.flipMiso.reset();
            bool const inUse    = ((used >> bit) & 1U) != 0;
            auto const failures = counter(rig, "bringup_failures") - before;
            if(inUse) { ++mustRestart; }
            if(failures == (inUse ? 1 : 0)) { ++asExpected; }
            if(isUp && trimmedRight()) {
                ++trimmed;
            } else {
                std::printf("      %s, reading %zu, bit %u: %s\n",
                            Lan8650Model::hex(where & 0xFFFFU).c_str(),
                            skip,
                            bit,
                            isUp ? "trimmed wrong" : "not up");
            }
        }
    }
    check(struck == made,
          "every one is read twice in a bring-up (" + std::to_string(struck) + " of "
            + std::to_string(made) + " met)");
    check(trimmed == made,
          "trimmed right after every one (" + std::to_string(trimmed) + " of "
            + std::to_string(made) + ")");
    check(asExpected == made && mustRestart == 58,
          "the bring-up starts over for each of the 58 bits that are used, and for no other ("
            + std::to_string(asExpected) + ")");
    checkNoViolation("all of it");
    check(UcLogShim::taken(failedLine) >= 1, "each said");

    // Noise that does not end: never up on a value read only once.
    for(auto const& [where, period] :
        {
          std::pair<std::uint32_t, std::size_t>{                  Reg::otpData, 4},
          std::pair<std::uint32_t, std::size_t>{Lan8650Model::trimRegisters[1], 1}
    })
    {
        auto const before = counter(rig, "bringup_failures");
        rig.driver().configureLink(rig.driver().linkOptions());
        bool       everReady = false;
        auto const end       = Clock::now() + 2500ms;
        while(Clock::now() < end) {
            if(!chip.flipMiso && !rig.driver().ready() && chip.written.empty()) {
                chip.flipMiso = Lan8650Model::Chip::Flip{.octet      = 11,
                                                         .mask       = 0x04,
                                                         .onlyReadOf = where,
                                                         .skip       = period};
            }
            rig.pass();
            everReady = everReady || rig.driver().ready();
        }
        chip.flipMiso.reset();
        check(!everReady && counter(rig, "bringup_failures") == before + 3,
              Lan8650Model::hex(where & 0xFFFFU)
                + " different every time: not up, tried again each second");
        check(LinkContract::runUntil(
                rig,
                [&] { return rig.driver().ready(); },
                2s)
                && configuredRight(),
              "  up and trimmed right when it ends");
    }
    checkTraffic(rig, 1, "after it");
    checkNoViolation("  and that");
    (void)UcLogShim::taken(failedLine);
}

// No TXAIE and no credit for five seconds: every register of the driver's autopsy exists.
void aSilentTransmitStall() {
    std::printf("driver: no credit for five seconds\n");
    Rig rig;
    check(up(rig), "up");
    chip.haltTransmit();
    (void)Lan8650Model::read(Reg::stats8);   // the halt's signature gone
    LinkContract::runFor(rig, 1ms);
    auto const resets = chip.resets;
    check(rig.stage(1, 200), "a frame staged");
    check(LinkContract::runUntil(
            rig,
            [&] { return chip.resets > resets; },
            7s),
          "the driver starts over by itself");
    check(rig.driver().health().transmitStalls == 1, "  one stall");
    check(LinkContract::runUntil(rig, [&] { return rig.driver().ready(); }, 100ms), "  up again");
    checkNoViolation("its autopsy: BUFSTS, STATUS0, STATUS1, STATS8 to STATS10");
    for(auto const line : {"tc6: no transmit credit", "tc6:   rx side", "tc6:   tx side"}) {
        (void)UcLogShim::taken(line);
    }
}

// A part whose own check failed, and one that is no LAN8650: not configured, asked again every second.
void aPartThatIsRefused() {
    std::printf("driver: a part it refuses\n");
    auto otp = Lan8650Model::Chip{}.otp;
    otp[5]   = 0;
    Rig rig{otp};
    LinkContract::runFor(rig, 2500ms);
    check(!rig.driver().ready() && rig.driver().health().bringupFailures == 3,
          "refused, and tried again each second");
    check((chip.peek(Reg::oaConfig0) & Lan8650Model::syncBit) == 0, "  SYNC never set");
    chip.otp = Lan8650Model::Chip{}.otp;
    check(LinkContract::runUntil(
            rig,
            [&] { return rig.driver().ready(); },
            2s),
          "  a good part is taken");
    checkNoViolation("all of it");
    (void)UcLogShim::taken("tc6: bring-up failed - {}");
}

}   // namespace

int main() {
    modelControlTransactions();
    modelDataTransactions();
    modelInternalErrors();
    modelRefuses();

    bringUpFollowsTheDataSheet();
    everyWrongWordIsNoticed();
    bringUpTrimsEveryPart();
    plcaIsConfigured();
    framesOfEverySizePass();
    creditsAreKept();
    waitingForCreditIsCounted();
    everyStatusBitIsCleared();
    receiveOverflow();
    aCorruptDataHeader();
    aCorruptControlTransaction();
    aCorruptValueWord();
    lossOfFraming();
    aResetUnderTraffic();
    aTransmitHaltIsEnded();
    aChipErrorIsAnsweredWithAReset();
    theRestOfStatus1IsLeftAlone();
    aChipErrorAtEveryStep();
    aHaltedReceiverUnderAFlood();
    anErrorThatReturnsAtOnce();
    theWordsOfAChipErrorCorrupted();
    aConnectionComesThrough();
    everyTrimReadCorrupted();
    aSilentTransmitStall();
    aPartThatIsRefused();
    return LinkContract::finish("Tc6Raw on the LAN8650 model");
}
