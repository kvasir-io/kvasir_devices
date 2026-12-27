// The radio's networks as a cell in the flash (Cyw43StoredNetworks.hpp): the payload octet by octet, what set() and the
// views do with values that are too long or lengths that are wrong, and the cell in the SDK's CellStore on a NOR flash
// in RAM.
//
//   test_cyw43_stored_networks                 the cases above
//   test_cyw43_stored_networks <region.bin>    the two sectors tools/cyw43_networks.py wrote from made-up networks
//                                              (its --self-test --reader): they load, and hold those networks
//
// No case prints a value it stores: a failure names the check.

#include "kvasir/Net/drivers/Cyw43/Cyw43StoredNetworks.hpp"
#include "kvasir/Runtime/CellStore.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdio>
#include <fstream>
#include <ios>
#include <span>
#include <string>
#include <string_view>
#include <support/FakeNorFlash.hpp>

namespace {

using Kvasir::CYW43::StoredNetwork;
using Kvasir::CYW43::StoredNetworks;

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-68s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct Radio;
// The sectors and pages of the flash an RP2040 or RP2350 runs from.
using Flash    = Kvasir::Test::FakeNorFlash<Radio, 4096, 256, StoredNetworks::flashSectors>;
using Networks = Kvasir::Flash::CellStore<Flash, StoredNetworks>;

// The networks tools/cyw43_networks.py's self-test writes its cell from.
constexpr std::string_view stationSsid       = "example net";
constexpr std::string_view stationPassphrase = "example-passphrase";
constexpr std::string_view apSsid            = "example ap";
constexpr std::string_view apPassphrase      = "example-ap-passphrase";

bool holdsTheExample(StoredNetworks const& n) {
    return n.station.ssidView() == stationSsid && n.station.passphraseView() == stationPassphrase
        && n.accessPoint.ssidView() == apSsid && n.accessPoint.passphraseView() == apPassphrase;
}

// The octets a cell written by anything else has to have: 32 of the SSID, 64 of the passphrase, the two lengths, the
// station before the access point. Spelled out here, not taken from the struct.
void layout() {
    StoredNetworks n{};
    n.station.set("ab", "12345678");
    n.accessPoint.set("xyz", "abcdefghi");
    std::array<char, 196> want{};
    std::ranges::copy(std::string_view{"ab"}, want.begin());
    std::ranges::copy(std::string_view{"12345678"}, want.begin() + 32);
    want[96] = 2;
    want[97] = 8;
    std::ranges::copy(std::string_view{"xyz"}, want.begin() + 98);
    std::ranges::copy(std::string_view{"abcdefghi"}, want.begin() + 130);
    want[194] = 3;
    want[195] = 9;
    check((std::bit_cast<std::array<char, 196>>(n) == want), "every octet of the payload");
    check(StoredNetworks::flashOffset == 507U * 4096U && StoredNetworks::flashSectors == 2,
          "sectors 507 and 508");
}

void setAndViews() {
    StoredNetwork n{};
    check(!n.present() && n.ssidView().empty() && n.passphraseView().empty(),
          "nothing stored: not present, empty views");
    n.set(stationSsid, stationPassphrase);
    check(n.present() && n.ssidView() == stationSsid && n.passphraseView() == stationPassphrase,
          "what was set is viewed");

    // a shorter network over a longer one leaves none of it behind
    n.set("b", "");
    StoredNetwork fresh{};
    fresh.set("b", "");
    check((std::bit_cast<std::array<char, 98>>(n) == std::bit_cast<std::array<char, 98>>(fresh)),
          "an earlier network's octets are gone");
    check(n.present() && n.passphraseView().empty(), "an open network has no passphrase");

    std::string const longest(32, 's');
    std::string const key(64, 'f');
    n.set(longest, key);
    check(n.ssidView() == longest && n.passphraseView() == key, "32 and 64 octets fit");
    n.set(longest + "x", key + "x");
    check(n.ssidView() == longest && n.passphraseView() == key, "what does not fit is cut");

    // lengths no writer makes: the views stay inside the arrays
    n.ssidLength       = 200;
    n.passphraseLength = 255;
    check(n.ssidView().size() == 32 && n.passphraseView().size() == 64,
          "a length past the array is not followed");
}

void cellInTheFlash() {
    Flash::blank();
    Networks::forget();
    StoredNetworks n{};
    check(!Networks::load(n) && !n.station.present(), "an erased flash holds no networks");

    n.station.set(stationSsid, stationPassphrase);
    n.accessPoint.set(apSsid, apPassphrase);
    check(Networks::store(n).has_value(), "the cell is written");
    Networks::forget();   // a reboot
    StoredNetworks back{};
    check(Networks::load(back) && holdsTheExample(back), "and read after a reboot");

    // one bit of the stored passphrase flips: no network at all, not a wrong one
    Flash::mem[16 + 32] ^= std::byte{1};
    Networks::forget();
    check(!Networks::load(back), "a damaged cell is not loaded");
}

int readRegion(char const* path) {
    std::ifstream in{path, std::ios::binary};
    Flash::blank();
    Networks::forget();
    in.read(reinterpret_cast<char*>(Flash::mem.data()),
            static_cast<std::streamsize>(Flash::mem.size()));
    check(in.gcount() == static_cast<std::streamsize>(Flash::mem.size())
            && in.peek() == std::ifstream::traits_type::eof(),
          "the file is the two sectors");
    StoredNetworks n{};
    check(Networks::load(n), "the cell loads");
    check(holdsTheExample(n), "with the networks it was written from");
    check(Networks::stats().torn == 0 && Networks::stats().invalid == 0, "beside it nothing");
    // the store goes on behind it: a cell the tool wrote is replaced as one of its own
    n.station.set("another net", "");
    check(Networks::store(n).has_value(), "a store behind it");
    Networks::forget();
    StoredNetworks back{};
    check(Networks::load(back) && back.station.ssidView() == "another net",
          "is the one that counts");
    return failures == 0 ? 0 : 1;
}

}   // namespace

int main(int    argc,
         char** argv) {
    auto const args = std::span{argv, static_cast<std::size_t>(argc)};
    if(args.size() > 1) { return readRegion(args[1]); }
    layout();
    setAndViews();
    cellInTheFlash();
    std::printf("%s\n", failures == 0 ? "ALL OK" : "FAILURES");
    return failures == 0 ? 0 : 1;
}
