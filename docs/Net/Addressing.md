# Address.hpp + IpAddr.hpp

## Purpose

`Address.hpp` holds the hardware-agnostic IPv4-era address types — `MacAddress`,
`Ipv4Address`, `Gateway`, `SubnetMask` — together with the configuration structs that seed
the stack. They have no dependency on any driver or on SPI, so the protocol layers use them
directly, and an application names them as `Kvasir::Net::MacAddress`, `Kvasir::Net::Ipv4Address`, ... (or
with using-declarations of its own; no driver header puts them into the global namespace).

`IpAddr.hpp` adds `Ipv6Address` and, on top of both families, the tagged `IpAddr`. `IpAddr`
is what makes the transport layer family-agnostic: UDP and TCP are written once and the L3
facade dispatches on the tag, so IPv4 call sites did not have to change when IPv6 was added.
The header also defines `L4In`, the demultiplexed inbound datagram both IP layers produce.

All parsing is `constexpr` and string-literal driven, so addresses in configuration are
validated at compile time and cost nothing at runtime. All three string parsers — MAC,
IPv4 and IPv6 — are strict: malformed text fails an `assert`, which in a
constant-evaluated context is a failed build. The constructors stay `constexpr` rather
than `consteval` because one runtime caller is load-bearing (the frame-corpus harness
parses `device.json` identities while the tests run — see Invariants below).

## Key types / API

### Address.hpp

| Type | Members and operations |
|---|---|
| `MacAddress` | `std::array<std::byte, 6> octets`; `constexpr MacAddress()`, `constexpr MacAddress(std::string_view)`, `static constexpr auto addressStringToOctets(std::string_view)`, `template<typename I> constexpr I write(I first, I last) const`, `constexpr bool operator==(MacAddress const&) const = default` |
| `Ipv4Address` | `std::array<std::byte, 4> octets`; `constexpr Ipv4Address()`, `constexpr Ipv4Address(std::string_view)`, `template<typename I> constexpr Ipv4Address(I first, I last)`, `static constexpr auto addressStringToOctets(std::string_view)`, `write(...)`, defaulted `operator==`, `constexpr MacAddress toMulticastMac() const` |
| `SubnetMask` | `struct SubnetMask : Ipv4Address {}` |
| `Gateway` | `struct Gateway : Ipv4Address {}` |
| `StaticIpConfig` | `Ipv4Address own_ip; Gateway gateway; SubnetMask subnet_mask;` |
| `DhcpIpConfig` | `struct DhcpIpConfig : StaticIpConfig` — default constructor sets all three to `0.0.0.0` |

Literals: `operator""_mac`, `operator""_ip`, `operator""_subnet_mask`, `operator""_gateway`,
all `consteval` — a literal is always parsed at compile time, so a malformed one always
fails the build.

`toMulticastMac()` maps an IPv4 group address to the standard `01:00:5e:xx:xx:xx` Ethernet
multicast MAC (low 23 bits of the address).

### IpAddr.hpp

| Type | Members and operations |
|---|---|
| `Ipv6Address` | `std::array<std::byte, 16> bytes{}`; `constexpr Ipv6Address()`, `constexpr Ipv6Address(std::string_view)`, `static constexpr bool isHexDigit(char)`, `static constexpr int hexDigitValue(char)`, `static constexpr std::array<std::byte,16> fromString(std::string_view)`, defaulted `operator==`, `bool isMulticast() const`, `bool isLinkLocal() const`, `bool isUnspecified() const`, `bool isSolicitedNodeMulticast() const` (any address's ff02::1:ff00:0/104), `Ipv6Address solicitedNode() const`, `template<typename I> I write(I first, I last) const` |
| `IpFamily` | `enum class IpFamily : std::uint8_t { v4, v6 }` |
| `IpAddr` | `IpFamily family{IpFamily::v4}`, `std::array<std::byte, 16> bytes{}`; `constexpr IpAddr()`, `constexpr IpAddr(Ipv4Address)`, `constexpr IpAddr(Ipv6Address)` (both implicit), `bool isV4() const`, `bool isV6() const`, `Ipv4Address v4() const`, `Ipv6Address v6() const`, `bool operator==(IpAddr const&) const` |
| `IpAddr::isLinkLocal` | `bool isLinkLocal() const`: fe80::/10 (RFC 4291 2.5.6) or 169.254/16 (RFC 3927); neither is forwarded by a router |
| `IpPrefix` | `IpAddr base{}; std::uint8_t length{0};` - an address block. `static std::optional<IpPrefix> fromText(std::string_view)` reads `198.51.100.0/24` (RFC 4632 3.1) or `2001:db8::/32` (RFC 4291 2.3), nullopt for a missing, empty, non-decimal or too-long length; `bool contains(IpAddr const&) const` compares the leading `length` bits, never across families. The admin port's source bound ([LineCommandServer](LineCommandServer.md)) |
| `L4In` | `IpAddr src; IpAddr dst; std::uint8_t proto; std::span<std::byte> payload;` |

Free functions:

| Function | Signature | Meaning |
|---|---|---|
| link-local | `Ipv6Address linkLocalFromMac(MacAddress const& mac)` | `fe80::/64` with a modified-EUI-64 interface identifier (universal/local bit flipped, `ff:fe` inserted). |
| prefix combination | `Ipv6Address addressFromPrefix(Ipv6Address const& prefix64, Ipv6Address const& linkLocal)` | Takes the /64 prefix from the first argument and the interface identifier (bytes 8..16) from the second. |

Literal: `operator""_ip6`, `consteval` like the v4 suffixes.

`IpAddr::operator==` compares only the first 4 bytes for v4 and all 16 for v6, and returns
`false` immediately on a family mismatch.

## How to use it

An application's link configuration names its MAC and how it gets an address:

```cpp
struct NetCfg {
    static constexpr MacAddress mac = "de:ad:be:ef:00:02"_mac;
    static constexpr DhcpIpConfig ipConfig{};       // DHCPv4; use StaticIpConfig for a fixed address
};
```

Driver bring-up, from `W5500_raw.hpp` / `Tc6Raw.hpp`; the IPv6 link-local address is no part of
it: `Slaac` derives it from the MAC, tests it and only then enters it as `host.v6LinkLocal`:

```cpp
host.mac = Config::mac;
if constexpr(!hasDhcp) {
    host.ip      = Config::ipConfig.ownIp;
    host.gateway = Config::ipConfig.gateway;
    host.subnet  = Config::ipConfig.subnetMask;
}
```

SLAAC combines the router-advertised prefix with that identifier, and Neighbor Discovery
uses the solicited-node group (`Slaac.hpp`, `Ipv6.hpp`):

```cpp
auto const address = addressFromPrefix(advertisement.prefix, host().v6LinkLocal);
ndp().sendMldReport(address.solicitedNode());   // the group first (RFC 4862 section 5.4.2)
(void)probed(*fresh, now);                      // then the probes, Traits::dadTransmits of them
...
Ipv6Address const dst = target.solicitedNode();
```

The family-agnostic transport works exclusively in `IpAddr` (`L3.hpp`):

```cpp
bool send(IpAddr dst, std::uint8_t proto, Packet<Traits>&& pkt, time_point now) {
    if(dst.isV4()) { return v4().send(dst.v4(), static_cast<IpProto>(proto), std::move(pkt), now); }
    return v6().send(dst.v6(), proto, std::move(pkt), now);
}
```

## Invariants & gotchas

- All four types store octets in **network order**. `octets[0]` / `bytes[0]` is the
  first byte on the wire; there is no host-order representation and no conversion needed.
- `MacAddress` and `Ipv4Address` have `= default` default constructors and members without
  initialisers, so `MacAddress m;` leaves the octets **indeterminate**. Always write
  `MacAddress m{};`. `Ipv6Address` and `IpAddr` do initialise their `bytes{}` member and are
  safe either way. `HostContext` uses `{}` on every address member for this reason.
- All three string parsers — `Ipv4Address`, `MacAddress` and `Ipv6Address` — validate with
  `assert()`. In a constant-evaluated context (which is what the `_ip` / `_mac` / `_ip6`
  literals give you) a failing assert makes the expression non-constant and the malformed
  literal becomes a compile error — the intended safety net. In a runtime call with
  `NDEBUG` defined, malformed input is undefined behaviour. Keep address literals
  `constexpr`.
- `Ipv6Address::fromString` rejects: non-hex characters (which used to parse as 0, so a
  typo silently yielded a *different* address), groups longer than four digits (used to
  keep only the low 16 bits), more or fewer than eight groups without `::` (a short
  literal used to zero-fill the tail), empty groups — which also covers a second `::` run
  and stray leading/trailing colons — and more than seven spelled-out groups alongside a
  `::` (the two halves used to silently overlap).
- The string constructors are deliberately `constexpr`, not `consteval`: the frame-corpus
  harness (`test/net/FrameCases.hpp`) parses the captured device identity — MAC, IPv4,
  gateway, netmask and optionally IPv6 — out of `frames/device.json` at run time. That is
  the one supported runtime use; everything else should be a literal, where the asserts
  fail the build.
- `IpAddr`'s converting constructors from `Ipv4Address` and `Ipv6Address` are implicit and
  intentionally so: existing v4 call sites keep compiling unchanged.
- A default-constructed `IpAddr` is `IpFamily::v4` with all-zero bytes — it compares equal
  to `IpAddr{"0.0.0.0"_ip}`, not to an "unset" sentinel. `TcpStream::remoteIp()` returns
  exactly this for an empty handle.
- `IpAddr::v4()` and `IpAddr::v6()` do not check the family tag. Calling `v4()` on a v6
  address silently returns the first four bytes of the IPv6 address. Guard with `isV4()` /
  `isV6()` — every call site in the stack does.
- `SubnetMask` and `Gateway` are distinct types only for overload resolution and literal
  suffixes; they derive publicly from `Ipv4Address` and convert to it freely. They inherit no
  constructors — `"255.255.255.0"_subnet_mask` works because the derived struct is an
  aggregate whose base is initialised from the `std::string_view`.

## Known limitations

- `Ipv6Address::fromString` supports neither embedded IPv4 notation (`::ffff:192.0.2.1`)
  nor zone identifiers (`fe80::1%eth0`). The header states this is deliberate and
  sufficient for literals and configuration; both forms now fail the parser's asserts
  (the `.` and `%` are not hex digits) instead of silently parsing to something else.
- There is no textual formatting in these headers; rendering an address for a log goes
  through the `remote_fmt` specialisations in `NetFormatters.hpp`, which prints IPv6 in the
  full non-abbreviated form (`2001:db8:0:0:0:0:0:1`) rather than RFC 5952 canonical form.
- There is no prefix-length type and no subnet arithmetic beyond what the IPv4 layer does
  inline with `SubnetMask`; `addressFromPrefix` hard-codes a /64 split.
- `MacAddress` offers no `isMulticast` / `isUsableHostAddress` predicate; the Ethernet layer tests
  the group bit itself.
- `L4In::payload` is a non-owning `std::span<std::byte>` into the receive buffer and is only
  valid for the duration of the receive callback.

## See also

- [Host.md](Host.md) — `HostContext` stores one of each of these types and selects a source address with `sourceFor`.
- [Primitives.md](Primitives.md) — `Checksum::addIpv4`, `l4Checksum`, `l4ChecksumV6` and `l4ChecksumIp` take these types.
- [Handles.md](Handles.md) — `IpAddr` appears in `UdpEndpoint` and `TcpStream::remoteIp()`.
- [NetTraits.md](NetTraits.md) — `ipv6HopLimit`, NDP and SLAAC timing knobs that govern the IPv6 addresses above.

## Rendering addresses as text

`AddressText.hpp` turns any of these types into text: `toText(address, buffer)` returns a
view of the filled prefix, with `ipv4TextSize` / `ipv6TextSize` / `macTextSize` giving the
buffer size each needs. A smaller buffer gets the text up to the last number that fits, never
a byte `std::to_chars` did not write. What the formatters print, the `fromText` parsers read
back as the same address (`fuzz_address_text`). It is entirely `constexpr` and depends on nothing but the address
types.

It was split out of `NetFormatters.hpp`, which specialises `remote_fmt::formatter` and
therefore includes uc_log — that dependency put the code deciding what every address in every
log line looks like out of reach of the host tests, where it sat at 0% coverage.
`NetFormatters.hpp` is now four formatters that call `toText`.

IPv6 renders in full form (`2001:db8:0:0:0:0:0:1`), not RFC 5952 `::` compression, which is
that section's SHOULD rather than a MUST and matches what the device's logs have always shown.
