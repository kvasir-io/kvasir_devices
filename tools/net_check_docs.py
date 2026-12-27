#!/usr/bin/env python3
"""Report documentation that has drifted away from the code.

Two checks, both cheap and both aimed at the failure this found on its first
run: `Primitives.md` documented `load_be16` / `store_be32`, an API that had been
renamed to `load_big_endian<std::uint16_t>` long enough ago that nothing in the
source remembered it. Nineteen of forty-three pages referenced at least one
identifier that no longer existed.

  1. EVERY HEADER HAS A PAGE. Not one page per header - several headers share a
     page where they share a subject - but every header must be *named* by some
     page, or it is undocumented and nobody will notice.

  2. IDENTIFIERS IN DOCS EXIST IN THE SOURCE. Anything in backticks that looks
     like a C++ name is looked for in the code (src/, the net tests, and the
     CMake modules in cmake/), and so are the names in the ```cpp samples
     that can go stale (snake_case ones and called members; ~120 pre-rename
     names lived in samples while only the prose was read). This is
     deliberately fuzzy: it will not catch a wrong signature, and it flags
     things that are legitimately not in this repo. That is what the
     allow-list is for.

Neither check can prove a document is correct. Both catch the thing that
actually happens, which is a rename landing everywhere except the prose.

    tools/net_check_docs.py            # report
    tools/net_check_docs.py --quiet    # exit status only
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys

REPO = pathlib.Path(__file__).resolve().parent.parent
DOCS = REPO / "docs" / "Net"
SRC = REPO / "src" / "kvasir" / "Net"

# Names that appear in the docs and correctly are not in this repo's code:
# datasheet registers, RFC and vendor-firmware names, external tools, and the
# names the pages' samples give an application's own types. A name the code has
# needs no entry - an entry for a name that was renamed hides the stale page
# (the first review of this list found 12 such entries).
ALLOWED = {
    "atexit", "integrity",
    # The language and the standard library, and the W5500's Sn_IR TIMEOUT bit.
    "NDEBUG", "forward_iterator", "float", "TIMEOUT",
    # Names from outside this codebase that prose legitimately uses: RFC
    # variables, POSIX, the W5500 datasheet, standard-library concepts.
    "DupAddrDetectTransmits", "RetransTimer", "MinRtrAdvInterval", "MaxRtrAdvInterval",
    "SO_REUSEADDR", "SOCK_MACRAW", "CAP_NET_RAW",
    "KVASIR_DEVICES", "KVASIR_SDK", "Kvasir_SDK",
    # CMake's FetchContent override for the fetched cyw43-driver (FETCHCONTENT_SOURCE_DIR_<name>),
    # and the licence file NOTICE.md names (this repository's and the cyw43-driver's).
    "FETCHCONTENT_SOURCE_DIR_CYW43_DRIVER", "LICENSE",
    # the SDK's image option that places NET_HOT code (target_configure_kvasir)
    "HOT_FUNCS",
    # Linux's TCP counters (/proc/net/netstat TcpExt), which the live tests read as the peer's verdict
    "TCPSACKDiscard",
    # W5500 registers.
    "Sn_IR", "Sn_TXBUF_SIZE",
    # RP2040/RP2350 PIO register names and the pico-sdk program Cyw43PioSpi.md compares with
    "FJOIN_TX", "INSTR", "spi_gap0_sample1",
    # W5500 register names (datasheet), Broadcom firmware download/ioctl names,
    # an RFC 6675 function, DHCPv6's RENEW message, RFC 9293's state spelling,
    # iperf2's wire header structs, and `NetCfg`, the name the pages' samples give
    # an application's driver configuration (a driver's `Config` parameter).
    "Sn_RXBUF_SIZE", "Sn_RX_RSR", "Sn_TX_FSR", "Sn_TX_WR", "TX_WR", "DL_BEGIN", "DL_END",
    "WLC_SUP_KEYED", "WLC_UP", "WLC_DISASSOC",
    "IsLost", "RENEW", "FIN_WAIT2", "server_hdr_v1", "UDP_datagram", "NetCfg",
    # Functions of other DHCP clients (ISC dhclient, systemd-networkd, dhcpcd, BusyBox udhcpc) that
    # DhcpClient.md and Dhcpv6Client.md cite for their T1/T2 choices.
    "dhcpack", "client_set_lease_timeouts", "client_enter_bound_state", "dhcp_bind", "udhcpc_main",
    "dhcp_lease_new_from_message", "dhcp6_lease_set_lifetime",
    # THC-IPv6 external suite binaries, named by Security.md.
    "implementation6", "fragmentation6",
    # Broadcom firmware command names sent over the CYW43 bus, and the macros
    # the cyw43-driver's blob headers define, which the generated word arrays
    # replace - Cyw43.md describes both, correctly, as things outside this code.
    "WLC_SET_SSID", "WLC_SET_CHANNEL", "WLC_SET_WPA_AUTH", "WLC_SET_WSEC",
    "WLC_SET_WSEC_PMK", "CYW43_CLM_LEN", "CYW43_WIFI_FW_LEN",
    "CYW43_RESOURCE_ATTRIBUTE",
    # In code samples: clang's `[[clang::no_destroy]]`, and the pin names a board header gives the parts the
    # samples wire up (HW::Pin::eth_cs, ...), the application's own like `NetCfg`.
    "no_destroy", "eth_cs", "eth_rst", "wl_cs", "wl_on", "wl_data", "wl_clk",
    # A Kvasir::Health check's Config (the SDK's Health/Check.hpp), in Node.md's sample of a check on Tick::live.
    "maxInterval",
    # lwIP's and Linux's TCP functions and constants that Simulation.md cites for the lwIP peer's findings.
    "TCP_RTO_MIN", "tcp_data_queue", "tcp_keepalive_timer", "tcp_slowtmr",
    "tcp_prune_ofo_queue",
    "tcp_rexmit", "tcp_rexmit_rto_prepare", "__tcp_retransmit_skb", "tcp_acceptable_seq",
    "tcp_process", "tcp_ack_update_rtt",
    # Linux's neighbour queue (net/core/neighbour.c) that NeighborCache.md cites for the order parked frames leave in.
    "arp_queue", "__neigh_event_send", "__neigh_update",
}
ALLOWED_PREFIXES = ("fuzz_", "test_", "net_", "std::", "scripts/")


def cpp_names(text: str) -> set[str]:
    """Identifiers in backticks that look like C++ names."""
    names: set[str] = set()
    names |= set(re.findall(r"`([a-zA-Z_][a-zA-Z0-9_]{3,})\(", text))
    names |= set(re.findall(r"`([a-zA-Z_][a-zA-Z0-9_]{4,})`", text))
    # `Type::member` - check the member, the type is usually a template
    names |= set(re.findall(
        r"`[A-Za-z_][A-Za-z0-9_]*::([a-z_][a-z0-9_]{3,})`", text))
    return names


CODE_BLOCK = re.compile(r"^```cpp[ \t]*\n(.*?)^```", re.S | re.M)


def code_block_names(text: str) -> set[str]:
    """Names in the ```cpp samples that can go stale: snake_case identifiers (the code is lowerCamel since the
    rename, so one is either the standard library's - found in the source too - or a pre-rename name) and members
    called through `.` or `->`. An application's own lowerCamel names are not checked."""
    names: set[str] = set()
    for block in CODE_BLOCK.finditer(text):
        code = re.sub(r'"(?:\\.|[^"\\])*"', '""',
                      strip_comments(block.group(1)))
        names |= set(re.findall(r"\b[a-z][a-z0-9]*(?:_[a-z0-9]+)+\b", code))
        names |= set(re.findall(
            r"(?:\.|->)([A-Za-z_][A-Za-z0-9_]{2,})\s*[(<{]", code))
    return names


def strip_comments(code: str) -> str:
    """C++ without its comments (string literals are left alone, roughly)."""
    code = re.sub(r"/\*.*?\*/", " ", code, flags=re.S)
    return re.sub(r"//[^\n]*", "", code)


def strip_cmake_comments(code: str) -> str:
    """CMake without its `#` comments (bracket comments and `#` in strings are rare enough to ignore)."""
    return re.sub(r"#[^\n]*", "", code)


def interesting(name: str) -> bool:
    if name in ALLOWED:
        return False
    return not any(name.startswith(p) for p in ALLOWED_PREFIXES)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quiet", action="store_true",
                        help="exit status only")
    arguments = parser.parse_args()

    # test/ counts as source here: the fuzzing and testing pages legitimately
    # name FuzzClock, NullLink and the fuzz entry points, which live there.
    # Code only: a name that survives in a stale COMMENT is not a name the
    # code has. Counting comments let 800 pre-rename snake_case names pass.
    source = "\n".join(
        strip_comments(p.read_text()) if p.suffix in (
            ".hpp", ".cpp") else p.read_text()
        for root in (SRC, REPO / "test" / "net", REPO / "test" / "net_fuzz", REPO / "test" / "net_live")
        for p in root.rglob("*")
        if p.suffix in (".hpp", ".cpp", ".py", ".txt")
        # Not build trees: a fetched dependency there (glaze, in test/net/build/_deps) "had" 17 names the docs
        # name, so the check passed here and failed on a fresh checkout.
        and not any(part.startswith("build") or part == "_deps" for part in p.relative_to(root).parts)
    )
    # The CMake modules are code too: the radio's firmware images come from one
    # (cmake/cyw43_firmware.cmake), and its function and cache variable are what
    # a page tells an application to use.
    source += "\n".join(strip_cmake_comments(p.read_text())
                        for p in sorted((REPO / "cmake").glob("*.cmake")))
    # a code sample's name is looked up as a whole word: `request_bytes` must not pass because `request_bytes_max`
    # exists, nor `ttl` inside `ttlSeconds`
    source_words = set(re.findall(r"[A-Za-z_][A-Za-z0-9_]*", source))
    docs = sorted(DOCS.glob("*.md"))
    all_docs_text = "\n".join(p.read_text() for p in docs)

    problems = 0

    # 1) every header is named by some page
    undocumented = sorted(
        p.name
        for p in SRC.rglob("*.hpp")
        if "firmware" not in p.parts
        if p.name not in all_docs_text
    )
    if undocumented:
        problems += len(undocumented)
        if not arguments.quiet:
            print(f"{len(undocumented)} header(s) named by no page:")
            for name in undocumented:
                print(f"    {name}")
            print()

    # 2) identifiers that no longer exist
    stale: dict[str, list[str]] = {}
    for doc in docs:
        text = doc.read_text()
        missing = sorted(
            {n for n in cpp_names(text) if interesting(n) and n not in source}
            | {n for n in code_block_names(text) if interesting(n) and n not in source_words}
        )
        if missing:
            stale[doc.name] = missing

    if stale:
        total = sum(len(v) for v in stale.values())
        problems += total
        if not arguments.quiet:
            print(
                f"{total} identifier(s) in docs not found in src/, across {len(stale)} page(s):")
            for name, missing in sorted(stale.items(), key=lambda kv: -len(kv[1])):
                print(f"    {name:24} {', '.join(missing[:10])}")
            print()

    if problems == 0:
        print("docs: every header is documented, every documented name exists")
        return 0
    if not arguments.quiet:
        print(
            f"{problems} problem(s). A name here is either a rename the prose missed,")
        print("or something legitimately outside this repo - add those to ALLOWED.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
