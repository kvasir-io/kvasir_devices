#!/usr/bin/env python3
"""Turn an Ethernet capture into frame-corpus cases (test/net/frames, run by test/net/test_frame_corpus.cpp).

    tools/net_capture_to_frames.py CAPTURE [--prefix P] [--output DIR] [--origin TEXT] [--check]
    tools/net_capture_to_frames.py lan.pcap --prefix lan- --output test/net/frames/captured-lan \\
        --origin "an ordinary LAN, broadcast and multicast only"
    tools/net_capture_to_frames.py lo.pcap --prefix lo- --output test/net/frames/captured-loopback \\
        --device-mac 00:00:00:00:00:00 --device-ipv4 127.0.0.1 --device-ipv6 ::1
    tools/net_capture_to_frames.py other.pcapng --prefix x- --output DIR --adopt-destination

CAPTURE is a classic pcap (either byte order, micro- or nanosecond, gzip-compressed or not) or a pcapng, of the
Ethernet link type; packets of any other link type are skipped and counted. The cases land in DIR (default
test/net/frames/captured), one file per kind of frame (`arp-request.json`, `tcp-ack-data.json`, `udp-dns.json`,
`eth-88cc.json`, ...), each case named `<prefix><kind>-<n>` with n counted over the whole set, kinds in sorted
order. `--check` writes nothing: it compares what it would write with the files in DIR and exits 1 on a difference.

WHICH FRAMES. Those the device would receive: unicast to its MAC, broadcast or multicast - a frame unicast to another
host tests nothing but the MAC filter. Byte-identical frames count once, and each kind keeps its first `--per-kind`
frames (default 3) in capture order; `--max-cases` caps a capture's cases, taking the kinds in turn so the cap
costs repeats rather than variety. A frame longer than an Ethernet jumbo frame (`--max-frame-bytes`, 9018) was never
on a wire - a capture of segmentation offload, or a fuzzer's construction - and is left out. The device is `device.json` of the corpus, or what `--device-*` say (then
every case carries a `device` block with those fields). `--adopt-destination` is for a capture from somebody else's
network: every frame is kept, and each case's `device` block makes the stack BE the host the frame was sent to (its
destination MAC, IPv4 or ARP target, IPv6), so the frame is replayed byte for byte instead of being rewritten.

WHAT A CASE ASSERTS. The dissector below is written from the RFCs and shares no code with the stack, so what it
derives is an independent reading of the bytes and not an echo of the parser under test. It states only what it is
sure of, and an absent expectation is not checked:

  * `repliesAtMost: 2` always - no frame may make the stack flood.
  * `malformed`: false when every layer is consistent; true when the Ethernet header is incomplete or the IPv4/IPv6
    header contradicts itself (version, header length, a total or payload length the frame cannot hold), and for a
    broken IPv6 extension-header chain in a datagram for the device; absent when only a layer above IP is broken,
    because whether the stack ever gets there decides what it counts.
  * `checksumError`: true for an IPv4 header checksum that does not verify; for a frame for the device (its unicast
    address, from a plausible source - RFC 1122 section 3.2.1.3, RFC 4291 section 2.5) whether the checksum the stack
    verifies (IPv4 header, ICMP, ICMPv6, TCP, UDP; UDP's 0 is "none" over IPv4 and illegal over IPv6, RFC 768,
    RFC 8200 section 8.1) does; absent otherwise. A transmit-offload placeholder - the pseudo-header sum a capturing
    host leaves for its NIC to finish - is a checksum that does not verify, and says so in the description.
  * `reachesTransport`: the frame is for the device, every checksum verifies and it is not a lone fragment.
  * An ARP request for the device's address from a plausible sender: exactly one reply, an ARP reply (RFC 826).

Nothing asserts a reply to IP: the stack answers only once it knows the peer's MAC, which a single frame cannot
establish (frames/README.md). The description names the kind, the frame's number in the capture and what was odd
about it; it and the origin are text, so `--check` reports a difference there but does not fail on it.

The capture is untrusted input: it is only ever read as bytes, every length in it is checked against what is there,
and `--max-frames` bounds the work. Python 3 standard library only.
"""

from __future__ import annotations

import argparse
import collections
import gzip
import ipaddress
import json
import pathlib
import re
import struct
import sys
import zlib
from dataclasses import dataclass, field

REPO = pathlib.Path(__file__).resolve().parent.parent
FRAMES = REPO / "test" / "net" / "frames"

# The ports this stack has a service for; anything else is named by its number.
SERVICES = {
    53: "dns",
    67: "dhcp-server",
    68: "dhcp-client",
    123: "sntp",
    319: "ptp-event",
    320: "ptp-general",
    546: "dhcpv6-client",
    547: "dhcpv6-server",
    5353: "mdns",
    7331: "slook",
}
ICMP_TYPES = {
    0: "echo-reply",
    3: "unreachable",
    4: "source-quench",
    5: "redirect",
    8: "echo-request",
    9: "router-advertisement",
    10: "router-solicitation",
    11: "time-exceeded",
    12: "parameter-problem",
    13: "timestamp-request",
    14: "timestamp-reply",
}
ICMPV6_TYPES = {
    1: "unreachable",
    2: "packet-too-big",
    3: "time-exceeded",
    4: "parameter-problem",
    128: "echo-request",
    129: "echo-reply",
    130: "mld-query",
    131: "mld-report",
    132: "mld-done",
    133: "router-solicitation",
    134: "router-advertisement",
    135: "neighbor-solicitation",
    136: "neighbor-advertisement",
    137: "redirect",
    143: "mldv2-report",
}
TCP_FLAGS = [(0x01, "fin"), (0x02, "syn"), (0x04, "rst"), (0x08, "psh"), (0x10, "ack"), (0x20, "urg"),
             (0x40, "ece"), (0x80, "cwr")]
# IPv6 headers the stack walks past to the upper layer (RFC 8200 section 4): hop-by-hop, routing, destination.
SKIPPED_V6_HEADERS = (0, 43, 60)
OFFLOADED = "L4 checksum offloaded by the capture host, so it does not verify"

LINKTYPE_ETHERNET = 1
# pcap's largest snapshot length; a record claiming more is a corrupt file, not a frame.
MAX_RECORD = 262144
MAX_BLOCK = 16 * 1024 * 1024


class CaptureError(Exception):
    pass


# --- reading a capture ---------------------------------------------------------------------------------------------


@dataclass
class Packet:
    number: int        # 1-based, in capture order
    data: bytes
    # as sent; more than len(data) when the capture cut it short
    wire_length: int


def strip_fcs(data: bytes, wire_length: int, fcs: int) -> tuple[bytes, int]:
    """Drop a trailing frame check sequence: the stack is handed frames by a MAC that has already removed it."""
    if fcs == 0 or wire_length <= fcs:
        return data, wire_length
    return data[:wire_length - fcs], wire_length - fcs


def pcap_packets(stream, magic: bytes, notes: collections.Counter):
    for order in ("<", ">"):
        value = struct.unpack(order + "I", magic)[0]
        if value in (0xA1B2C3D4, 0xA1B23C4D, 0xA1B2CD34):
            break
    else:
        raise CaptureError("neither a pcap nor a pcapng file")
    # 0xa1b2cd34 is the "modified" pcap some old Linux tools wrote: eight more bytes per record header.
    record_size = 24 if value == 0xA1B2CD34 else 16
    header = stream.read(20)
    if len(header) < 20:
        raise CaptureError("the pcap file header is cut short")
    network = struct.unpack(order + "HHiIII", header)[5]
    linktype = network & 0xFFFF
    # The FCS length rides in the top bits when bit 26 says it is there (in 16-bit words).
    fcs = ((network >> 28) & 0xF) * 2 if network & (1 << 26) else 0
    if linktype != LINKTYPE_ETHERNET:
        notes[f"link type {linktype}, not Ethernet: whole capture skipped"] += 1
        return
    number = 0
    while True:
        record = stream.read(record_size)
        if not record:
            return
        if len(record) < record_size:
            notes["file ends inside a record header"] += 1
            return
        caplen, origlen = struct.unpack_from(order + "II", record, 8)
        if caplen > MAX_RECORD:
            notes[f"record {number + 1} claims {caplen} bytes: reading stopped"] += 1
            return
        data = stream.read(caplen)
        if len(data) < caplen:
            notes["file ends inside a record"] += 1
            return
        number += 1
        data, wire = strip_fcs(data, max(origlen, caplen), fcs)
        yield Packet(number, data, wire)


def pcapng_options(body: bytes, at: int, order: str):
    while at + 4 <= len(body):
        code, length = struct.unpack_from(order + "HH", body, at)
        if code == 0:
            return
        yield code, body[at + 4:at + 4 + length]
        at += 4 + (length + 3) // 4 * 4


def pcapng_packets(stream, first: bytes, notes: collections.Counter):
    shb = b"\x0a\x0d\x0d\x0a"
    order = None
    # link type, snapshot length, FCS bytes
    interfaces: list[tuple[int, int, int]] = []
    number = 0
    block_type = first
    while True:
        if block_type is None:
            block_type = stream.read(4)
            if not block_type:
                return
            if len(block_type) < 4:
                notes["file ends inside a block"] += 1
                return
        if block_type == shb:
            head = stream.read(8)
            if len(head) < 8:
                notes["file ends inside a section header"] += 1
                return
            if head[4:] == b"\x4d\x3c\x2b\x1a":
                order = "<"
            elif head[4:] == b"\x1a\x2b\x3c\x4d":
                order = ">"
            else:
                raise CaptureError(
                    "a pcapng section header without a byte-order magic")
            total = struct.unpack(order + "I", head[:4])[0]
            if total < 28 or total % 4 or total > MAX_BLOCK:
                notes[f"a section header of {total} bytes: reading stopped"] += 1
                return
            if len(stream.read(total - 12)) < total - 12:
                notes["file ends inside a section header"] += 1
                return
            interfaces = []   # interface ids are per section
            block_type = None
            continue
        if order is None:
            raise CaptureError(
                "a pcapng file that does not start with a section header")
        kind = struct.unpack(order + "I", block_type)[0]
        block_type = None
        raw_total = stream.read(4)
        if len(raw_total) < 4:
            notes["file ends inside a block"] += 1
            return
        total = struct.unpack(order + "I", raw_total)[0]
        if total < 12 or total % 4 or total > MAX_BLOCK:
            notes[f"a block of {total} bytes: reading stopped"] += 1
            return
        body = stream.read(total - 8)
        if len(body) < total - 8:
            notes["file ends inside a block"] += 1
            return
        body = body[:-4]   # the trailing copy of the length
        if kind == 1:      # interface description
            if len(body) < 8:
                notes["an interface description that is cut short"] += 1
                interfaces.append((-1, 0, 0))
                continue
            linktype, _, snaplen = struct.unpack_from(order + "HHI", body)
            fcs = 0
            for code, value in pcapng_options(body, 8, order):
                if code == 13 and value:   # if_fcslen: the spec says bits; some writers put bytes
                    fcs = value[0] // 8 if value[0] >= 8 else value[0]
            interfaces.append((linktype, snaplen, fcs))
            continue
        if kind == 6:      # enhanced packet
            if len(body) < 20:
                notes["an enhanced packet block that is cut short"] += 1
                continue
            interface, _, _, caplen, origlen = struct.unpack_from(
                order + "IIIII", body)
            data = body[20:20 + caplen]
        elif kind == 3:    # simple packet: interface 0, captured length implied
            if len(body) < 4 or not interfaces:
                notes["a simple packet block without an interface"] += 1
                continue
            origlen = struct.unpack_from(order + "I", body)[0]
            snaplen = interfaces[0][1] or origlen
            interface, caplen = 0, min(origlen, snaplen, len(body) - 4)
            data = body[4:4 + caplen]
        elif kind == 2:    # the obsolete packet block
            if len(body) < 20:
                notes["a packet block that is cut short"] += 1
                continue
            interface, _, _, _, caplen, origlen = struct.unpack_from(
                order + "HHIIII", body)
            data = body[20:20 + caplen]
        else:
            continue
        number += 1
        if len(data) < caplen or caplen > MAX_RECORD:
            notes["a packet block whose length does not fit it"] += 1
            continue
        if interface >= len(interfaces):
            notes["a packet on an interface nobody described"] += 1
            continue
        linktype, _, fcs = interfaces[interface]
        if linktype != LINKTYPE_ETHERNET:
            notes[f"packet of link type {linktype}, not Ethernet: skipped"] += 1
            continue
        data, wire = strip_fcs(data, max(origlen, caplen), fcs)
        yield Packet(number, data, wire)


def read_capture(path: pathlib.Path, max_frames: int, notes: collections.Counter) -> list[Packet]:
    packets: list[Packet] = []
    try:
        with open(path, "rb") as raw:
            gzipped = raw.read(2) == b"\x1f\x8b"
            raw.seek(0)
            stream = gzip.GzipFile(fileobj=raw) if gzipped else raw
            magic = stream.read(4)
            if len(magic) < 4:
                raise CaptureError("too short to be a capture")
            reader = pcapng_packets if magic == b"\x0a\x0d\x0d\x0a" else pcap_packets
            for packet in reader(stream, magic, notes):
                if not packet.data:
                    notes["empty record"] += 1
                    continue
                packets.append(packet)
                if max_frames and len(packets) >= max_frames:
                    notes[f"stopped after --max-frames {max_frames}"] += 1
                    break
    except (OSError, EOFError, zlib.error) as error:
        if not packets:
            raise CaptureError(str(error)) from error
        notes[f"reading stopped: {error}"] += 1
    return packets


# --- who the device is ---------------------------------------------------------------------------------------------


def mac_text(mac: bytes) -> str:
    return ":".join(f"{b:02x}" for b in mac)


def parse_mac(text: str) -> bytes:
    parts = re.split(r"[:-]", text)
    if len(parts) != 6 or not all(re.fullmatch(r"[0-9a-fA-F]{1,2}", p) for p in parts):
        raise ValueError(f"not a MAC address: {text}")
    return bytes(int(p, 16) for p in parts)


def link_local_from_mac(mac: bytes) -> bytes:
    """fe80::/64 with the modified EUI-64 of the MAC (RFC 4291 appendix A), as the stack derives its own."""
    return b"\xfe\x80" + bytes(6) + bytes([mac[0] ^ 0x02]) + mac[1:3] + b"\xff\xfe" + mac[3:6]


@dataclass
class Identity:
    mac: bytes
    ipv4: bytes
    ipv6: bytes | None = None   # None: only the link-local the MAC gives

    def v6_addresses(self) -> set[bytes]:
        derived = link_local_from_mac(self.mac)
        if self.ipv6 is None:
            return {derived}
        # replaces the derived link-local (FrameCases.hpp CorpusLink)
        if self.ipv6[:2] == b"\xfe\x80":
            return {self.ipv6}
        return {derived, self.ipv6}   # a global one is installed beside it

    def block(self, base: Identity) -> dict:
        """The case's `device` block: what differs from the corpus default."""
        out = {}
        if self.mac != base.mac:
            out["mac"] = mac_text(self.mac)
        if self.ipv4 != base.ipv4:
            out["ipv4"] = str(ipaddress.IPv4Address(self.ipv4))
        if self.ipv6 is not None and self.ipv6 != base.ipv6:
            out["ipv6"] = str(ipaddress.IPv6Address(self.ipv6))
        return out


def strip_json_comments(text: str) -> str:
    """The corpus files may carry // and /* */ comments (glaze reads them); json does not."""
    out, at, quoted = [], 0, False
    while at < len(text):
        c = text[at]
        if quoted:
            out.append(c)
            if c == "\\":
                out.append(text[at + 1:at + 2])
                at += 1
            elif c == '"':
                quoted = False
        elif c == '"':
            quoted = True
            out.append(c)
        elif text.startswith("//", at):
            at = text.find("\n", at)
            if at < 0:
                break
            continue
        elif text.startswith("/*", at):
            end = text.find("*/", at + 2)
            at = len(text) if end < 0 else end + 2
            continue
        else:
            out.append(c)
        at += 1
    return "".join(out)


def load_cases(path: pathlib.Path) -> list[dict]:
    data = json.loads(strip_json_comments(path.read_text()))
    return [data] if isinstance(data, dict) else data


def corpus_device(frames: pathlib.Path) -> Identity:
    # The defaults are FrameCases.hpp's DeviceIdentity, for a corpus without a device.json.
    device = {"mac": "de:ad:be:ef:00:01", "ipv4": "198.51.100.65"}
    if (frames / "device.json").is_file():
        device.update(json.loads(strip_json_comments(
            (frames / "device.json").read_text())))
    ipv6 = device.get("ipv6")
    return Identity(parse_mac(device["mac"]), ipaddress.IPv4Address(device["ipv4"]).packed,
                    ipaddress.IPv6Address(ipv6).packed if ipv6 else None)


# --- checksums -----------------------------------------------------------------------------------------------------


def ones_sum(data: bytes) -> int:
    """The folded 16-bit ones' complement sum (RFC 1071); 0xffff over a block that carries a valid checksum."""
    if len(data) % 2:
        data += b"\0"
    total = sum(struct.unpack(f"!{len(data) // 2}H", data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return total


def be16(data: bytes, at: int) -> int:
    return (data[at] << 8) | data[at + 1]


def l4_checksum(pseudo: bytes, segment: bytes, field_at: int) -> str:
    """'good', 'offload' (the field holds only the pseudo-header sum: transmit offload) or 'bad'."""
    if ones_sum(ones_sum(pseudo).to_bytes(2, "big") + segment) == 0xFFFF:
        return "good"
    if be16(segment, field_at) == ones_sum(pseudo):
        return "offload"
    return "bad"


# --- dissecting a frame --------------------------------------------------------------------------------------------


@dataclass
class Dissection:
    kind: str = ""
    notes: list[str] = field(default_factory=list)
    # The lowest layer that contradicts itself: "eth", "ip" (an IPv4/IPv6 header), "ipext" (the IPv6 extension
    # chain), "arp", "transport" (ICMP, IGMP, TCP, UDP), or None.
    failure: str | None = None
    for_us: bool = False
    fragment: bool = False
    header_bad: bool = False       # an IPv4 header checksum that does not verify
    # a checksum the stack verifies (ICMP, ICMPv6, TCP, UDP) that does not
    l4_bad: bool = False
    # one it does not verify (IGMP) that does not
    other_bad: bool = False
    arp_request_for_us: bool = False

    def fail(self, layer: str, kind: str, why: str) -> Dissection:
        self.failure, self.kind = layer, kind
        self.notes.append(why)
        return self


def is_group(mac: bytes) -> bool:
    return bool(mac[0] & 1)


def plausible_v4(src: bytes, me: Identity) -> bool:
    """A source a host may really send from (RFC 1122 section 3.2.1.3): not 0, loopback, class D/E or us."""
    return src != me.ipv4 and src[0] != 127 and src[0] < 224 and src != bytes(4)


def plausible_v6(src: bytes, me: Identity) -> bool:
    """Not multicast, unspecified or loopback (RFC 4291 sections 2.5.2, 2.5.3, 2.7), and not one of ours."""
    return src[0] != 0xFF and src not in (bytes(16), bytes(15) + b"\1") and src not in me.v6_addresses()


def dissect(frame: bytes, me: Identity) -> Dissection:
    out = Dissection()
    if len(frame) < 14:
        return out.fail("eth", "eth-runt", f"{len(frame)} bytes, shorter than an Ethernet header")
    ethertype = be16(frame, 12)
    if ethertype == 0x0806:
        return dissect_arp(frame, me, out)
    if ethertype == 0x0800:
        return dissect_ipv4(frame[14:], me, out)
    if ethertype == 0x86DD:
        return dissect_ipv6(frame[14:], me, out)
    out.kind = "eth-802.3-llc" if ethertype < 0x0600 else f"eth-{ethertype:04x}"
    return out


def dissect_arp(frame: bytes, me: Identity, out: Dissection) -> Dissection:
    body = frame[14:]
    if len(body) < 28:
        return out.fail("arp", "arp-malformed", f"an ARP body of {len(body)} bytes, 28 needed")
    htype, ptype, hlen, plen, op = struct.unpack_from("!HHBBH", body)
    if (htype, ptype, hlen, plen) != (1, 0x0800, 6, 4):
        return out.fail("arp", "arp-malformed", f"ARP for hardware {htype}/{hlen}, protocol {ptype:#06x}/{plen}")
    out.kind = {1: "arp-request", 2: "arp-reply"}.get(op, f"arp-op-{op}")
    sender_mac, sender_ip, target_ip = body[8:14], body[14:18], body[24:28]
    out.for_us = (op in (1, 2) and me.ipv4 != bytes(4) and target_ip == me.ipv4 and plausible_v4(sender_ip, me)
                  and not is_group(sender_mac) and sender_mac not in (me.mac, bytes(6)))
    out.arp_request_for_us = out.for_us and op == 1
    return out


def dissect_ipv4(p: bytes, me: Identity, out: Dissection) -> Dissection:
    if len(p) < 20:
        return out.fail("ip", "ipv4-malformed", f"an IPv4 header needs 20 bytes, {len(p)} there")
    version, ihl = p[0] >> 4, (p[0] & 0x0F) * 4
    if version != 4:
        return out.fail("ip", "ipv4-malformed", f"EtherType IPv4, version {version}")
    if ihl < 20 or ihl > len(p):
        return out.fail("ip", "ipv4-malformed", f"a header length of {ihl} bytes in {len(p)}")
    total = be16(p, 2)
    if total < ihl or total > len(p):
        return out.fail("ip", "ipv4-malformed", f"a total length of {total} with a {ihl}-byte header in {len(p)}")
    if ones_sum(p[:ihl]) != 0xFFFF:
        out.header_bad = True
        out.notes.append("IPv4 header checksum does not verify")
    src, dst, proto = p[12:16], p[16:20], p[9]
    out.for_us = me.ipv4 != bytes(
        4) and dst == me.ipv4 and plausible_v4(src, me)
    flags = be16(p, 6)
    if flags & 0x3FFF:   # more fragments, or an offset: nothing above IP before reassembly
        out.fragment = True
        out.kind = "ipv4-fragment-first" if flags & 0x1FFF == 0 else "ipv4-fragment-later"
        return out
    payload = p[ihl:total]
    pseudo = src + dst + bytes([0, proto]) + len(payload).to_bytes(2, "big")
    return dissect_l4(proto, payload, pseudo, False, out)


def dissect_ipv6(p: bytes, me: Identity, out: Dissection) -> Dissection:
    if len(p) < 40:
        return out.fail("ip", "ipv6-malformed", f"an IPv6 header needs 40 bytes, {len(p)} there")
    if p[0] >> 4 != 6:
        return out.fail("ip", "ipv6-malformed", f"EtherType IPv6, version {p[0] >> 4}")
    end = 40 + be16(p, 4)
    if end > len(p):
        return out.fail("ip", "ipv6-malformed", f"a payload length of {end - 40} in {len(p) - 40} bytes")
    src, dst = p[8:24], p[24:40]
    out.for_us = dst in me.v6_addresses() and plausible_v6(src, me)
    nh, at = p[6], 40
    while nh in SKIPPED_V6_HEADERS:
        if at + 2 > end or at + (p[at + 1] + 1) * 8 > end:
            return out.fail("ipext", "ipv6-malformed", f"extension header {nh} runs past the payload")
        nh, at = p[at], at + (p[at + 1] + 1) * 8
    if nh == 44:
        if at + 8 > end:
            return out.fail("ipext", "ipv6-malformed", "a fragment header cut short")
        out.fragment = True
        out.kind = "ipv6-fragment-first" if be16(
            p, at + 2) & 0xFFF8 == 0 else "ipv6-fragment-later"
        return out
    payload = p[at:end]
    pseudo = src + dst + len(payload).to_bytes(4, "big") + bytes([0, 0, 0, nh])
    return dissect_l4(nh, payload, pseudo, True, out)


def dissect_l4(proto: int, m: bytes, pseudo: bytes, v6: bool, out: Dissection) -> Dissection:
    family = "6" if v6 else ""
    if proto == (58 if v6 else 1):
        name = "icmpv6" if v6 else "icmp"
        if len(m) < (4 if v6 else 8):
            label = "ICMPv6" if v6 else "ICMP"
            return out.fail("transport", f"{name}-malformed", f"an {label} message of {len(m)} bytes")
        types = ICMPV6_TYPES if v6 else ICMP_TYPES
        out.kind = f"{name}-{types.get(m[0], f'type-{m[0]}')}"
        state = l4_checksum(pseudo, m, 2) if v6 else (
            "good" if ones_sum(m) == 0xFFFF else "bad")
        return l4_verdict(out, state)
    if proto == 2 and not v6:
        out.kind = "igmp"
        if len(m) < 8:
            return out.fail("transport", "igmp-malformed", f"an IGMP message of {len(m)} bytes")
        if ones_sum(m) != 0xFFFF:
            out.other_bad = True
            out.notes.append("IGMP checksum does not verify")
        return out
    if proto == 6:
        if len(m) < 20 or not 20 <= (m[12] >> 4) * 4 <= len(m):
            return out.fail("transport", f"tcp{family}-malformed", f"a TCP header that does not fit {len(m)} bytes")
        offset = (m[12] >> 4) * 4
        at = 20
        while at < offset and m[at] != 0:
            if m[at] == 1:
                at += 1
                continue
            if at + 1 >= offset or m[at + 1] < 2 or at + m[at + 1] > offset:
                return out.fail("transport", f"tcp{family}-malformed", f"TCP option {m[at]} overruns the header")
            at += m[at + 1]
        names = [n for bit, n in TCP_FLAGS if m[13] & bit]
        data = len(m) > offset
        if data and "psh" in names:
            # a data segment is named for its data; PSH merely ends it
            names.remove("psh")
        names.sort(key=lambda n: (n != "syn", n))
        out.kind = f"tcp{family}-" + \
            ("-".join(names) or "null") + ("-data" if data else "")
        return l4_verdict(out, l4_checksum(pseudo, m, 16))
    if proto == 17:
        if len(m) < 8 or not 8 <= be16(m, 4) <= len(m):
            return out.fail("transport", f"udp{family}-malformed", f"a UDP length that does not fit {len(m)} bytes")
        length = be16(m, 4)
        sport, dport = be16(m, 0), be16(m, 2)
        out.kind = f"udp{family}-" + \
            SERVICES.get(dport, SERVICES.get(sport, str(dport)))
        if be16(m, 6) == 0:
            if not v6:
                return out   # RFC 768: the sender computed none
            out.notes.append("UDP checksum 0, which IPv6 does not allow")
            out.l4_bad = True
            return out
        # The pseudo-header carries UDP's own length, and the checksum covers that much (RFC 768, RFC 8200 8.1).
        if v6:
            pseudo = pseudo[:32] + length.to_bytes(4, "big") + pseudo[36:]
        else:
            pseudo = pseudo[:10] + length.to_bytes(2, "big")
        return l4_verdict(out, l4_checksum(pseudo, m[:length], 6))
    out.kind = f"ipv{6 if v6 else 4}-proto-{proto}"
    return out


def l4_verdict(out: Dissection, state: str) -> Dissection:
    if state == "offload":
        out.notes.append(OFFLOADED)
    elif state == "bad":
        out.notes.append("L4 checksum does not verify")
    out.l4_bad = state != "good"
    return out


def destination(frame: bytes, base: Identity) -> Identity:
    """The host a frame was sent to, as far as it names one: for --adopt-destination."""
    me = Identity(base.mac, base.ipv4, base.ipv6)
    if len(frame) < 14:
        return me
    if not is_group(frame[:6]):
        me.mac = frame[:6]
    ethertype = be16(frame, 12)
    if ethertype == 0x0806 and len(frame) >= 42 and frame[14:20] == b"\x00\x01\x08\x00\x06\x04":
        target = frame[38:42]
        if target != bytes(4) and target[0] < 224:
            me.ipv4 = target
    elif ethertype == 0x0800 and len(frame) >= 34 and frame[14] >> 4 == 4:
        dst = frame[30:34]
        if dst != bytes(4) and dst[0] < 224:
            me.ipv4 = dst
    elif ethertype == 0x86DD and len(frame) >= 54 and frame[14] >> 4 == 6:
        dst = frame[38:54]
        if dst[0] != 0xFF and dst != bytes(16):
            me.ipv6 = dst
    return me


# --- cases ---------------------------------------------------------------------------------------------------------


def expectations(d: Dissection) -> tuple[bool, dict]:
    """(reachesTransport, expect) for a dissected frame - the rules in the module docstring."""
    expect: dict = {}
    if d.failure in ("eth", "ip") or (d.failure == "ipext" and d.for_us):
        expect["malformed"] = True
    elif d.failure is None:
        expect["malformed"] = False
    expect["repliesAtMost"] = 2
    if d.header_bad:
        expect["checksumError"] = True
    elif d.for_us and d.failure is None and not d.other_bad:
        expect["checksumError"] = d.l4_bad and not d.fragment
    if d.arp_request_for_us and d.failure is None:
        expect["replies"] = 1
        expect["reply"] = {"etherType": "0x0806", "arpOpcode": "2"}
    reaches = (d.for_us and d.failure is None and not d.fragment and not d.header_bad and not d.l4_bad
               and not d.other_bad)
    return reaches, expect


@dataclass
class Candidate:
    packet: Packet
    dissection: Dissection
    identity: Identity


def build_cases(packets: list[Packet], args, base: Identity, device: Identity,
                stats: collections.Counter) -> dict[str, list[dict]]:
    """{kind: [case, ...]} - the cases one capture yields."""
    by_kind: dict[str, list[Candidate]] = collections.defaultdict(list)
    seen: set[bytes] = set()
    for packet in packets:
        frame = packet.data
        if args.max_frame_bytes and len(frame) > args.max_frame_bytes:
            stats[f"longer than {args.max_frame_bytes} bytes"] += 1
            continue
        me = destination(frame, base) if args.adopt_destination else device
        if not args.adopt_destination and len(frame) >= 6 and not is_group(frame[:6]) and frame[:6] != me.mac:
            stats["unicast to another MAC"] += 1
            continue
        if frame in seen:
            stats["duplicate of an earlier frame"] += 1
            continue
        seen.add(frame)
        d = dissect(frame, me)
        if len(by_kind[d.kind]) >= args.per_kind:
            stats[f"beyond --per-kind {args.per_kind}"] += 1
            continue
        if packet.wire_length > len(frame):
            d.notes.insert(
                0, f"captured {len(frame)} of {packet.wire_length} bytes")
        by_kind[d.kind].append(Candidate(packet, d, me))

    if args.max_cases:
        # The first frame of every kind, in the order the kinds appeared, then the second of every kind, ...
        order = sorted(by_kind, key=lambda k: by_kind[k][0].packet.number)
        kept: dict[str, list[Candidate]] = collections.defaultdict(list)
        count, depth = 0, 0
        while count < args.max_cases and any(depth < len(by_kind[k]) for k in order):
            for kind in order:
                if depth < len(by_kind[kind]) and count < args.max_cases:
                    kept[kind].append(by_kind[kind][depth])
                    count += 1
            depth += 1
        dropped = sum(len(c) for c in by_kind.values()) - count
        if dropped:
            stats[f"beyond --max-cases {args.max_cases}"] += dropped
        by_kind = kept

    origin = args.capture.name + (f", {args.origin}" if args.origin else "")
    cases: dict[str, list[dict]] = {}
    number = 0
    for kind in sorted(by_kind):
        for candidate in by_kind[kind]:
            d = candidate.dissection
            reaches, expect = expectations(d)
            case = {
                "name": f"{args.prefix}{kind}-{number}",
                "description": f"{kind}, frame {candidate.packet.number} of the capture"
                + (f" ({'; '.join(d.notes)})" if d.notes else ""),
                "origin": origin,
            }
            block = candidate.identity.block(base)
            if block:
                case["device"] = block
            case["frame"] = candidate.packet.data.hex()
            case["reachesTransport"] = reaches
            case["expect"] = expect
            cases.setdefault(kind, []).append(case)
            number += 1
    return cases


# --- writing and checking ------------------------------------------------------------------------------------------

TEXT_FIELDS = ("description", "origin")


def existing_cases(directory: pathlib.Path) -> tuple[dict[str, tuple[str, dict]], list[str]]:
    """{name: (file, case)} of the case files directly in a set's directory, and the files that could not be read."""
    found: dict[str, tuple[str, dict]] = {}
    unreadable = []
    for path in sorted(directory.glob("*.json")) if directory.is_dir() else []:
        if path.name == "device.json":
            continue
        try:
            for case in load_cases(path):
                found[case.get("name", "")] = (path.name, case)
        except (ValueError, OSError) as error:
            unreadable.append(f"{path.name}: {error}")
    return found, unreadable


def check(generated: dict[str, list[dict]], directory: pathlib.Path) -> int:
    have, unreadable = existing_cases(directory)
    want = {case["name"]: (f"{kind}.json", case)
            for kind, cases in generated.items() for case in cases}
    differ, text = [], collections.defaultdict(list)
    for name, (file, case) in want.items():
        if name not in have:
            continue
        old_file, old = have[name]
        if old_file != file:
            differ.append(f"{name}: in {old_file}, generated into {file}")
        for key in sorted(set(case) | set(old), key=lambda k: list(case).index(k) if k in case else 99):
            if case.get(key) == old.get(key):
                continue
            if key in TEXT_FIELDS:
                text[key].append((name, old.get(key), case.get(key)))
            else:
                differ.append(f"{name}: {key}: {json.dumps(old.get(key))} in {old_file}, "
                              f"generated {json.dumps(case.get(key))}")
    missing = sorted(set(want) - set(have))
    extra = sorted(set(have) - set(want))
    for line in differ:
        print(f"  differs  {line}")
    for name in missing:
        print(
            f"  missing  {name} ({want[name][0]}): generated, not in {directory}")
    for name in extra:
        print(
            f"  extra    {name} ({have[name][0]}): in {directory}, not generated")
    for line in unreadable:
        print(f"  unreadable  {line}")
    for key, items in text.items():
        name, old, new = items[0]
        print(
            f"  text     {key} differs in {len(items)} case(s), e.g. {name}: {json.dumps(old)} -> {json.dumps(new)}")
    compared = len(set(want) & set(have))
    bad_names = {line.split(":")[0] for line in differ}
    print(f"{compared} cases compared: {compared - len(bad_names)} match in every derived field, {len(bad_names)} "
          f"differ; {len(missing)} missing, {len(extra)} extra; text differs in "
          f"{len({n for items in text.values() for n, _, _ in items})}")
    return 1 if differ or missing or extra or unreadable else 0


def write(generated: dict[str, list[dict]], directory: pathlib.Path, prune: bool) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    for kind, cases in generated.items():
        (directory /
         f"{kind}.json").write_text(json.dumps(cases, indent=2) + "\n")
    stale = sorted(p for p in directory.glob("*.json")
                   if p.name != "device.json" and p.stem not in generated)
    for path in stale:
        if prune:
            path.unlink()
            print(f"  removed {path.name}: not produced by this capture")
        else:
            print(
                f"  stale   {path.name}: not produced by this capture (--prune removes it)")


def plural(count: int, noun: str) -> str:
    return f"{count} {noun}" + ("" if count == 1 else "s")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("capture", type=pathlib.Path,
                        help="pcap or pcapng, Ethernet; gzip is fine")
    parser.add_argument("--prefix", default="",
                        help="prepended to every case name (`lan-`); a new set needs one")
    parser.add_argument("--output", type=pathlib.Path,
                        default=FRAMES / "captured", help="the set's directory")
    parser.add_argument("--origin", default="",
                        help="where the capture was taken, for the cases' `origin`")
    parser.add_argument("--check", action="store_true",
                        help="compare with --output instead of writing")
    parser.add_argument("--prune", action="store_true",
                        help="delete --output's case files this capture did not make")
    parser.add_argument("--per-kind", type=int, default=3,
                        metavar="N", help="frames kept per kind (default 3)")
    parser.add_argument("--max-cases", type=int, default=0,
                        metavar="N", help="at most N cases (0: no cap)")
    parser.add_argument("--max-frame-bytes", type=int, default=9018, metavar="N",
                        help="leave out longer frames (default 9018, a jumbo frame; 0: keep all)")
    parser.add_argument("--max-frames", type=int, default=0,
                        metavar="N", help="read at most N frames (0: all)")
    parser.add_argument("--frames", type=pathlib.Path,
                        default=FRAMES, help="the corpus, for its device.json")
    parser.add_argument(
        "--device-mac", help="the device the capture was taken from, if not device.json's")
    parser.add_argument("--device-ipv4")
    parser.add_argument("--device-ipv6")
    parser.add_argument("--adopt-destination", action="store_true",
                        help="each case's device is the host its frame was sent to (a capture from elsewhere)")
    parser.add_argument("--quiet", action="store_true",
                        help="only problems and the --check verdict")
    args = parser.parse_args()
    if args.per_kind < 1:
        parser.error("--per-kind must be at least 1")
    if args.adopt_destination and (args.device_mac or args.device_ipv4 or args.device_ipv6):
        parser.error(
            "--adopt-destination takes the device from each frame; drop --device-*")

    try:
        base = corpus_device(args.frames)
        device = Identity(parse_mac(args.device_mac) if args.device_mac else base.mac,
                          ipaddress.IPv4Address(
                              args.device_ipv4).packed if args.device_ipv4 else base.ipv4,
                          ipaddress.IPv6Address(args.device_ipv6).packed if args.device_ipv6 else base.ipv6)
    except (ValueError, KeyError, OSError) as error:
        print(f"{parser.prog}: {error}", file=sys.stderr)
        return 2

    notes: collections.Counter = collections.Counter()
    try:
        packets = read_capture(args.capture, args.max_frames, notes)
    except CaptureError as error:
        print(f"{args.capture}: {error}", file=sys.stderr)
        return 2
    stats: collections.Counter = collections.Counter()
    generated = build_cases(packets, args, base, device, stats)
    total = sum(len(c) for c in generated.values())

    if not args.quiet or notes:
        for note, count in sorted(notes.items()):
            print(f"  {note}" + (f" (x{count})" if count > 1 else ""))
    if not args.quiet:
        skipped = ", ".join(f"{count} {why}" for why,
                            count in sorted(stats.items()))
        print(f"{args.capture.name}: {plural(len(packets), 'Ethernet frame')}, {plural(total, 'case')} of "
              f"{plural(len(generated), 'kind')}"
              + (f" ({skipped} left out)" if skipped else "")
              + (" - checking " if args.check else " -> ") + str(args.output))
    if args.check:
        return check(generated, args.output)
    if total:
        write(generated, args.output, args.prune)
    return 0


if __name__ == "__main__":
    sys.exit(main())
