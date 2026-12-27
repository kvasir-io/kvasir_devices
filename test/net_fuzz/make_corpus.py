#!/usr/bin/env python3
"""Seed corpora for the fuzz targets.

A coverage-guided fuzzer finds structure on its own eventually, but seeding it
with well-formed packets means it starts *past* the header checks and spends
its time on the interesting logic - reassembly, option walking, TCP state -
instead of rediscovering that an Ethernet frame starts with a MAC address.
"""
import pathlib
import struct

HERE = pathlib.Path(__file__).parent
DEV_MAC = bytes.fromhex("020000000001")   # matches FuzzConfig::mac()
PEER_MAC = bytes.fromhex("020000000002")
DEV_IP = bytes([192, 0, 2, 50])
PEER_IP = bytes([192, 0, 2, 60])


def checksum(data):
    if len(data) % 2:
        data += b"\0"
    total = 0
    for i in range(0, len(data), 2):
        total += (data[i] << 8) + data[i + 1]
    total = (total >> 16) + (total & 0xFFFF)
    total += total >> 16
    return ~total & 0xFFFF


def eth(payload, ethertype=0x0800, dst=DEV_MAC):
    return dst + PEER_MAC + struct.pack("!H", ethertype) + payload


def ipv4(payload, proto, *, frag_off=0, src=PEER_IP, dst=DEV_IP):
    hdr = struct.pack("!BBHHHBBH", 0x45, 0, 20 + len(payload),
                      0x1234, frag_off, 64, proto, 0)
    hdr += src + dst
    return hdr[:10] + struct.pack("!H", checksum(hdr)) + hdr[12:] + payload


def udp(payload, sport=5000, dport=9000):
    return struct.pack("!HHHH", sport, dport, 8 + len(payload), 0) + payload


def tcp(flags, *, sport=5000, dport=8080, seq=1000, ack=0, payload=b""):
    return struct.pack("!HHIIHHHH", sport, dport, seq, ack, 0x5000 | flags, 4096, 0, 0) + payload


def framed(*frames):
    """Length-prefixed concatenation, the format fuzz_frame.cpp expects."""
    out = b""
    for f in frames:
        out += struct.pack("!H", len(f)) + f
    return out


def arp_request():
    body = struct.pack("!HHBBH", 1, 0x0800, 6, 4, 1)
    body += PEER_MAC + PEER_IP + b"\0" * 6 + DEV_IP
    return eth(body, ethertype=0x0806, dst=b"\xff" * 6)


def icmp_echo():
    body = struct.pack("!BBHHH", 8, 0, 0, 1, 1) + b"ping-payload"
    body = body[:2] + struct.pack("!H", checksum(body)) + body[4:]
    return eth(ipv4(body, 1))


def dns_name(text):
    out = b""
    for label in text.split("."):
        out += bytes([len(label)]) + label.encode()
    return out + b"\0"


def dns_rr(owner, rtype, ttl, rdata):
    return dns_name(owner) + struct.pack("!HHIH", rtype, 1, ttl, len(rdata)) + rdata


def dns_soa(ttl, minimum, owner="test"):
    # RFC 1035 section 3.3.13: MNAME, RNAME, SERIAL, REFRESH, RETRY, EXPIRE, MINIMUM
    rdata = dns_name("ns1.test") + dns_name("hostmaster.test") + \
        struct.pack("!IIIII", 1, 7200, 3600, 1209600, minimum)
    return dns_rr(owner, 6, ttl, rdata)


def dns_reply(flags, answers=(), authority=(), qname="example.test", qtype=1):
    """A reply to fuzz_dns's question (its id is spliced over the first two bytes)."""
    head = struct.pack("!HHHHHH", 0, flags, 1, len(answers), len(authority), 0)
    return head + dns_name(qname) + struct.pack("!HH", qtype, 1) + b"".join(answers) + b"".join(authority)


def line_server_script(mode, kind, *ops):
    """fuzz_line_server's script: mode (bit 0 LineReader, bit 1 token), the first peer's kind, then ops - an int op
    byte, or (op, bytes) for a data segment."""
    out = bytes([mode, kind])
    for op in ops:
        if isinstance(op, tuple):
            out += bytes([op[0], len(op[1])]) + op[1]
        else:
            out += bytes([op])
    return out


def write(target, name, data):
    d = HERE / "corpus" / target
    d.mkdir(parents=True, exist_ok=True)
    (d / name).write_bytes(data)


def main():
    # --- whole-stack frames -------------------------------------------------
    write("fuzz_frame", "arp_request", framed(arp_request()))
    write("fuzz_frame", "icmp_echo", framed(icmp_echo()))
    write("fuzz_frame", "udp_echo", framed(eth(ipv4(udp(b"hello"), 17))))
    write("fuzz_frame", "tcp_syn", framed(eth(ipv4(tcp(0x02), 6))))
    # a full handshake plus data, so the fuzzer starts from an open connection
    write("fuzz_frame", "tcp_session",
          framed(eth(ipv4(tcp(0x02), 6)),
                 eth(ipv4(tcp(0x10, seq=1001, ack=1), 6)),
                 eth(ipv4(tcp(0x18, seq=1001, ack=1, payload=b"data"), 6)),
                 eth(ipv4(tcp(0x11, seq=1005, ack=1), 6))))
    # a fragment train: first fragment (MF) then the tail
    big = udp(b"F" * 1400)
    write("fuzz_frame", "fragments",
          framed(eth(ipv4(big[:1400], 17, frag_off=0x2000)),
                 eth(ipv4(big[1400:], 17, frag_off=175))))
    write("fuzz_frame", "ipv6_ns",
          framed(eth(struct.pack("!IHBB", 0x60000000, 32, 58, 255)
                     + b"\xfe\x80" + b"\0" * 13 + b"\x02"
                     + b"\xfe\x80" + b"\0" * 13 + b"\x01"
                     + struct.pack("!BBHI", 135, 0, 0, 0) + b"\0" * 16,
                     ethertype=0x86DD)))

    # --- TLV / DHCP ---------------------------------------------------------
    v4_opts = bytes([53, 1, 2,          # message type: offer
                     1, 4, 255, 255, 255, 0,   # subnet mask
                     3, 4, 192, 0, 2, 1,     # router
                     51, 4, 0, 0, 14, 16,      # lease time
                     54, 4, 192, 0, 2, 1,    # server id
                     255])
    write("fuzz_tlv", "dhcpv4_options", v4_opts)
    write("fuzz_tlv", "dhcpv6_options",
          struct.pack("!HH", 1, 6) +
          b"\x00\x03\x00\x01\x02\x03"      # client id
          + struct.pack("!HH", 3, 12) + b"\0" * 12)                    # IA_NA

    bootp = bytes([2, 1, 6, 0]) + struct.pack("!I", 0x11223344) + b"\0" * 4
    bootp += b"\0" * 4 + DEV_IP + b"\0" * 8 + PEER_MAC + b"\0" * 10
    bootp += b"\0" * 192 + struct.pack("<I", 0x63538263) + v4_opts
    write("fuzz_dhcp", "dhcp_offer", bootp)
    write("fuzz_dhcp", "options_only", v4_opts)

    # --- DNS replies: the negative answers RFC 2308 has a resolver cache, a referral, a truncated reply ----------
    a_record = dns_rr("example.test", 1, 300, bytes([198, 51, 100, 7]))
    write("fuzz_dns", "nxdomain_soa", dns_reply(
        0x8183, authority=[dns_soa(600, 60)]))
    write("fuzz_dns", "nxdomain_no_soa", dns_reply(0x8183))
    write("fuzz_dns", "nxdomain_behind_cname",
          dns_reply(0x8183, answers=[dns_rr("example.test", 5, 300, dns_name("gone.test"))],
                    authority=[dns_soa(600, 600)]))
    write("fuzz_dns", "nodata_soa", dns_reply(
        0x8180, authority=[dns_soa(30, 600)]))
    write("fuzz_dns", "referral", dns_reply(0x8180, authority=[
          dns_rr("test", 2, 600, dns_name("ns1.test"))]))
    write("fuzz_dns", "truncated", dns_reply(0x8380, answers=[a_record]))

    # --- the admin port: op = (arg << 3) | kind; 0 data, 1 time, 2 ack, 3 fin, 4 rst, 5 connect, 6 passes,
    # 7 the token line and `ping` -------------------------------------------------------------------------------------
    passes = (3 << 3) | 6
    write("fuzz_line_server", "ping", line_server_script(
        0, 0, (0, b"ping\n"), passes, 2, passes))
    write("fuzz_line_server", "echo_split",
          line_server_script(0, 0, (0, b"ec"), passes, (0, b"ho a  b c\r\n"), passes, 2, passes))
    write("fuzz_line_server", "big", line_server_script(
        0, 0, (0, b"big\n"), passes, 2, passes, 2, passes, 2))
    write("fuzz_line_server", "usage", line_server_script(
        0, 1, (0, b"bogus\n"), passes, 2))
    write("fuzz_line_server", "token_ping",
          line_server_script(2, 0, 7, passes, 2, passes))
    write("fuzz_line_server", "token_split",
          line_server_script(2, 3, (0, b"\nk3\r"), passes, (0, b"\necho x\n"), passes, 2))
    write("fuzz_line_server", "token_wrong",
          line_server_script(2, 0, (0, b"k4\nping\n"), passes))
    write("fuzz_line_server", "outside", line_server_script(
        0, 2, (0, b"ping\n"), passes, 5, (8, b"ping\n"), passes))
    write("fuzz_line_server", "pause_then_fin",
          line_server_script(0, 0, (0, b"pause\n"), passes, 2, 5, (8, b"ping\n"), (3 << 3) | 1, passes, 3 | 8))
    # One session after another in the same instant, each reset by its peer once admitted: past
    # Traits::adminSessionRate (10 a second) the next is refused.
    write("fuzz_line_server", "many_sessions",
          line_server_script(0, 0, *[op for i in range(13) for op in (passes, (i << 3) | 4, passes, 5)]))
    write("fuzz_line_server", "empty_lines",
          line_server_script(2, 0, (0, b"\n" * 47), passes))
    write("fuzz_line_server", "line_reader", bytes(
        [1, 3, 1, 5, 0]) + b"ab\r\ncd\nef\r\n0123456789abcdefXYZ\r")

    for target in ("fuzz_frame", "fuzz_tlv", "fuzz_dhcp", "fuzz_dns", "fuzz_line_server"):
        n = len(list((HERE / "corpus" / target).iterdir()))
        print(f"{target}: {n} seeds")


if __name__ == "__main__":
    main()
