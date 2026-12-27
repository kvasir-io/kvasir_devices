#!/usr/bin/env python3
"""The CYW43 radio's networks as the flash cell a firmware reads them from (Cyw43StoredNetworks.hpp).

    tools/cyw43_networks.py check --wifi-credentials FILE              # is the file usable; says what is set
    tools/cyw43_networks.py hex --wifi-credentials FILE --out PATH     # the cell's sectors as an Intel hex, to flash
    tools/cyw43_networks.py region --wifi-credentials FILE --out PATH  # the same sectors as raw bytes
    tools/cyw43_networks.py --self-test [--reader PROGRAM]

A board that is on no network yet gets one this way: its flash is written through a debug probe, once. A flash of the
firmware leaves the sectors alone where the flasher erases only what it writes; a chip erase takes them with it.

THE FILE: mode 600 (one that group or others can read is refused), KEY=value lines; the value is everything after the
first '=' up to the end of the line, taken as it is (no quotes, no escapes). Blank lines and lines that start with '#'
are skipped, any other line is refused. The keys, each with any prefix a project gives its own (MYBOARD_WIFI_SSID):

    WIFI_SSID=<the network the radio joins as a station>
    WIFI_PASSPHRASE=<its passphrase; empty or left out: an open network>
    AP_SSID=<the network the radio serves as an access point>
    AP_PASSPHRASE=<its passphrase: required, an open access point is refused>

A role without an SSID is left out. Nothing here prints a value, its length or its hex: what is there is said as "set"
/ "not set", and an error names the field or the line's number. The output is written mode 600 and holds the values in
the clear (a flash cell is no secret store): delete it after the flash.

--reader PROGRAM: test_cyw43_stored_networks, given a cell this wrote from made-up networks, must load them.
"""

import argparse
import contextlib
import io
import os
import re
import stat
import struct
import subprocess
import sys
import tempfile
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
HEADER = os.path.join(HERE, "..", "src", "kvasir", "Net",
                      "drivers", "Cyw43", "Cyw43StoredNetworks.hpp")

# The cell (the SDK's kvasir/Runtime/CellStore.hpp): +0 magic 'KCEL', +4 sequence, +8 length, +12 CRC-32/ISO-HDLC over
# bytes 0..11 and the payload, +16 the payload; rounded up to the flash's 256-byte page.
CELL_MAGIC = 0x4C45434B
HEADER_BYTES = 16
PAGE_BYTES = 256
SECTOR_BYTES = 4096
# Cyw43StoredNetworks.hpp: flashOffset, flashSectors, StoredNetwork's layout. The self-test reads them out of it.
FLASH_OFFSET = 0x1FB000
FLASH_SECTORS = 2
XIP_BASE = 0x10000000
SSID_BYTES = 32
PASSPHRASE_BYTES = 64
NETWORK_BYTES = SSID_BYTES + PASSPHRASE_BYTES + 2
STORED_BYTES = 2 * NETWORK_BYTES

KEYS = {
    "WIFI_SSID": ("station", "ssid"),
    "WIFI_PASSPHRASE": ("station", "passphrase"),
    "AP_SSID": ("access point", "ssid"),
    "AP_PASSPHRASE": ("access point", "passphrase"),
}
ROLES = ("station", "access point")
KEY_LINE = re.compile(r"^([A-Z0-9_]+)=(.*)$")
KNOWN_KEY = re.compile(r"^(?:[A-Z0-9_]*_)?(" + "|".join(KEYS) + r")$")


class CredentialsError(Exception):
    """The file cannot be used. The message names a field, a line's number or the file, never a value."""


def check_network(role, ssid, passphrase):
    """What no cell may hold, on octets: None, or the reason without a value."""
    if not ssid:
        return f"{role}: a passphrase without an SSID"
    if len(ssid) > SSID_BYTES:
        return f"{role}: the SSID exceeds {SSID_BYTES} octets"
    if len(passphrase) > PASSPHRASE_BYTES:
        return f"{role}: the passphrase exceeds {PASSPHRASE_BYTES} characters"
    if role == "access point" and not passphrase:
        return f"{role}: it needs a passphrase, an open one is not served"
    if passphrase and len(passphrase) < 8:
        return f"{role}: the passphrase is under 8 characters"
    return None


def read_private(path):
    """The bytes of a regular file of this user that nobody else can read. Raises CredentialsError."""
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
    except OSError as e:
        raise CredentialsError(
            f"{path}: cannot open it ({e.strerror})") from None
    with os.fdopen(fd, "rb") as f:
        st = os.fstat(f.fileno())
        if not stat.S_ISREG(st.st_mode):
            raise CredentialsError(f"{path}: not a regular file")
        if st.st_mode & 0o077:
            raise CredentialsError(f"{path}: mode {stat.S_IMODE(st.st_mode):o} - group or others can use it; "
                                   f"chmod 600 it")
        if st.st_uid != os.getuid():
            raise CredentialsError(f"{path}: not owned by this user")
        return f.read()


def read_credentials(path):
    """{"station": (ssid, passphrase) or None, "access point": ...}, as bytes. Raises CredentialsError."""
    try:
        text = read_private(path).decode("utf-8")
    except UnicodeDecodeError:
        # not the codec's message: it names the octet and where it is
        raise CredentialsError(f"{path}: not UTF-8") from None
    found = {role: {} for role in ROLES}
    for number, line in enumerate(text.split("\n"), start=1):
        line = line.removesuffix("\r")
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        m = KEY_LINE.match(line)
        if not m:
            # its number only: the line may be a value
            raise CredentialsError(f"{path}: line {number} is not KEY=value")
        known = KNOWN_KEY.match(m.group(1))
        if not known:
            continue
        role, field = KEYS[known.group(1)]
        if field in found[role]:
            raise CredentialsError(
                f"{path}: line {number} gives the {role}'s {field} a second time")
        found[role][field] = m.group(2).encode("utf-8")
    out = {}
    for role in ROLES:
        ssid = found[role].get("ssid", b"")
        passphrase = found[role].get("passphrase", b"")
        if not ssid and not passphrase:
            out[role] = None
            continue
        why = check_network(role, ssid, passphrase)
        if why:
            raise CredentialsError(f"{path}: {why}")
        out[role] = (ssid, passphrase)
    if all(net is None for net in out.values()):
        raise CredentialsError(
            f"{path}: no network in it (WIFI_SSID=... or AP_SSID=..., a prefix before either)")
    return out


def describe(creds):
    """What is set, never what it is."""
    def one(role):
        net = creds[role]
        if net is None:
            return f"{role} not set"
        return f"{role} set, " + ("with a passphrase" if net[1] else "open")
    return "; ".join(one(role) for role in ROLES)


def network_bytes(net):
    ssid, passphrase = net if net is not None else (b"", b"")
    return (ssid.ljust(SSID_BYTES, b"\0") + passphrase.ljust(PASSPHRASE_BYTES, b"\0")
            + bytes([len(ssid), len(passphrase)]))


def cell(data, sequence=1):
    """One CellStore cell that holds `data`: whole pages, the rest 0xFF."""
    head = struct.pack("<III", CELL_MAGIC, sequence, len(data))
    raw = head + struct.pack("<I", zlib.crc32(head + data)) + data
    size = -(-len(raw) // PAGE_BYTES) * PAGE_BYTES
    return raw.ljust(size, b"\xff")


def region(creds):
    """The store's two sectors: the cell first, everything else erased - no older cell is left to win."""
    data = cell(b"".join(network_bytes(creds[role]) for role in ROLES))
    return data.ljust(FLASH_SECTORS * SECTOR_BYTES, b"\xff")


def intel_hex(data, base):
    """`data` at the address `base` as Intel hex, every byte of it - the erased ones too, so that a flash writes the
    whole region."""
    def record(kind, address, payload):
        body = bytes([len(payload), (address >> 8) & 0xFF,
                     address & 0xFF, kind]) + payload
        return ":" + (body + bytes([-sum(body) & 0xFF])).hex().upper()

    lines = []
    high = None
    for at in range(0, len(data), 16):
        address = base + at
        if address >> 16 != high:
            high = address >> 16
            lines.append(record(4, 0, high.to_bytes(2, "big")))
        lines.append(record(0, address & 0xFFFF, data[at:at + 16]))
    lines.append(record(1, 0, b""))
    return "\n".join(lines) + "\n"


def region_hex(creds):
    """What `hex` writes, as bytes."""
    return intel_hex(region(creds), XIP_BASE + FLASH_OFFSET).encode()


def write_private(path, data):
    """`data` into `path`, mode 600 from its first byte."""
    directory = os.path.dirname(os.path.abspath(path))
    fd, tmp = tempfile.mkstemp(dir=directory, prefix=".cyw43_networks.")
    try:
        with os.fdopen(fd, "wb") as f:   # mkstemp makes it mode 600
            f.write(data)
        os.replace(tmp, path)
    except BaseException:
        os.unlink(tmp)
        raise


def _self_test(reader):
    failures = []

    def expect(ok, what):
        if not ok:
            failures.append(what)

    # the numbers against the header they come from
    with open(HEADER, encoding="utf-8") as f:
        header = f.read()

    def constant(pattern):
        m = re.search(pattern, header)
        return int(m.group(1).replace("'", ""), 0) if m else None

    expect(constant(r"flashOffset\s*=\s*([0-9A-Fa-fx']+)U;")
           == FLASH_OFFSET, "flashOffset")
    expect(constant(r"flashSectors\s*=\s*(\d+);")
           == FLASH_SECTORS, "flashSectors")
    expect(constant(r"std::array<char, (\d+)>\s+ssid")
           == SSID_BYTES, "the SSID's size")
    expect(constant(r"std::array<char, (\d+)>\s+passphrase")
           == PASSPHRASE_BYTES, "the passphrase's size")
    expect(constant(r"sizeof\(StoredNetworks\) == (\d+)")
           == STORED_BYTES, "sizeof(StoredNetworks)")

    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "made_up.conf")

        def refused(content, needle, mode=0o600):
            """The file is refused for that reason, and neither a value nor a line of it is in the message."""
            with open(path, "wb") as f:
                f.write(content)
            os.chmod(path, mode)
            try:
                read_credentials(path)
            except CredentialsError as e:
                return needle in str(e) and "secret" not in str(e)
            return False

        write_private(path, b'# made up\nX_WIFI_SSID=a "b" c\nX_WIFI_PASSPHRASE=\n\nAP_SSID=ap\n'
                            b'AP_PASSPHRASE=1234=5678\r\nOTHER=x\nNOWIFI_SSID=y\n')
        expect(os.stat(path).st_mode & 0o777 == 0o600,
               "write_private makes mode 600")
        creds = read_credentials(path)
        expect(creds == {"station": (b'a "b" c', b""), "access point": (b"ap", b"1234=5678")},
               "the KEY=value lines parse, with a prefix and without, ended by LF or CRLF, a value taken as it is")
        expect(describe(creds) == "station set, open; access point set, with a passphrase",
               "what is set is said")

        for content, needle in (
                (b"AP_SSID=secret\n", "needs a passphrase"),
                (b"WIFI_SSID=secret\nWIFI_PASSPHRASE=secret\n", "under 8"),
                (b"WIFI_SSID=" + b"secret" * 6 + b"\n", "exceeds 32"),
                (b"WIFI_SSID=n\nWIFI_PASSPHRASE=" +
                 b"secret" * 11 + b"\n", "exceeds 64"),
                (b"WIFI_PASSPHRASE=secret12\n", "without an SSID"),
                (b"# nothing\n", "no network"),
                (b"WIFI_SSID=n\nsecret12\n", "line 2 is not KEY=value"),
                (b"A_WIFI_SSID=secret1\nB_WIFI_SSID=secret2\n",
                 "line 2 gives the station's ssid a second time"),
                (b"WIFI_SSID=n\nWIFI_PASSPHRASE=secret12\xff\n", "not UTF-8")):
            expect(refused(content, needle),
                   f"refused, no value named: {needle}")
        expect(refused(b"WIFI_SSID=secret\n", "chmod 600", 0o640),
               "a file others can use is refused")
        link = os.path.join(d, "link.conf")
        os.symlink(path, link)
        try:
            read_credentials(link)
            expect(False, "a link is refused")
        except CredentialsError as e:
            expect("cannot open" in str(e), "a link is refused, and said")

        # every command as it is called: its output mode 600, and nothing it says is a value, its hex or its length
        write_private(
            path, b"WIFI_SSID=secret\nWIFI_PASSPHRASE=secret-passphrase\n")
        out = os.path.join(d, "out")
        for command in ("check", "hex", "region"):
            said = io.StringIO()
            with contextlib.redirect_stdout(said), contextlib.redirect_stderr(said):
                code = main([command, "--wifi-credentials", path] +
                            ([] if command == "check" else ["--out", out]))
            text = said.getvalue().replace(d, "")
            expect(code == 0 and "station set, with a passphrase; access point not set" in text,
                   f"{command}: what is set is said")
            expect("secret" not in text and b"secret".hex() not in text.lower() and "17" not in text,
                   f"{command}: no value said")
            if command != "check":
                expect(os.stat(out).st_mode & 0o777 == 0o600,
                       f"{command}: its output is mode 600")

        # the cell, by CellStore's layout
        data = network_bytes(creds["station"]) + \
            network_bytes(creds["access point"])
        r = region(creds)
        magic, sequence, length, crc = struct.unpack_from("<IIII", r)
        expect((magic, sequence, length) ==
               (CELL_MAGIC, 1, STORED_BYTES), "the cell's header")
        expect(crc == zlib.crc32(r[:12] + data), "the cell's CRC")
        expect(r[HEADER_BYTES:HEADER_BYTES + STORED_BYTES]
               == data, "the cell's payload")
        expect(data[96:98] == bytes([7, 0]) and data[98:100] == b"ap" and data[194:196] == bytes([2, 9]),
               "the lengths behind each network")
        rest = r[HEADER_BYTES + STORED_BYTES:]
        expect(len(r) == 8192 and rest == b"\xff" *
               len(rest), "one cell, the rest erased")

        # the hex, read back by its records
        lines = region_hex(creds).decode().splitlines()
        expect(lines[0] == ":02000004101FCB" and lines[-1]
               == ":00000001FF", "the hex's first and last record")
        records = [bytes.fromhex(line[1:]) for line in lines]
        expect(all(sum(rec) & 0xFF == 0 for rec in records),
               "every record's checksum")
        expect(b"".join(rec[4:-1] for rec in records if rec[3] == 0) == r
               and records[1][1:3] == b"\xb0\x00", "the hex holds the region at its address")

        # a cell from made-up networks, read by the C++ that defines it
        if reader:
            write_private(path, b"WIFI_SSID=example net\nWIFI_PASSPHRASE=example-passphrase\n"
                                b"AP_SSID=example ap\nAP_PASSPHRASE=example-ap-passphrase\n")
            cell_file = os.path.join(d, "region.bin")
            write_private(cell_file, region(read_credentials(path)))
            expect(subprocess.run([reader, cell_file]).returncode ==
                   0, f"{os.path.basename(reader)} loads the cell")

    for f in failures:
        print(f"cyw43_networks: FAILED {f}")
    print(
        f"cyw43_networks: {'FAILED' if failures else 'ok'} (self-test{', with the reader' if reader else ''})")
    return 1 if failures else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--reader", metavar="PROGRAM",
                        help="--self-test: the program that loads a cell")
    sub = parser.add_subparsers(dest="command")
    for name in ("check", "hex", "region"):
        p = sub.add_parser(name)
        p.add_argument("--wifi-credentials", required=True,
                       metavar="FILE", help="mode 600, KEY=value lines")
        if name != "check":
            p.add_argument("--out", required=True, metavar="PATH",
                           help="written mode 600; delete it after the flash")
    args = parser.parse_args(argv)
    if args.self_test:
        return _self_test(args.reader)
    if args.command is None:
        parser.error("a command, or --self-test")
    try:
        creds = read_credentials(args.wifi_credentials)
    except CredentialsError as e:
        print(f"wifi credentials: {e}", file=sys.stderr)
        return 2
    if args.command == "check":
        print(f"{args.wifi_credentials}: {describe(creds)}")
        return 0
    write_private(args.out, region_hex(creds)
                  if args.command == "hex" else region(creds))
    print(f"{args.out}: {describe(creds)} (flash 0x{FLASH_OFFSET:06X}..0x{FLASH_OFFSET + 8191:06X}, "
          f"mode 600 - delete it after use)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
