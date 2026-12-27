#!/usr/bin/env python3
"""Seed the frame-shaped fuzz targets' working corpora from the frame corpus (test/net/frames).

    tools/net_frames_to_fuzz_corpus.py                    # the committed cases -> test/net_fuzz/corpus/<target>/
    tools/net_frames_to_fuzz_corpus.py --with-external    # and frames/external/, once fetched
    tools/net_frames_to_fuzz_corpus.py --targets fuzz_icmp --output DIR

Every case becomes one input in the format fuzz_frame, fuzz_icmp and fuzz_ipv6 read: each frame preceded by its
length in two big-endian bytes, the case's `setup.before` frames first and its `frame` last, so a case that needs
state (a neighbour entry, a first fragment) brings it along. Which target gets which case:

    fuzz_frame   every case
    fuzz_icmp    a case with an ICMP or ICMPv6 message among its frames
    fuzz_ipv6    a case with an IPv6 frame among its frames

The targets play a frame that is already IPv4 or IPv6 unchanged, to a stack with device.json's addresses
(HostEnvironment.hpp, CorpusLink). A case with a `device` block of its own (the loopback set, every external case)
was addressed to somebody else and mostly stops at the address checks there; it is written anyway, and counted.

A file is named by the SHA-1 of its content, as libFuzzer names its own, so a rerun adds nothing twice and nothing a
fuzzing run wrote is touched. The corpora are gitignored working directories: folding them into the committed seeds
is test/net_fuzz/make_seeds.sh's job (-merge=1 keeps only what adds coverage). Python 3 standard library only.
"""

from __future__ import annotations

import argparse
import collections
import hashlib
import json
import pathlib
import re
import struct
import sys

REPO = pathlib.Path(__file__).resolve().parent.parent
FRAMES = REPO / "test" / "net" / "frames"
CORPUS = REPO / "test" / "net_fuzz" / "corpus"
TARGETS = ("fuzz_frame", "fuzz_icmp", "fuzz_ipv6")
# What FrameCases.hpp's parseHex skips between hex digits.
SEPARATORS = re.compile(r"[ :\-\n\r\t,]")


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


def unhex(text: str) -> bytes:
    return bytes.fromhex(SEPARATORS.sub("", text))


def carries(frame: bytes) -> set[str]:
    """Which of the targets' protocols a frame is: 'ipv6', 'icmp' (ICMP or ICMPv6)."""
    if len(frame) < 14:
        return set()
    ethertype = (frame[12] << 8) | frame[13]
    p = frame[14:]
    if ethertype == 0x0800 and len(p) >= 20 and p[9] == 1:
        return {"icmp"}
    if ethertype != 0x86DD:
        return set()
    found = {"ipv6"}
    if len(p) >= 40:
        nh, at = p[6], 40
        # the extension headers, the fragment header too
        while nh in (0, 43, 60, 44) and at + 2 <= len(p):
            nh, at = p[at], at + (8 if nh == 44 else (p[at + 1] + 1) * 8)
        if nh == 58:
            found.add("icmp")
    return found


def framed(frames: list[bytes]) -> bytes:
    return b"".join(struct.pack("!H", len(f)) + f for f in frames)


def load(frames_dir: pathlib.Path, with_external: bool, problems: list[str]) -> list[tuple[str, dict]]:
    found = []
    for path in sorted(frames_dir.rglob("*.json")):
        relative = path.relative_to(frames_dir)
        if path.name == "device.json" or (relative.parts[0] == "external" and not with_external):
            continue
        try:
            data = json.loads(strip_json_comments(path.read_text()))
        except (ValueError, OSError) as error:
            problems.append(f"{relative}: {error}")
            continue
        for case in [data] if isinstance(data, dict) else data:
            found.append((str(relative), case))
    return found


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--frames", type=pathlib.Path,
                        default=FRAMES, help="the frame corpus")
    parser.add_argument("--output", type=pathlib.Path,
                        default=CORPUS, help="corpus/<target>/ go here")
    parser.add_argument("--targets", default=",".join(TARGETS),
                        help="comma-separated, of " + ", ".join(TARGETS))
    parser.add_argument("--with-external", action="store_true",
                        help="also frames/external/ (gitignored)")
    args = parser.parse_args()
    targets = [t for t in args.targets.split(",") if t]
    unknown = sorted(set(targets) - set(TARGETS))
    if unknown:
        parser.error(f"no such target: {', '.join(unknown)}")

    problems: list[str] = []
    cases = load(args.frames, args.with_external, problems)
    inputs: dict[str, dict[str, bytes]] = {t: {} for t in targets}
    foreign = collections.Counter()
    too_long = 0
    for source, case in cases:
        name = case.get("name", "?")
        try:
            frames = [unhex(f) for f in (case.get("setup") or {}).get(
                "before") or []] + [unhex(case["frame"])]
        except (KeyError, TypeError, ValueError):
            problems.append(f"{source}: {name} has no readable frame")
            continue
        if any(len(f) > 0xFFFF for f in frames):
            too_long += 1   # a jumbogram or BIG TCP frame: the input format cannot say its length
            continue
        data = framed(frames)
        kinds = set().union(*(carries(f) for f in frames))
        wanted = {"fuzz_frame"} | ({"fuzz_icmp"} if "icmp" in kinds else set()) \
            | ({"fuzz_ipv6"} if "ipv6" in kinds else set())
        for target in wanted & set(targets):
            inputs[target][hashlib.sha1(data).hexdigest()] = data
            if case.get("device"):
                foreign[target] += 1

    for target in targets:
        directory = args.output / target
        directory.mkdir(parents=True, exist_ok=True)
        new = 0
        for digest, data in sorted(inputs[target].items()):
            path = directory / digest
            if not path.exists():
                path.write_bytes(data)
                new += 1
        print(f"{target:<11} {len(inputs[target]):5d} inputs ({new} new, {foreign[target]} addressed to a device of "
              f"their own) -> {directory}")
    for problem in problems:
        print(f"  skipped {problem}", file=sys.stderr)
    print(f"{len(cases)} cases from {args.frames}" + ("" if args.with_external else " (without external/)")
          + (f"; {too_long} left out, a frame longer than a 2-byte length can say" if too_long else ""))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
