#!/usr/bin/env python3
"""The CYW43439's firmware, CLM and NVRAM images as C++ headers, from the vendor's C headers.

The blobs are vendor data that runs on the WLAN chip (downloaded into its RAM at power-up), distributed with the
cyw43-driver (https://github.com/georgerobotics/cyw43-driver, firmware/), under its licence (LICENSE.RP there: use
and redistribution only with Raspberry Pi semiconductor devices, the copyright notice kept; docs/Net/NOTICE.md). They
are not part of this repository: cmake/cyw43_firmware.cmake fetches the driver at a pinned tag and runs this script
at configure time into the build tree.

    cyw43_blob_to_header.py --firmware <w43439A0_7_95_49_00_combined.h> --nvram <wifi_nvram_43439.h> --out <dir>
    cyw43_blob_to_header.py ... --check <dir>     # exit 1 when <dir>'s headers hold other words than the inputs

Output: <dir>/kvasir_cyw43_firmware/Cyw43CombinedImage.hpp and Cyw43NvramImage.hpp, namespace Kvasir::CYW43::Blobs:
the bytes as `constexpr std::array<std::uint32_t, N>`, packed low byte first - on a little-endian part the object
representation of the array is the image the chip expects, byte for byte, and a word array is 4-aligned by what it
is, without an alignment attribute or the vendor headers' macros.
"""
import argparse
import re
import sys
from pathlib import Path

HEX_BYTE = re.compile(r"0x([0-9a-fA-F]{1,2})\b")
DEFINE = re.compile(
    r"#define\s+(CYW43_WIFI_FW_LEN|CYW43_CLM_LEN)\s+\(?(\d+)\)?\s*(?://\s*(.*))?")
STRING = re.compile(r'"((?:[^"\\]|\\.)*)"')

HEADER = """#pragma once
// GENERATED FILE - DO NOT EDIT (Kvasir_devices tools/cyw43_blob_to_header.py, cmake/cyw43_firmware.cmake).
//
// {what}
//
// From {source} of the cyw43-driver (firmware/), under its licence: use and redistribution only with
// Raspberry Pi semiconductor devices, the copyright notice kept (kvasir_devices docs/Net/NOTICE.md).
// The words are packed LOW BYTE FIRST, so on a little-endian part the object representation of the array
// is the image the chip expects, byte for byte.
{notice}
#include <array>
#include <cstddef>
#include <cstdint>

namespace Kvasir::CYW43::Blobs {{

{constants}

inline constexpr std::array<std::uint32_t, {words}> {name}{{
{body}
}};

}}   // namespace Kvasir::CYW43::Blobs
"""


def words_of(data: bytes) -> list[int]:
    padded = data + bytes((-len(data)) % 4)
    return [int.from_bytes(padded[i:i + 4], "little") for i in range(0, len(padded), 4)]


def body_of(words: list[int]) -> str:
    lines = []
    for i in range(0, len(words), 8):
        lines.append("  " + " ".join(f"0x{w:08x}," for w in words[i:i + 8]))
    return "\n".join(lines)


def parse_firmware(text: str) -> tuple[bytes, dict[str, tuple[int, str]]]:
    start = text.index("{", text.index("w43439A0_7_95_49_00_combined[]"))
    end = text.index("}", start)
    data = bytes(int(m.group(1), 16)
                 for m in HEX_BYTE.finditer(text[start:end]))
    lengths = {m.group(1): (int(m.group(2)), (m.group(3) or "").strip())
               for m in DEFINE.finditer(text)}
    for name in ("CYW43_WIFI_FW_LEN", "CYW43_CLM_LEN"):
        if name not in lengths:
            sys.exit(f"cyw43_blob_to_header: no {name} in the firmware header")
    return data, lengths


def unescape(literal: str) -> bytes:
    out = bytearray()
    i = 0
    while i < len(literal):
        c = literal[i]
        if c != "\\":
            out += c.encode("latin-1")
            i += 1
            continue
        n = literal[i + 1]
        if n == "x":
            j = i + 2
            while j < len(literal) and literal[j] in "0123456789abcdefABCDEF":
                j += 1
            out.append(int(literal[i + 2:j], 16) & 0xFF)
            i = j
        elif n in "01234567":
            j = i + 1
            while j < len(literal) and j < i + 4 and literal[j] in "01234567":
                j += 1
            out.append(int(literal[i + 1:j], 8) & 0xFF)
            i = j
        else:
            out += {"n": b"\n", "t": b"\t", "r": b"\r",
                    "\\": b"\\", '"': b'"', "'": b"'", "0": b"\0"}[n]
            i += 2
    return bytes(out)


def parse_nvram(text: str) -> tuple[bytes, str]:
    notice = text[:text.index(
        "*/") + 2] if text.lstrip().startswith("/*") else ""
    start = text.index("=", text.index("wifi_nvram_4343[]"))
    end = text.index(";", start)
    # the array is the concatenated literals plus the terminating NUL of the last one
    data = b"".join(unescape(m.group(1))
                    for m in STRING.finditer(text[start:end])) + b"\0"
    return data, notice


def generate(firmware: Path, nvram: Path) -> dict[str, str]:
    image, lengths = parse_firmware(firmware.read_text())
    fw_len, fw_note = lengths["CYW43_WIFI_FW_LEN"]
    clm_len, clm_note = lengths["CYW43_CLM_LEN"]
    clm_at = (fw_len + 511) // 512 * 512
    if clm_at + clm_len > len(image):
        sys.exit(
            f"cyw43_blob_to_header: the CLM ({clm_len} B at {clm_at}) runs past the image ({len(image)} B)")
    combined_words = words_of(image)
    combined = HEADER.format(
        what="WLAN firmware followed, at the next 512-byte boundary, by the CLM (regulatory) blob.",
        source=firmware.name,
        notice="",
        constants="\n".join([
            f"inline constexpr std::size_t CombinedImageBytes = {len(image)};",
            f"inline constexpr std::size_t FirmwareBytes      = {fw_len};   // {fw_note}",
            f"inline constexpr std::size_t ClmBytes           = {clm_len};   // {clm_note}",
        ]),
        words=len(combined_words), name="CombinedImageWords", body=body_of(combined_words))

    nvram_data, notice = parse_nvram(nvram.read_text())
    nvram_words = words_of(nvram_data)
    notice_lines = "//\n" + "\n".join("// " + line if line else "//" for line in notice.splitlines()) + "\n" \
        if notice else ""
    nvram_header = HEADER.format(
        what="NVRAM image (board tuning).",
        source=nvram.name,
        notice=notice_lines,
        constants=f"inline constexpr std::size_t NvramImageBytes = {len(nvram_data)};",
        words=len(nvram_words), name="NvramImageWords", body=body_of(nvram_words))
    return {"Cyw43CombinedImage.hpp": combined, "Cyw43NvramImage.hpp": nvram_header}


ARRAY = re.compile(
    r"std::array<std::uint32_t,\s*(\d+)>\s*(\w+)\{([^}]*)\}", re.S)
SIZE = re.compile(r"constexpr std::size_t (\w+)\s*=\s*(\d+);")


def contents(text: str) -> tuple[dict[str, list[int]], dict[str, int]]:
    """What a header holds: its arrays' words and its size constants (formatting and comments aside)."""
    arrays = {m.group(2): [int(w, 16) for w in re.findall(
        r"0x[0-9a-fA-F]+", m.group(3))] for m in ARRAY.finditer(text)}
    sizes = {m.group(1): int(m.group(2))
             for m in SIZE.finditer(re.sub(r"\s+", " ", text))}
    return arrays, sizes


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("--firmware", type=Path, required=True)
    parser.add_argument("--nvram", type=Path, required=True)
    parser.add_argument("--out", type=Path,
                        help="write <out>/kvasir_cyw43_firmware/*.hpp")
    parser.add_argument("--check", type=Path,
                        help="compare with the headers in this directory")
    args = parser.parse_args()
    headers = generate(args.firmware, args.nvram)
    if args.check:
        bad = 0
        for name, text in headers.items():
            path = args.check / name
            if not path.is_file():
                print(f"{path}: missing")
                bad += 1
            elif contents(path.read_text()) != contents(text):
                print(
                    f"{path}: other words or sizes than {args.firmware.name} / {args.nvram.name}")
                bad += 1
        print(
            "cyw43 blobs: identical" if not bad else f"cyw43 blobs: {bad} header(s) differ")
        return 1 if bad else 0
    if not args.out:
        parser.error("--out or --check")
    out = args.out / "kvasir_cyw43_firmware"
    out.mkdir(parents=True, exist_ok=True)
    for name, text in headers.items():
        path = out / name
        if not path.is_file() or path.read_text() != text:   # untouched when equal: no rebuild of every user
            path.write_text(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
