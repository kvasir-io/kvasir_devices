#!/usr/bin/env python3
"""Report counters that every metrics dump lists and nothing ever counts.

A counter table (a struct whose `fields()` returns CounterField rows: the stack's
NetCountersT and each link driver's Health block) prints all of its rows in every
report. A row that nothing increments reads 0 for ever - and 0 is also what a
healthy device shows, so the dead counter is invisible exactly when it is needed.
Two were found by hand before this check existed: `tcp_connections_accepted`,
which left an unanswered admin port with no trace of whether its handshake had
completed, and the radio's `fw_download_retries`. Both had been listed from the
start.

  1. EVERY ROW IS COUNTED. A row's member counts as incremented when src/ has
     - `++x.member`, `x.member++` or `x.member += n` (any object, `.` or `->`);
     - for a table filled by position (`return Health{a_, b_, ...};`, as the TC6
       and W5500 drivers do): an increment of what stands at that member's
       position;
     - or the member handed to a function whose parameter at that position is
       incremented in its body (`offer(..., stats.fragmentsDropped)` counts it
       as `++dropped`).
  2. EVERY MEMBER HAS A ROW. A counter without a row is counted and never
     reported. NetCountersT also static_asserts this; the driver tables do not.

It reads source text, not an AST. A counter counted some other way - through a
pointer to member, a macro, a helper taking it by pointer - is reported as dead:
none is, and such a form is worth a second look anyway.

    tools/net_check_counters.py              # report
    tools/net_check_counters.py --quiet      # exit status only
    tools/net_check_counters.py --src DIR    # another source tree (to check the check)
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys
from dataclasses import dataclass, field

REPO = pathlib.Path(__file__).resolve().parent.parent

# An increment of `name`: `++name`, `name++`, `name += n`, with whatever `chain` allows in front of it.
INCREMENT = r"(?:\+\+\s*{chain}\b{name}\b(?!\s*\()|{before}\b{name}\b\s*(?:\+\+|\+=))"
# What may stand before a counter: `stats.`, `host().stats.`, `this->health_.`, `h->`.
STEP = r"[\w()\[\]]+\s*(?:\.|->)\s*"
# Names in an expression that are not the counter's: keywords, std, casts.
KEYWORDS = {"this", "std", "static_cast",
            "uint32_t", "auto", "const", "return"}
# Calls that are not calls: what the walk back from an argument must not take for a function.
NOT_CALLS = KEYWORDS | {"if", "while", "for", "switch", "sizeof", "decltype", "alignof", "noexcept", "requires",
                        "reinterpret_cast", "const_cast", "dynamic_cast", "catch", "co_return"}


def strip_comments(text: str) -> str:
    """Comments become spaces, newlines stay: offsets and line numbers survive. Strings and characters are kept."""
    out = []
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if c == "/" and i + 1 < n and text[i + 1] == "/":
            while i < n and text[i] != "\n":
                out.append(" ")
                i += 1
        elif c == "/" and i + 1 < n and text[i + 1] == "*":
            end = text.find("*/", i + 2)
            end = n if end < 0 else end + 2
            out.append(re.sub(r"[^\n]", " ", text[i:end]))
            i = end
        elif c in "\"'":
            j = i + 1
            while j < n and text[j] != c:
                j += 2 if text[j] == "\\" else 1
            out.append(text[i: j + 1])
            i = j + 1
        else:
            out.append(c)
            i += 1
    return "".join(out)


def matching(text: str, start: int, open_: str = "{", close: str = "}") -> int:
    """Offset just past the bracket that closes the one at `start`."""
    depth = 0
    for i in range(start, len(text)):
        if text[i] == open_:
            depth += 1
        elif text[i] == close:
            depth -= 1
            if depth == 0:
                return i + 1
    return len(text)


def split_top_level(text: str) -> list[str]:
    """Split at commas outside (), [], {}."""
    parts, depth, last = [], 0, 0
    for i, c in enumerate(text):
        if c in "([{":
            depth += 1
        elif c in ")]}":
            depth -= 1
        elif c == "," and depth == 0:
            parts.append(text[last:i])
            last = i + 1
    parts.append(text[last:])
    return [p.strip() for p in parts if p.strip()]


@dataclass
class Source:
    path: pathlib.Path
    text: str  # comments blanked

    def line(self, offset: int) -> int:
        return self.text.count("\n", 0, offset) + 1


@dataclass
class Table:
    source: Source
    type: str
    members: list[str]
    rows: list[tuple[str, str, int]]  # report name, member, offset
    # expressions of `return Type{...};`, by member position
    fill: list[str] | None = None
    problems: list[str] = field(default_factory=list)


def increments(name: str, text: str) -> bool:
    """`name` itself incremented: a class field (`++stageDrops_`) or a parameter (`++dropped`)."""
    pattern = INCREMENT.format(
        chain=f"(?:{STEP})*", before="", name=re.escape(name))
    return re.search(pattern, text) is not None


def increments_member(name: str, text: str) -> bool:
    """`name` incremented as a member of something: `++stats.name`, `h->name += n`."""
    pattern = INCREMENT.format(
        chain=f"(?:{STEP})+", before=r"(?:\.|->)\s*", name=re.escape(name))
    return re.search(pattern, text) is not None


def find_tables(sources: list[Source]) -> list[Table]:
    tables = []
    for src in sources:
        for m in re.finditer(r"static\s+constexpr\s+auto\s+fields\s*\(\s*\)", src.text):
            body_at = src.text.find("{", m.end())
            body = src.text[body_at: matching(src.text, body_at)]
            rows = [
                (r.group(1), r.group(3), body_at + r.start())
                for r in re.finditer(r'"([a-z0-9_]+)"\s*,\s*&(\w+)::(\w+)', body)
            ]
            if not rows:
                continue
            owner = re.findall(r'"[a-z0-9_]+"\s*,\s*&(\w+)::', body)[0]
            # The struct the table belongs to: the last `struct Owner` before it.
            starts = [s for s in re.finditer(
                rf"\bstruct\s+{owner}\b[^;{{]*\{{", src.text) if s.start() < m.start()]
            if not starts:
                continue
            struct_open = starts[-1].end() - 1
            struct_text = src.text[struct_open: m.start()]
            members = re.findall(
                r"^\s*(?:\[\[[^\]]*\]\]\s*)?(?:Counter|std::uint32_t)\s+(\w+)\s*\{[^}]*\}\s*;", struct_text, re.M
            )
            table = Table(src, owner, members, rows)
            fill = re.search(rf"return\s+{owner}\s*\{{", src.text)
            if fill:
                brace = fill.end() - 1
                table.fill = split_top_level(
                    src.text[brace + 1: matching(src.text, brace) - 1])
            tables.append(table)
    return tables


def passed_by_reference(member: str, sources: list[Source]) -> bool:
    """Is `x.member` an argument to a function that increments the parameter it binds?"""
    access = re.compile(rf"(?:\.|->)\s*{re.escape(member)}\b")
    for src in sources:
        for m in access.finditer(src.text):
            # Walk back to the unmatched `(` of the call this occurrence is an argument of.
            depth, i, index = 0, m.start(), 0
            while i > 0:
                i -= 1
                c = src.text[i]
                if c in ")]}":
                    depth += 1
                elif c in "([{":
                    if depth == 0:
                        break
                    depth -= 1
                elif c == ";" and depth == 0:
                    i = -1
                    break
                elif c == "," and depth == 0:
                    index += 1
            if i < 0 or src.text[i] != "(":
                continue
            callee = re.search(r"(\w+)\s*$", src.text[:i])
            if not callee or callee.group(1) in NOT_CALLS:
                continue
            for definition in find_definitions(callee.group(1), sources):
                params, body = definition
                if index < len(params):
                    name = re.findall(r"\w+", params[index].split("=")[0])
                    if name and increments(name[-1], body):
                        return True
    return False


def find_definitions(name: str, sources: list[Source]):
    """(parameters, body) of every function called `name` that has a body here."""
    for src in sources:
        for m in re.finditer(rf"\b{re.escape(name)}\s*\(", src.text):
            open_ = m.end() - 1
            close = matching(src.text, open_, "(", ")")
            after = re.match(
                r"\s*(?:const\s*)?(?:noexcept\s*)?(?:->\s*[^{;]+)?\{", src.text[close:])
            if not after:
                continue
            body_at = close + after.end() - 1
            yield split_top_level(src.text[open_ + 1: close - 1]), src.text[body_at: matching(src.text, body_at)]


def check(src_dir: pathlib.Path) -> tuple[list[str], int, int]:
    sources = [
        Source(p, strip_comments(p.read_text(encoding="utf-8", errors="replace")))
        for p in sorted(src_dir.rglob("*"))
        if p.suffix in {".hpp", ".cpp", ".h"}
    ]
    everything = "\n".join(s.text for s in sources)
    problems: list[str] = []
    tables = find_tables(sources)
    rows = 0
    for table in tables:
        where = table.source.path.relative_to(src_dir)
        listed = [member for _, member, _ in table.rows]
        for member in table.members:
            if member not in listed:
                problems.append(
                    f"{where}: {table.type}::{member} has no fields() row: counted, never reported")
        if table.fill is not None and len(table.fill) != len(table.members):
            problems.append(
                f"{where}: `return {table.type}{{...}}` has {len(table.fill)} values for {len(table.members)} members"
            )
            continue
        for report, member, offset in table.rows:
            rows += 1
            if table.fill is not None and member in table.members:
                expression = table.fill[table.members.index(member)]
                names = [n for n in re.findall(
                    r"[A-Za-z_]\w*", expression) if n not in KEYWORDS]
                counted = any(increments(n, table.source.text) for n in names)
                how = f"filled from `{expression}`, which"
            else:
                counted = increments_member(
                    member, everything) or passed_by_reference(member, sources)
                how = "which"
            if not counted:
                problems.append(
                    f"{where}:{table.source.line(offset)}: `{report}` ({table.type}::{member}) is listed, "
                    f"{how} nothing increments: it reads 0 for ever"
                )
    return problems, len(tables), rows


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("--quiet", action="store_true",
                        help="exit status only")
    parser.add_argument("--src", type=pathlib.Path, default=REPO / "src" / "kvasir" / "Net",
                        help="the source tree (default: src/kvasir/Net/)")
    args = parser.parse_args()
    problems, tables, rows = check(args.src.resolve())
    if not args.quiet:
        for p in problems:
            print(p)
        if tables == 0:
            print(f"counters: no counter table found under {args.src}")
        elif not problems:
            print(
                f"counters: {rows} counters in {tables} tables, every one counted and reported")
    if tables == 0:
        return 1
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
