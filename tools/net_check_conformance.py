#!/usr/bin/env python3
"""docs/Net/Conformance.md against the tree: RFC 9293's requirement summary, row by row.

    net_check_conformance.py [--quiet]

What is checked - what a script can know:

- every identifier of RFC 9293 appendix B (MUST-1..69, SHLD-1..31, MAY-1..18, REC-1) has a row, and no row has
  another identifier;
- a row's level and status are words the page defines;
- evidence: a backticked `file.cpp :: function` names a file of test/net or test/net_fuzz that has that function; a
  backticked `File.hpp` or `Page.md` names a file of the tests, the stack or the docs; and every double-quoted
  text behind such a name is in that file, to the letter (a quote with ` ... ` in it: each of its pieces);
- a row that says `tested` names at least one test function (`tested (oracle)`: a rule of WireCheck.hpp or
  OptionCheck.hpp);
- a MUST or MUST NOT that is `not implemented` is named by its identifier on another page of docs/Net: the
  component that leaves it out says so itself;
- what a row says about the other pages holds: "Stated in [Page](Page.md)" - that page names the identifier; "Not
  stated in docs" - no other page does. A row is written once and the pages move on.

The second table walks the RFC body (section 3.10.7.4 first): a row's identifier is `9293-<section>-<name>`, and
for it

- the identifier is the page's only row of that name, and its section is one of RFC 9293's;
- a `tested` row names a mutant of test/net/mutants whose name begins with `<identifier>:` and which applies to the
  tree (its `old` text occurs once in its file, as tools/net_mutate.py --check asks): that mutant is what shows the
  named check fails when the rule is broken - tools/net_mutate.py runs it;
- every mutant whose name begins with `9293-` belongs to a row.

What is not: whether the named check of an appendix-B row fails when the requirement is broken. That was read by
hand when the row was written; the mutants of test/net/mutants prove it for the rows that have one.

Exit status 0 when the page holds, 1 with a line a finding otherwise.
"""
import argparse
import re
import runpy
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
DOCS = REPO / 'docs' / 'Net'
PAGE = DOCS / 'Conformance.md'
TESTS = (REPO / 'test' / 'net', REPO / 'test' / 'net_fuzz')
SOURCE = REPO / 'src' / 'kvasir' / 'Net'
MUTANTS = REPO / 'test' / 'net' / 'mutants'

# RFC 9293 appendix B.
EXPECTED = ({f'MUST-{n}' for n in range(1, 70)} | {f'SHLD-{n}' for n in range(1, 32)}
            | {f'MAY-{n}' for n in range(1, 19)} | {'REC-1'})
LEVELS = ('MUST', 'MUST NOT', 'SHOULD', 'SHOULD NOT', 'MAY', 'RECOMMENDED')
STATUSES = ('tested', 'tested (oracle)', 'tested (in part)', 'implemented, no test found', 'not implemented',
            'not applicable')
ORACLES = ('WireCheck.hpp', 'OptionCheck.hpp')

ROW = re.compile(
    r'^\| *((?:MUST|SHLD|MAY|REC)-\d+)[^|]*\|([^|]*)\|([^|]*)\|([^|]*)\|(.*)\|\s*$')
# A backticked file name, with or without ` :: function`.
NAMED = re.compile(
    r'`([A-Za-z0-9_/]+\.(?:cpp|hpp|md|json))(?: :: ([A-Za-z_][A-Za-z0-9_]*))?`')
QUOTED = re.compile(r'"([^"]+)"')
# What a row says about the other pages, in its own words.
STATED_IN = re.compile(r'Stated in \[[^\]]+\]\(([A-Za-z0-9_]+\.md)\)')
NOT_STATED = 'Not stated in docs'
# A row of the RFC body table: `9293-3.10.7.4-acc-0` - the RFC, its section, a name of the row's own.
BODY_ROW = re.compile(
    r'^\| *(9293-(\d+(?:\.\d+)*)-[a-z0-9-]+) *\|([^|]*)\|([^|]*)\|([^|]*)\|(.*)\|\s*$')
BODY_NAME = re.compile(r'^(9293-\d+(?:\.\d+)*-[a-z0-9-]+):')
# The sections of RFC 9293 the body table may name: the headings of its section 3.
BODY_SECTIONS = frozenset((
    '3.1', '3.2', '3.2.1', '3.2.2', '3.3', '3.3.1', '3.3.2', '3.4', '3.4.1', '3.4.2', '3.4.3', '3.5', '3.5.1',
    '3.5.2', '3.5.3', '3.6', '3.6.1', '3.7', '3.7.1', '3.7.2', '3.7.3', '3.7.4', '3.7.5', '3.8', '3.8.1', '3.8.2',
    '3.8.3', '3.8.4', '3.8.5', '3.8.6', '3.8.6.1', '3.8.6.2', '3.8.6.2.1', '3.8.6.2.2', '3.8.6.3', '3.9', '3.9.1',
    '3.9.1.1', '3.9.1.2', '3.9.1.3', '3.9.1.4', '3.9.1.5', '3.9.1.6', '3.9.1.7', '3.9.1.8', '3.9.1.9', '3.9.2',
    '3.9.2.1', '3.9.2.2', '3.9.2.3', '3.10', '3.10.1', '3.10.2', '3.10.3', '3.10.4', '3.10.5', '3.10.6', '3.10.7',
    '3.10.7.1', '3.10.7.2', '3.10.7.3', '3.10.7.4', '3.10.8',
))


def find_file(name):
    """The file a name in the evidence means: a test, a header of the stack, a page of the docs."""
    if name.endswith('.md'):
        candidates = [DOCS / name]
    else:
        candidates = [root / name for root in TESTS] + [SOURCE / name]
        candidates += [found for root in (*TESTS, SOURCE)
                       for found in root.rglob(Path(name).name)]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    return None


def squeezed(text):
    """Text with every run of white space as one blank: a quote may be wrapped differently from its source."""
    return re.sub(r'\s+', ' ', text)


def check_evidence(identifier, status, evidence, texts, findings):
    """The names and quotes of one evidence cell."""
    functions = 0
    oracle_rules = 0
    position = 0
    current = None   # (name, text) of the file the quotes that follow are from
    # Walk the cell: a name sets the file, a quote is looked up in it. What is in other backticks is skipped, so
    # that a quote character inside a code span starts nothing.
    token = re.compile(r'`[^`]*`|"[^"]+"')
    for match in token.finditer(evidence):
        piece = match.group(0)
        position = match.end()
        if piece.startswith('`'):
            named = NAMED.fullmatch(piece)
            if not named:
                continue
            name, function = named.group(1), named.group(2)
            path = find_file(name)
            if path is None:
                findings.append(f'{identifier}: no file `{name}`')
                current = None
                continue
            if path not in texts:
                texts[path] = squeezed(path.read_text(errors='replace'))
            current = (name, texts[path])
            if function:
                functions += 1
                if not re.search(rf'\b{re.escape(function)}\s*\(', texts[path]):
                    findings.append(
                        f'{identifier}: `{name}` has no function `{function}`')
            continue
        quote = piece[1:-1]
        if current is None:
            findings.append(
                f'{identifier}: the quote "{quote[:50]}" follows no file name')
            continue
        name, text = current
        if name in ORACLES:
            oracle_rules += 1
        for part in squeezed(quote).split(' ... '):
            part = part.strip().strip('*')
            # Markdown's emphasis in a quoted page: the words are what is compared.
            if part and part not in text and part.replace('**', '') not in text.replace('**', ''):
                findings.append(
                    f'{identifier}: "{part[:70]}" is not in `{name}`')
    del position
    if status in ('tested', 'tested (in part)') and functions == 0:
        findings.append(f'{identifier}: `{status}` names no test function')
    if status == 'tested (oracle)' and oracle_rules == 0:
        findings.append(
            f'{identifier}: `tested (oracle)` quotes no rule of {" or ".join(ORACLES)}')


def body_mutants():
    """Every mutant of test/net/mutants whose name carries a body row's identifier, by identifier."""
    named = {}
    for spec in sorted(MUTANTS.glob('*.py')):
        for mutant in runpy.run_path(str(spec)).get('MUTANTS', []):
            found = BODY_NAME.match(mutant.get('name', ''))
            if found:
                named.setdefault(found.group(1), []).append(
                    dict(mutant, spec=spec.name))
    return named


def applies(mutant, texts):
    """Whether the mutant's `old` text occurs once in its file (tools/net_mutate.py --check)."""
    path = REPO / mutant['file']
    if path not in texts:
        texts[path] = path.read_text() if path.is_file() else ''
    return mutant['old'] != mutant['new'] and texts[path].count(mutant['old']) == 1


def check_body(lines, texts, findings):
    """The rows of the RFC body table and their mutants; the number of rows."""
    named = body_mutants()
    seen = set()
    sources = {}
    for line in lines:
        row = BODY_ROW.match(line)
        if not row:
            continue
        identifier, section = row.group(1), row.group(2)
        level, status, evidence = row.group(
            3).strip(), row.group(5).strip(), row.group(6)
        if identifier in seen:
            findings.append(f'{identifier}: a second row')
        seen.add(identifier)
        if section not in BODY_SECTIONS:
            findings.append(f'{identifier}: RFC 9293 has no section {section}')
        if not level.startswith(LEVELS) and level != 'algorithm':
            findings.append(
                f'{identifier}: level `{level}` is none of {", ".join(LEVELS)}, algorithm')
        if status not in STATUSES:
            findings.append(
                f'{identifier}: status `{status}` is none of the six')
            continue
        check_evidence(identifier, status, evidence, texts, findings)
        if status in ('tested', 'tested (in part)'):
            mutants = named.get(identifier, [])
            if not mutants:
                findings.append(
                    f'{identifier}: `{status}`, and no mutant of test/net/mutants is named for it')
            elif not any(applies(mutant, sources) for mutant in mutants):
                findings.append(
                    f'{identifier}: none of its {len(mutants)} mutant(s) applies to the tree')
    for identifier in sorted(set(named) - seen):
        findings.append(
            f'{identifier}: a mutant is named for it ({named[identifier][0]["spec"]}), and no row')
    return len(seen)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--quiet', action='store_true',
                        help='only the verdict')
    options = parser.parse_args()

    if not PAGE.is_file():
        print(f'conformance: {PAGE} is missing')
        return 1
    other_pages = ' '.join(page.read_text()
                           for page in sorted(DOCS.glob('*.md')) if page != PAGE)
    findings = []
    seen = {}
    texts = {}
    for line in PAGE.read_text().splitlines():
        row = ROW.match(line)
        if not row:
            continue
        identifier = row.group(1)
        level = row.group(2).strip()
        status = row.group(4).strip()
        evidence = row.group(5)
        seen[identifier] = seen.get(identifier, 0) + 1
        if identifier not in EXPECTED:
            findings.append(
                f'{identifier}: no such requirement in RFC 9293 appendix B')
            continue
        # "MAY (table: SHOULD)": the RFC's own word first.
        if not level.startswith(LEVELS) or level.split(' (')[0] not in LEVELS:
            findings.append(
                f'{identifier}: level `{level}` is none of {", ".join(LEVELS)}')
        if status not in STATUSES:
            findings.append(
                f'{identifier}: status `{status}` is none of the six')
            continue
        check_evidence(identifier, status, evidence, texts, findings)
        named = re.compile(rf'\b{identifier}\b')
        for page in STATED_IN.findall(evidence):
            if not (DOCS / page).is_file() or not named.search((DOCS / page).read_text()):
                findings.append(
                    f'{identifier}: the row says it is stated in {page}, and {page} does not name it')
        if NOT_STATED in evidence and named.search(other_pages):
            findings.append(
                f'{identifier}: the row says "{NOT_STATED}", and another page of docs/Net names it')
        if status == 'not implemented' and level.split(' (')[0] in ('MUST', 'MUST NOT'):
            if not re.search(rf'\b{identifier}\b', other_pages):
                findings.append(f'{identifier}: a {level.split(" (")[0]} that is not implemented, and no other page of '
                                f'docs/Net names it')
    for identifier in sorted(EXPECTED - set(seen), key=lambda name: (name.split('-')[0], int(name.split('-')[1]))):
        findings.append(f'{identifier}: no row')
    body_rows = check_body(PAGE.read_text().splitlines(), texts, findings)

    if findings:
        if not options.quiet:
            print('\n'.join(findings))
        print(
            f'conformance: {len(findings)} finding(s) in {PAGE.relative_to(REPO)}')
        return 1
    counts = {}
    for line in PAGE.read_text().splitlines():
        row = ROW.match(line)
        if row:
            counts[row.group(4).strip()] = counts.get(
                row.group(4).strip(), 0) + 1
    said = ', '.join(
        f'{counts[status]} {status}' for status in STATUSES if status in counts)
    print(
        f'conformance: {sum(seen.values())} rows for {len(seen)} requirements: {said}; '
        f'{body_rows} rows for the RFC body')
    return 0


if __name__ == '__main__':
    sys.exit(main())
