#!/usr/bin/env python3
"""Which lines of the network stack no run reaches: line coverage merged over many instrumented programs.

    tools/net_coverage_lines.py --scope src/kvasir/Net [--unreached FILE] [--floor PERCENT]
                                PROGRAM=PROFILE[,PROFILE...] [PROGRAM=PROFILE...]

tools/net_coverage.sh --lines calls it with every test it ran. Each PROGRAM is an instrumented executable
(-fprofile-instr-generate -fcoverage-mapping) and each PROFILE a raw profile one run of it wrote.

Why program by program: the stack is templates over its traits, and two tests with their own traits instantiate
functions of the SAME name with DIFFERENT bodies (`if constexpr(Traits::tcpSack)`). One profile merged over all
programs keeps one body's counters a name, and llvm-cov then drops the others' functions from the report
("functions have mismatched data" - eighteen thousand of them here). So every program is read with its own
profile, where nothing can mismatch, and what is merged is the result: a line is reached when any program
reached it.

One correction on the way: a program that includes a template and never instantiates one of its functions
reports that function's whole body with zero hits - its comments and blank lines too, which a program that runs
the function does not list at all. So a line counts as code only when its text is neither blank nor a comment.

The table lists every file under --scope with its lines, the lines no run reached and the percentage, the file
with the most unreached lines first. `--unreached FILE` prints those lines of one file as ranges instead.
`--floor PERCENT` fails (exit 1) when the whole is below it.
"""
import argparse
import concurrent.futures
import pathlib
import subprocess
import sys
import tempfile


def lines_of(program, profiles, scope, scratch):
    """file -> {line: hits} for one program and its profiles."""
    merged = pathlib.Path(scratch) / (pathlib.Path(program).name + '.profdata')
    subprocess.run(['llvm-profdata', 'merge', '-sparse', *profiles, '-o', str(merged)], check=True,
                   capture_output=True)
    export = subprocess.run(['llvm-cov', 'export', '-format=lcov', f'-instr-profile={merged}', program, scope],
                            check=True, capture_output=True, text=True).stdout
    files = {}
    current = None
    for line in export.splitlines():
        if line.startswith('SF:'):
            current = files.setdefault(line[3:], {})
        elif line.startswith('DA:') and current is not None:
            number, hits = line[3:].split(',')[:2]
            current[int(number)] = current.get(int(number), 0) + int(hits)
    return files


def code_lines(name):
    """The numbers of the lines of a source file that can be code: not blank, not a comment by themselves."""
    try:
        text = pathlib.Path(name).read_text(errors='replace').splitlines()
    except OSError:
        return None
    return {number for number, line in enumerate(text, 1) if line.strip() and not line.strip().startswith('//')}


def ranges(numbers):
    """Sorted line numbers as 'a-b' runs."""
    runs = []
    for number in sorted(numbers):
        if runs and number == runs[-1][1] + 1:
            runs[-1][1] = number
        else:
            runs.append([number, number])
    return [f'{first}' if first == last else f'{first}-{last}' for first, last in runs]


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('pairs', nargs='+',
                        metavar='PROGRAM=PROFILE[,PROFILE...]')
    parser.add_argument('--scope', required=True,
                        help='the source directory the table is about')
    parser.add_argument('--unreached', metavar='FILE',
                        help='print the unreached lines of this file (a name or a path)')
    parser.add_argument('--floor', type=float,
                        help='fail when the lines reached are below this percentage')
    parser.add_argument('--jobs', type=int, default=4,
                        help='programs read at once (default 4)')
    options = parser.parse_args()

    scope = str(pathlib.Path(options.scope).resolve())
    work = []
    for pair in options.pairs:
        program, _, profiles = pair.partition('=')
        present = [profile for profile in profiles.split(
            ',') if profile and pathlib.Path(profile).exists()]
        if not present:
            print(
                f'net_coverage_lines: no profile of {program} (it did not run to its end?)', file=sys.stderr)
            continue
        work.append((program, present))
    if not work:
        sys.exit('net_coverage_lines: nothing to read')

    merged = {}
    with tempfile.TemporaryDirectory() as scratch, concurrent.futures.ThreadPoolExecutor(options.jobs) as pool:
        for files in pool.map(lambda item: lines_of(item[0], item[1], scope, scratch), work):
            for name, lines in files.items():
                into = merged.setdefault(name, {})
                for number, hits in lines.items():
                    into[number] = into.get(number, 0) + hits

    # llvm-cov lists what the scope's files expand into as well: only the scope's own files are the table's.
    merged = {name: lines for name,
              lines in merged.items() if name.startswith(scope + '/')}
    for name in list(merged):
        code = code_lines(name)
        if code is not None:
            merged[name] = {number: hits for number,
                            hits in merged[name].items() if number in code}

    if options.unreached:
        wanted = [name for name in merged if name ==
                  options.unreached or name.endswith('/' + options.unreached)]
        if len(wanted) != 1:
            sys.exit(
                f"net_coverage_lines: '{options.unreached}' names {len(wanted)} files of the table")
        missing = [number for number,
                   hits in merged[wanted[0]].items() if hits == 0]
        print(
            f'{wanted[0]}: {len(missing)} of {len(merged[wanted[0]])} lines unreached')
        print(' '.join(ranges(missing)))
        return 0

    rows = []
    for name, lines in merged.items():
        missing = sum(1 for hits in lines.values() if hits == 0)
        rows.append((missing, len(lines), str(pathlib.Path(name).relative_to(scope)) if name.startswith(scope)
                     else name))
    rows.sort(key=lambda row: (-row[0], row[2]))
    print(f"{'file':44}{'lines':>7}{'unreached':>11}{'reached':>9}")
    for missing, total, name in rows:
        if total:
            print(
                f'{name:44}{total:>7}{missing:>11}{100 * (total - missing) / total:>8.1f}%')
    every = sum(total for _, total, _ in rows)
    unreached = sum(missing for missing, _, _ in rows)
    percent = 100 * (every - unreached) / every if every else 0.0
    print(f"{'all of it, ' + str(len(work)) + ' programs':44}{every:>7}{unreached:>11}{percent:>8.1f}%")
    if options.floor is not None and percent < options.floor:
        print(
            f'FAIL: {percent:.2f} % of the lines are reached, the floor is {options.floor} %', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
