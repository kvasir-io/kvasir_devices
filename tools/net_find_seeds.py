#!/usr/bin/env python3
"""Seeds for the mutants that need one: a simulation run that fails with the fault in and passes without it.

    tools/net_find_seeds.py --build build/clang [SPEC...] [--only TEXT] [--want 3] [--up-to 1000] [--jobs N] [--write]
    tools/net_find_seeds.py --self-test

Some faults show only on a wire that loses the right frame, so their mutant's command (test/net/mutants/*.py, see
tools/net_mutate.py) names the seeds of such wires: `'--seed', '580', '--seed', '1212'`, red when any of them is. A
change that makes a station send other frames can take the case away from a seed; the mutant then survives and nothing
is wrong with the code. This looks at every mutant whose command names a seed:

    KEPT        every seed it names still fails with the fault in and passes without it
    FOUND       some did not; as many as --want that do, the good ones of the old and the first ones from 1 on
    TOO FEW     fewer than --want up to --up-to: said with those found; none at all is a gap in the test, or a fault
                another test has to hold
    NOT JUDGED  the text no longer applies, or a build failed

--write puts the seeds found into the spec file, where the entry spells its seeds out in its own command; a command
shared by several entries is said and left alone. The exit status is 0 when nothing is left to do: every mutant KEPT,
or FOUND and written. The source tree is changed while this runs, as by tools/net_mutate.py, and put back.
"""
import argparse
import concurrent.futures
import fcntl
import pathlib
import re
import shutil
import subprocess
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import net_mutate   # noqa: E402

SEEDS = re.compile(r"(?:\s*'--seed',\s*'\d+',?)+")


def seeds_of(command):
    return [int(value) for option, value in zip(command, command[1:]) if option == '--seed']


def with_seed(command, seed):
    """The command with `seed` alone in the place of those it names."""
    kept, skip = [], False
    for argument in command:
        if skip or argument == '--seed':
            skip = not skip
            continue
        kept.append(argument)
    return [*kept, '--seed', str(seed)]


def search(fails, passes, named, want, up_to, jobs):
    """(the seeds to keep, whether all of `named` were good). fails(seed): red with the fault in; passes(seed): green
    without it, asked only of a seed that fails. The seeds are taken in order, whatever ends first."""
    def good(seed):
        return fails(seed) and passes(seed)

    with concurrent.futures.ThreadPoolExecutor(jobs) as pool:
        still = [seed for seed, is_good in zip(
            named, pool.map(good, named)) if is_good]
        if len(still) == len(named):
            return still, True
        first = 1
        while len(still) < want and first <= up_to:
            chunk = [seed for seed in range(first, min(
                first + 4 * jobs, up_to + 1)) if seed not in named]
            still += [seed for seed,
                      is_good in zip(chunk, pool.map(good, chunk)) if is_good]
            first += 4 * jobs
    return still[:max(want, 1)], False


def written(text, name, seeds):
    """The spec's text with the seeds in the entry `name`; None when that entry does not spell out seeds itself."""
    at = -1
    for quoted in (repr(name), "'" + name + "'", '"' + name + '"'):
        if text.count(quoted) == 1:
            at = text.index(quoted)
            break
    if at < 0:
        return None
    found = SEEDS.search(text, at)
    following = re.compile(
        r"'name':|_mutant\(|_check\(|_drop_each\(").search(text, at + len(name))
    if found is None or (following is not None and following.start() < found.start()):
        return None
    lead = re.match(r'\s*', found.group()).group()
    said = ', '.join(f"'--seed', '{seed}'" for seed in seeds)
    return text[:found.start()] + lead + said + (',' if found.group().endswith(',') else '') + text[found.end():]


def one(mutant, build, repo, kept, options):
    text = kept.original(mutant['file'])
    if text.count(mutant['old']) != 1:
        return 'NOT JUDGED', 'its text no longer applies', []
    trouble = net_mutate.build_target(
        build, mutant['target'], options.build_jobs)
    if trouble is not None:
        return 'NOT JUDGED', f'unmutated, it does not build: {trouble}', []
    command = net_mutate.command_of(mutant, build, repo)
    program = pathlib.Path(command[0])
    clean = build / 'net_find_seeds' / program.name
    clean.parent.mkdir(exist_ok=True)
    shutil.copy2(program, clean)

    def status(first, seed):
        try:
            ran = subprocess.run([str(first), *with_seed(command, seed)[1:]], cwd=repo, stdout=subprocess.DEVNULL,
                                 stderr=subprocess.DEVNULL, timeout=options.patience, check=False)
        except subprocess.TimeoutExpired:
            return None
        return ran.returncode

    (repo / mutant['file']
     ).write_text(text.replace(mutant['old'], mutant['new']))
    try:
        trouble = net_mutate.build_target(
            build, mutant['target'], options.build_jobs)
        if trouble is not None:
            return 'NOT JUDGED', f'the mutant does not build: {trouble}', []
        named = seeds_of(command)
        # A status of 2 is the usage, a negative one a signal from outside, none a run that did not end: they say
        # nothing about the fault.
        seeds, all_good = search(lambda seed: status(program, seed) == 1, lambda seed: status(clean, seed) == 0,
                                 named, options.want, options.up_to, options.jobs)
    finally:
        kept.restore(mutant['file'])
    if all_good:
        return 'KEPT', ' '.join(map(str, seeds)), seeds
    said = f"{' '.join(map(str, seeds)) or 'none'} (was {' '.join(map(str, named))})"
    return ('FOUND' if len(seeds) >= options.want else 'TOO FEW'), said, seeds


def self_test():
    failed = []

    def expect(ok, what):
        print(f"  {what:90} {'ok' if ok else 'FAILED'}")
        failed.extend([] if ok else [what])

    command = ['{build}/t', '--profile', 'x', '--seed', '7', '--seed', '9']
    expect(seeds_of(command) == [7, 9], 'the seeds a command names')
    expect(with_seed(command, 3) == [
           '{build}/t', '--profile', 'x', '--seed', '3'], 'one seed in their place')
    asked = []

    def passes(seed):
        asked.append(seed)
        return seed != 20

    red = {9, 20, 31, 44, 45}
    expect(search(red.__contains__, passes, [9, 31], 3, 100, 2) == (
        [9, 31], True), 'good seeds are kept as they are')
    expect(search(red.__contains__, passes, [7, 9], 3, 100, 2) == ([9, 31, 44], False),
           'the good one of the old stays, the first new ones follow, one that is red without the fault does not')
    expect(set(asked) <= red,
           'a seed the fault does not show on is not run without it')
    expect(search(red.__contains__, passes, [7], 3, 30, 2) == (
        [9], False), 'and no seed past the limit')
    spec = ("[{'name': 'a, seed 7', 'command': ['{b}', '--seed', '7'],},\n _mutant('b', 'f', 'o', 'n'),\n"
            " {'name': 'c', 'command': ['{b}',\n   '--seed', '7', '--seed', '9']}]")
    expect(written(spec, 'a, seed 7', [3, 4]) == spec.replace("'--seed', '7'],}", "'--seed', '3', '--seed', '4'],}"),
           'the seeds are written into their entry')
    expect(written(spec, 'c', [5]) == spec.replace("'--seed', '7', '--seed', '9'", "'--seed', '5'"),
           'and in the place of several, on a line of their own')
    expect(written(spec, 'b', [5]) is None,
           'an entry without seeds of its own is left alone')
    print(
        'all checks passed' if not failed else f'FAILED: {len(failed)} check(s)')
    return 1 if failed else 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('specs', nargs='*', help='spec files (default: all)')
    parser.add_argument(
        '--build', help='the configured build directory of the test tree')
    parser.add_argument(
        '--only', help='the mutants whose name or target contains this')
    parser.add_argument('--want', type=int, default=3,
                        help='seeds a mutant is to have (default 3)')
    parser.add_argument('--up-to', type=int, default=1000,
                        help='the last seed tried (default 1000)')
    parser.add_argument('--jobs', type=int, default=6,
                        help='simulations at a time (default 6)')
    parser.add_argument('--build-jobs', type=int, default=6,
                        help='build jobs (default 6)')
    parser.add_argument('--patience', type=int, default=300,
                        help='seconds one seed may take (default 300)')
    parser.add_argument('--write', action='store_true',
                        help='put the seeds found into the spec files')
    parser.add_argument('--self-test', action='store_true',
                        help='the search and the writing, on made-up answers')
    options = parser.parse_args()
    if options.self_test:
        return self_test()
    if not options.build:
        parser.error('--build is needed')
    build, repo = pathlib.Path(options.build).resolve(), net_mutate.REPO
    paths = [pathlib.Path(spec) for spec in options.specs] or sorted(
        net_mutate.SPECS.glob('*.py'))
    left = 0
    with open(build / 'net_mutate.lock', 'w', encoding='utf-8') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            sys.exit(f'net_find_seeds: another run is using {build}')
        for path in paths:
            mutants = [mutant for mutant in net_mutate.load([path]) if seeds_of(mutant['command'])
                       and (not options.only or options.only in mutant['name'] + ' ' + mutant['target'])]
            kept = net_mutate.Kept(build, repo)
            kept.repair()
            files = sorted({mutant['file'] for mutant in mutants})
            kept.keep(files)
            try:
                for mutant in mutants:
                    verdict, said, seeds = one(
                        mutant, build, repo, kept, options)
                    if options.write and verdict in ('FOUND', 'TOO FEW') and seeds:
                        new = written(path.read_text(
                            encoding='utf-8'), mutant['name'], seeds)
                        if new is None:
                            said += '; not written: its command is not its own'
                        else:
                            path.write_text(new, encoding='utf-8')
                            said += '; written'
                    left += verdict != 'KEPT' and not (
                        verdict == 'FOUND' and said.endswith('; written'))
                    print(
                        f"{verdict:11} {mutant['target']}: {mutant['name']}\n            {said}", flush=True)
            finally:
                kept.done(files)
    return 1 if left else 0


if __name__ == '__main__':
    sys.exit(main())
