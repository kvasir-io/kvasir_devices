#!/usr/bin/env python3
"""Which changed hunks of the stack no mutant touches.

    tools/net_mutant_hunks.py [--git DIR] [--ref HEAD] [--tree DIR] [--paths src/kvasir/Net] [--list]
    tools/net_mutant_hunks.py --self-test

A fix is tested only as far as a test fails when the fix is taken out again. The mutant specs (test/net/mutants/*.py,
tools/net_mutate.py) are where that is written down: each mutant names the text it breaks (`old`). This script puts
the two side by side, without building anything: the hunks of a change - `git diff REF` of the files under PATHS,
three lines of context as git shows them - against the lines each mutant's `old` covers in the tree as it is. A hunk
with a mutant inside its changed lines is one somebody has seen a test notice; one without is a fix nobody has seen
fail. Per file, the hunks without a mutant out of the changed hunks, then the total:

    src/kvasir/Net/Tcp.hpp: 19 of 40 changed hunks without a mutant

`--list` adds every hunk without a mutant (its lines in the tree as it is), to write the missing mutants against.
A mutant whose `old` does not occur exactly once covers nothing (net_mutate.py --check names it).

The change is the tree (default: the repository itself, its working copy) against REF of the git repository GIT
(default: the one this script lives in). The tree may be a copy without a .git of its own - an overlay - whose files
are compared with REF of the repository it was copied from (--git). A file of the tree that REF does not have is one
hunk, all of it changed. The specs are the tree's.

Exit status: 0 the numbers were printed, 2 git or a spec could not be read. Options only; no environment variable is
read.
"""
import argparse
import pathlib
import re
import subprocess
import sys
import tempfile
from collections import namedtuple

REPO = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import net_mutate  # noqa: E402  (beside this file: how a spec is read)

# A hunk: where it is in the tree as it is (first line, number of lines; git's +c,d) and the lines it changed there.
# A line only taken out changes the lines on both sides of the gap.
Hunk = namedtuple('Hunk', 'start length changed')
HEADER = re.compile(r'^@@ -\d+(?:,\d+)? \+(\d+)(?:,(\d+))? @@')


def git(repository, *arguments):
    done = subprocess.run(['git', '-C', str(repository),
                          *arguments], capture_output=True)
    if done.returncode != 0:
        raise RuntimeError(
            f"git {' '.join(arguments)}: {done.stderr.decode(errors='replace').strip()}")
    return done.stdout


def hunks_of(diff):
    """The hunks of one file's unified diff (bytes, git's format)."""
    hunks = []
    changed = set()
    start = length = line = 0
    # lines taken out and none put in their place (yet): the gap before `gap`
    gap = None

    def close_gap():
        nonlocal gap
        if gap is not None:
            changed.update((gap - 1, gap))
        gap = None

    for raw in diff.decode(errors='replace').splitlines():
        header = HEADER.match(raw)
        if header:
            close_gap()
            if changed:
                hunks.append(Hunk(start, length, frozenset(changed)))
            start = int(header.group(1))
            length = int(header.group(2)) if header.group(2) is not None else 1
            line = start
            changed = set()
        elif not start:
            continue   # the lines before the first hunk: diff --git, index, --- and +++
        elif raw.startswith('+'):
            gap = None
            changed.add(line)
            line += 1
        elif raw.startswith('-'):
            gap = line
        elif raw.startswith(' '):
            close_gap()
            line += 1
    close_gap()
    if changed:
        hunks.append(Hunk(start, length, frozenset(changed)))
    return hunks


def changed_hunks(git_repository, ref, tree, paths):
    """{file relative to the tree: its hunks} for every file under `paths` that differs between REF and the tree."""
    listed = git(git_repository, 'ls-tree', '-r', '--name-only',
                 ref, '--', *paths).decode().split()
    names = set(listed)
    for path in paths:
        names.update(str(found.relative_to(tree)) for found in (tree / path).rglob('*') if found.is_file()
                     and '__pycache__' not in found.parts)
    result = {}
    with tempfile.TemporaryDirectory(prefix='net_mutant_hunks_') as directory:
        for name in sorted(names):
            old = pathlib.Path(directory) / 'old'
            old.write_bytes(git(git_repository, 'show',
                            f'{ref}:{name}') if name in listed else b'')
            new = tree / name
            if not new.exists():
                continue   # taken out: no line of the tree to break
            done = subprocess.run(['git', 'diff', '--no-index', '--no-color', '-U3', str(old), str(new)],
                                  capture_output=True)
            if done.returncode not in (0, 1):
                raise RuntimeError(
                    f"git diff --no-index {name}: {done.stderr.decode(errors='replace').strip()}")
            hunks = hunks_of(done.stdout)
            if hunks:
                result[name] = hunks
    return result


def covered_lines(mutants, tree):
    """{file: set of the lines some mutant's `old` covers}, and the mutants that cover nothing."""
    covered = {}
    stale = []
    texts = {}
    for mutant in mutants:
        name = mutant['file']
        if name not in texts:
            path = tree / name
            texts[name] = path.read_text() if path.exists() else None
        text = texts[name]
        if text is None or text.count(mutant['old']) != 1:
            stale.append(mutant)
            continue
        first = text[:text.index(mutant['old'])].count('\n') + 1
        covered.setdefault(name, set()).update(
            range(first, first + mutant['old'].count('\n') + 1))
    return covered, stale


def count(hunks, covered):
    """{file: (hunks without a mutant, all its changed hunks)}."""
    return {name: ([hunk for hunk in found if not hunk.changed & covered.get(name, set())], found)
            for name, found in hunks.items()}


def report(counted, stale, listing):
    total = without = 0
    for name, (bare, found) in sorted(counted.items(), key=lambda item: (-len(item[1][0]), item[0])):
        total += len(found)
        without += len(bare)
        print(f'{name}: {len(bare)} of {len(found)} changed hunks without a mutant')
        if listing:
            for hunk in bare:
                print(
                    f'    lines {hunk.start}-{hunk.start + max(hunk.length, 1) - 1}')
    if stale:
        print(
            f'{len(stale)} mutant(s) apply nowhere and cover nothing (net_mutate.py --check)')
    print(f'{without} of {total} changed hunks without a mutant, in {len(counted)} file(s)')
    return without, total


# ---- the self-test: a repository made here, a change of three hunks, mutants on some ----------------------------

def self_test():
    failures = []

    def expect(what, got, wanted):
        ok = got == wanted
        print(f"  {what:72} {'ok' if ok else 'FAILED'}" +
              ('' if ok else f'  got {got!r}, expected {wanted!r}'))
        if not ok:
            failures.append(what)

    lines = [f'line {number}' for number in range(1, 41)]
    with tempfile.TemporaryDirectory(prefix='net_mutant_hunks_self_') as directory:
        repository = pathlib.Path(directory)
        source = repository / 'src' / 'Net'
        source.mkdir(parents=True)
        (source / 'a.hpp').write_text('\n'.join(lines) + '\n')
        (source / 'same.hpp').write_text('nothing changes here\n')
        for arguments in (['init', '-q'], ['add', '.'],
                          ['-c', 'user.name=t', '-c', 'user.email=t@example.com', 'commit', '-q', '-m', 'base']):
            git(repository, *arguments)
        changed = list(lines)
        changed[4] = 'line 5 changed'            # hunk 1 (lines 2-8)
        changed[19] = 'line 20 changed'          # hunk 2 (lines 17-23)
        # hunk 3: line 35 taken out (lines 32-38)
        del changed[34]
        (source / 'a.hpp').write_text('\n'.join(changed) + '\n')
        (source / 'new.hpp').write_text('one\ntwo\n')
        hunks = changed_hunks(repository, 'HEAD', repository, ['src/Net'])
        expect('the changed files, nothing for an unchanged one',
               sorted(hunks), ['src/Net/a.hpp', 'src/Net/new.hpp'])
        expect('three hunks in the changed file',
               len(hunks.get('src/Net/a.hpp', [])), 3)
        expect('their changed lines', [sorted(hunk.changed) for hunk in hunks.get('src/Net/a.hpp', [])],
               [[5], [20], [34, 35]])
        expect('a new file is one hunk, all of it changed', [sorted(hunk.changed) for hunk in hunks.get(
            'src/Net/new.hpp', [])], [[1, 2]])

        def mutant(old, name='src/Net/a.hpp'):
            return {'file': name, 'old': old, 'new': old + 'x', 'name': old, 'spec': 'self'}

        mutants = [mutant('line 5 changed'),       # in hunk 1
                   mutant('line 19\nline 20'),     # its last line in hunk 2
                   # in hunk 2's context only: covers no changed line
                   mutant('line 22'),
                   # beside the gap of hunk 3, now line 35
                   mutant('line 36'),
                   # occurs on every line: applies nowhere
                   mutant('line'),
                   # not in the file: applies nowhere
                   mutant('line 99')]
        covered, stale = covered_lines(mutants, repository)
        expect('a mutant that occurs more than once or not at all covers nothing', [m['old'] for m in stale],
               ['line', 'line 99'])
        counted = count(hunks, covered)
        expect('hunks with a mutant inside their changed lines are covered',
               {name: len(bare) for name, (bare, _) in counted.items()}, {'src/Net/a.hpp': 0, 'src/Net/new.hpp': 1})
        only_context = count(hunks, covered_lines(
            [mutant('line 22'), mutant('line 3\n')], repository)[0])
        expect('a mutant in a hunk\'s context alone does not cover it',
               len(only_context['src/Net/a.hpp'][0]), 3)
        without, total = report(counted, stale, listing=False)
        expect('the total', (without, total), (1, 4))
        # an overlay: the files elsewhere, compared with the repository's REF
        with tempfile.TemporaryDirectory(prefix='net_mutant_hunks_tree_') as other:
            tree = pathlib.Path(other)
            (tree / 'src' / 'Net').mkdir(parents=True)
            (tree / 'src' / 'Net' /
             'a.hpp').write_text('\n'.join(lines[:-1] + ['line 40 changed']) + '\n')
            elsewhere = changed_hunks(repository, 'HEAD', tree, ['src/Net'])
            expect('a tree elsewhere against the repository: its own change, a taken-out file not counted',
                   {name: [sorted(hunk.changed) for hunk in found]
                    for name, found in elsewhere.items()},
                   {'src/Net/a.hpp': [[40]]})
    print('self-test: ' +
          ('all checks passed' if not failures else f'{len(failures)} FAILED'))
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--git', type=pathlib.Path, default=REPO,
                        help='the git repository REF is read from (default: the one this script is in)')
    parser.add_argument('--ref', default='HEAD',
                        help='what the change is measured from (default HEAD)')
    parser.add_argument('--tree', type=pathlib.Path,
                        help='the files as they are, and their specs (default: the repository given by --git)')
    parser.add_argument('--paths', nargs='+', default=['src/kvasir/Net'],
                        help='what is counted, relative to the tree (default src/kvasir/Net)')
    parser.add_argument('--list', action='store_true',
                        help='also every hunk without a mutant')
    parser.add_argument('--self-test', action='store_true',
                        help='count in a repository made here')
    options = parser.parse_args()
    try:
        if options.self_test:
            return self_test()
        tree = (options.tree or options.git).resolve()
        mutants = net_mutate.load(
            sorted((tree / 'test' / 'net' / 'mutants').glob('*.py')))
        hunks = changed_hunks(options.git, options.ref, tree, options.paths)
        covered, stale = covered_lines(mutants, tree)
        report(count(hunks, covered), stale, options.list)
    except (RuntimeError, OSError) as error:
        print(f'net_mutant_hunks: {error}', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
