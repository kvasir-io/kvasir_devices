#!/usr/bin/env python3
"""Mutation runs for the network stack's tests: break the code on purpose, and see the test notice.

    tools/net_mutate.py --build build/clang [SPEC...] [--only TEXT] [--list] [--jobs N]
    tools/net_mutate.py --check [SPEC...]
    tools/net_mutate.py --moved [WHERE] [SPEC...]
    tools/net_mutate.py --self-test

A test that has never been seen failing is no evidence. Each mutant here is one deliberate fault - a comparison
turned round, a counter not counted, a branch taken out - together with the test that has to fail because of it:

    {'name':    'a lingering connection never gives its slot up',
     'file':    'src/kvasir/Net/Tcp.hpp',           # relative to the repository
     'old':     '...',                              # text that occurs exactly once in that file
     'new':     '...',                              # what the mutant has there instead
     'target':  'test_tcp_active_open',             # what to build
     'command': ['{build}/net/test_tcp_active_open']}   # what to run; {build} and {repo} are filled in

A spec is a Python file with a list `MUTANTS` of such entries (test/net/mutants/*.py: all of them when none is
named). For every mutant the file is changed, the target built, the command run, the file put back:

    KILLED          the command failed - the test noticed - or did not end within --patience, HANGS times or more
                    what it takes on the code as it is, or held more than --memory MB, ROOM times or more what it
                    holds on the code as it is
    SURVIVED        the command passed with the fault in: a gap in the test (or an equivalent mutant: say which)
    NOT APPLIED     `old` does not occur exactly once any more: the code moved on and the spec did not
    NOT COMPILED    the mutant does not build: no evidence either way, rewrite it
    TIMEOUT         the command did not end within --patience, and that is less than HANGS times what it takes on the
                    code as it is: a slow machine reads the same, so run it again with the --patience named
    MEMORY          the command held more than --memory MB, and that is less than ROOM times what it holds on the
                    code as it is: run it again with the --memory named
    NOT JUDGED      the command fails on the code as it is, or its target does not build: a failure with the fault
                    in says nothing then - a missing environment (a network namespace that cannot be made) would
                    read as every mutant killed. Also a command that a SIGKILL from outside ended: the memory guard
                    of the machine sends one, and it says nothing about the fault

Before the first mutant of a target and command, that target is built and the command run once on the code as it is:
the baseline. A command that passes there judges its mutants; one that fails (or does not end) judges none of them,
and the run says why. One baseline per distinct target and command, so a spec whose mutants share one costs one run
more.

A fault can make a test allocate or print without end. The run ends such a command by itself, before the machine
runs out of memory and its guard ends somebody else's program for it. What counts is the resident memory of the
command and of everything below it (an address sanitizer reserves terabytes, so no limit on the address space would
do), looked at every LOOK seconds in /proc; a fast one holds some hundred MB more by then. Of the output only the last
TAIL octets are kept.

The exit status is 0 only when every mutant was killed. `--only TEXT` runs the mutants whose name, file or target
contains TEXT; `--list` shows what would run.

`--check` builds and runs nothing: it says which mutants no longer apply - whose `old` does not occur exactly once
in the file, or equals `new`. A second, cheap part of every test run (ctest: net_mutants_apply), so that a change
which moves the text a spec names fails then and not at the next mutation run, an hour in.

`--moved` finds what `--check` cannot: a mutant that still applies, but to other code. A change rewrote the statement
`old` was cut from and put the same text into another function; the spec then breaks that one, and the fault it is
named after is tested by nothing. WHERE is a git revision (default HEAD: what the working tree changed) or a directory
with an earlier state of the repository. Reported is a mutant whose text lies in another function, type or table than
there, while the one it was in still exists - a rename is none. Whether code was moved on purpose, a helper taken out
of a function, only a reader can say: not part of the test run, but of a change to code that has mutants.

`--self-test` runs mutants of a small CMake project made in a temporary directory, one of every verdict, and checks
what each was judged and how often each command ran, and what `--moved` reports (ctest: net_mutate_self_test).

The source tree is changed while this runs, one file at a time, and nothing else may build from it meanwhile; a
second run in the same build directory is refused. Every file is restored when the run ends, also when it is
interrupted - and a run that was killed outright is repaired by the next one, from the copies it left in the
build directory. Takes minutes for one spec and an hour for all: something to run by hand after a change to the
code a spec covers, not on every push.
"""
import argparse
import bisect
import contextlib
import dataclasses
import fcntl
import glob
import io
import json
import math
import os
import pathlib
import re
import resource
import runpy
import shutil
import signal
import subprocess
import sys
import tarfile
import tempfile
import threading
import time

REPO = pathlib.Path(__file__).resolve().parent.parent
SPECS = REPO / 'test' / 'net' / 'mutants'
FIELDS = ('name', 'file', 'old', 'new', 'target', 'command')
VERDICTS = ('KILLED', 'SURVIVED', 'NOT APPLIED',
            'NOT COMPILED', 'TIMEOUT', 'MEMORY', 'NOT JUDGED')
HANGS = 10
ROOM = 4
LOOK = 0.05    # seconds between two looks at a command
TAIL = 65536   # octets kept of each output


def load(paths):
    mutants = []
    for path in paths:
        listed = runpy.run_path(str(path)).get('MUTANTS')
        if not isinstance(listed, list):
            sys.exit(f'net_mutate: {path} defines no list MUTANTS')
        for entry in listed:
            missing = [field for field in FIELDS if field not in entry]
            if missing:
                sys.exit(
                    f"net_mutate: {path}: {entry.get('name', '?')!r} lacks {', '.join(missing)}")
            mutants.append(dict(entry, spec=pathlib.Path(path).name))
    return mutants


class Kept:
    """Copies of the files a run changes, in the build directory, with a list of them: what a later run restores
    from when this one was killed before it could."""

    def __init__(self, build, repo):
        self.repo = repo
        self.directory = build / 'net_mutate_kept'
        self.manifest = self.directory / 'files.json'

    def repair(self):
        if not self.manifest.exists():
            return
        files = json.loads(self.manifest.read_text())
        for name in files:
            shutil.copy(self.directory / name, self.repo / name)
        shutil.rmtree(self.directory)
        print(
            f'net_mutate: an earlier run was cut short; {len(files)} file(s) restored from its copies')

    def keep(self, files):
        self.directory.mkdir(parents=True, exist_ok=True)
        for name in files:
            target = self.directory / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(self.repo / name, target)
        self.manifest.write_text(json.dumps(sorted(files)))

    def original(self, name):
        return (self.directory / name).read_text()

    def restore(self, name):
        shutil.copy(self.directory / name, self.repo / name)

    def done(self, files):
        for name in files:
            self.restore(name)
        shutil.rmtree(self.directory, ignore_errors=True)


def check(mutants, repo=REPO):
    """Which mutants do not apply to the tree as it is; nothing is changed."""
    stale = 0
    texts = {}
    for mutant in mutants:
        name = mutant['file']
        if name not in texts:
            path = repo / name
            texts[name] = path.read_text() if path.exists() else None
        if texts[name] is None:
            problem = f'{name} does not exist'
        elif texts[name].count(mutant['old']) != 1:
            problem = f"`old` occurs {texts[name].count(mutant['old'])} times in {name}"
        elif mutant['old'] == mutant['new']:
            problem = '`new` is `old`: no mutant'
        else:
            continue
        stale += 1
        print(
            f"NOT APPLIED   {mutant['spec']}: {mutant['name']}\n              {problem}")
    print(f'{len(mutants)} mutant(s), {stale} do not apply')
    return 1 if stale else 0


# The line that opens a function (a type in front of its name, and no statement: those end in `;` or begin with one of
# these words), a type, or a table.
_FUNCTION = re.compile(r'^ {0,8}(?! )(?!(?:auto|case|do|else|for|if|return|static_assert|switch|throw|using|while)\b)'
                       r'(?:\[\[[^\]]*\]\] *)*[\w:<>,&*\[\] ]*[\w>&*\]] +[&*]*(\w+)\((?!.*;$)')
_TYPE = re.compile(r'^ {0,4}(?:\w+ )*(?:class|enum|struct) +(\w+)(?!.*;$)')
_TABLE = re.compile(
    r'^(?:(?:const|constexpr|inline|static) +)+[\w:<>, ]*?(\w+)(?:\[\w*\])? *[={]|^(\w+) = [\[({]')


class Places:
    """The functions, types and tables of one file: what every position of it lies in, the innermost. One ends with
    the closing brace as far in as its first line, or where the next begins that is no further in."""

    def __init__(self, text):
        self.names, self.starts, self.inside, at = set(), [0], [''], 0
        around = []   # (how far in, name), outermost first

        def close(indent):
            while around and around[-1][0] >= indent:
                around.pop()

        def mark(position):
            self.starts.append(position)
            self.inside.append(around[-1][1] if around else '')

        for line in text.splitlines(keepends=True):
            indent = len(line) - len(line.lstrip(' '))
            opened = next((found for found in (opens.match(line.rstrip()) for opens in (_FUNCTION, _TYPE, _TABLE))
                           if found), None)
            if opened:
                close(indent)
                around.append(
                    (indent, next(name for name in opened.groups() if name)))
                self.names.add(around[-1][1])
                mark(at)
            at += len(line)
            if line.lstrip(' ').startswith('}') or opened and '{' in line and line.count('{') == line.count('}'):
                close(indent)
                mark(at)

    def of(self, position):
        return self.inside[bisect.bisect_right(self.starts, position) - 1]


def moved(mutants, then, repo=REPO):
    """Which mutants name text that lies in another function than in the state of the repository in `then`."""
    before = {(mutant['spec'], mutant['name']): mutant
              for mutant in load(sorted((then / SPECS.relative_to(REPO)).glob('*.py')))}
    files = {}

    def file(root, name):
        if (root, name) not in files:
            text = (root / name).read_text() if (root / name).exists() else ''
            files[root, name] = (text, Places(text))
        return files[root, name]

    compared = elsewhere = 0
    for mutant in mutants:
        was = before.get((mutant['spec'], mutant['name']))
        if was is None or was['file'] != mutant['file'] or was['old'] != mutant['old']:
            continue
        (old_text, old_places), (text, places) = file(
            then, mutant['file']), file(repo, mutant['file'])
        if old_text.count(mutant['old']) != 1 or text.count(mutant['old']) != 1:
            continue
        compared += 1
        place, now = old_places.of(old_text.index(
            mutant['old'])), places.of(text.index(mutant['old']))
        if place != now and place in places.names:
            elsewhere += 1
            print(f"MOVED         {mutant['spec']}: {mutant['name']}\n"
                  f"              {mutant['file']}: `old` was in {place}, now it is in {now}")
    print(f'{len(mutants)} mutant(s), {compared} with the same text in both states, {elsewhere} of them elsewhere')
    if compared == 0:
        print('NOT COMPARED: the earlier state has none of these mutants')
    return 1 if elsewhere or compared == 0 else 0


def state_of(revision, repo, directory):
    """The repository's files as git has them in `revision`, written into `directory`."""
    archive = subprocess.run(
        ['git', '-C', str(repo), 'archive', revision], capture_output=True)
    if archive.returncode != 0:
        sys.exit(f'net_mutate: {revision} is no directory, and git has no such state: '
                 f'{archive.stderr.decode().strip()}')
    with tarfile.open(fileobj=io.BytesIO(archive.stdout)) as files:
        files.extractall(directory, filter='data')
    return directory


def build_target(build, target, jobs):
    """None when `target` builds, else the first error line."""
    built = subprocess.run(['cmake', '--build', str(build), f'-j{jobs}', '--target', target],
                           capture_output=True, text=True)
    if built.returncode == 0:
        return None
    errors = [line.strip()
              for line in built.stdout.splitlines() if 'error' in line]
    return (errors or ['the build failed'])[0][:160]


@dataclasses.dataclass
class Ran:
    trouble: str | None   # None: the command passed
    # by what: '', 'time' and 'memory' for the limits here, 'outside' for somebody else's SIGKILL
    ended: str
    seconds: float
    peak: float           # MB


def family(pid):
    """A process and all that is below it."""
    found = [pid]
    for each in found:   # which grows meanwhile
        for file in glob.glob(f'/proc/{each}/task/*/children'):
            with contextlib.suppress(OSError):
                found += map(int, pathlib.Path(file).read_text().split())
    return found


def resident(pids):
    """MB they hold together."""
    pages = 0
    for pid in pids:
        with contextlib.suppress(OSError):
            pages += int(pathlib.Path(
                f'/proc/{pid}/statm').read_text().split()[1])
    return pages * os.sysconf('SC_PAGE_SIZE') / 2**20


def keep_tail(stream, kept):
    while chunk := stream.read1(TAIL):
        kept[:] = (kept + chunk)[-TAIL:]


def run_command(command, repo, patience, memory):
    """Runs a command within its limits; what ends this run ends the command too."""
    start, peak, ended, pid = time.monotonic(), 0.0, '', 0
    process = subprocess.Popen(
        command, cwd=repo, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    outputs = [(stream, bytearray())
               for stream in (process.stdout, process.stderr)]
    readers = [threading.Thread(
        target=keep_tail, args=output, daemon=True) for output in outputs]
    try:
        for reader in readers:
            reader.start()
        while not ended:
            pid, status, usage = os.wait4(process.pid, os.WNOHANG)
            if pid:
                break
            peak = max(peak, resident(family(process.pid)))
            ended = 'memory' if peak > memory else 'time' if time.monotonic() - \
                start > patience else ''
            time.sleep(0 if ended else LOOK)
    finally:
        if not pid:
            for each in family(process.pid):
                with contextlib.suppress(ProcessLookupError):
                    os.kill(each, signal.SIGKILL)
            _, status, usage = os.wait4(process.pid, 0)
        # it is reaped: Popen must not wait for it again
        process.returncode = os.waitstatus_to_exitcode(status)
    for reader in readers:
        # what a command left behind may hold its output open for good
        reader.join(5)
    seconds, peak = time.monotonic() - start, max(peak, usage.ru_maxrss /
                                                  1024)   # the largest process, exactly
    if ended:
        trouble = f'the test did not end in {patience} s' if ended == 'time' else f'the test held more than {memory} MB'
    elif process.returncode == -signal.SIGKILL:
        ended, trouble = 'outside', 'the test was ended by a SIGKILL from outside'
    elif process.returncode:
        lines = b'\n'.join(bytes(kept) for _, kept in outputs).decode(
            errors='replace').splitlines()
        said = [line.strip(
        ) for line in lines if 'FAIL' in line or 'disagreed' in line or 'gave up' in line]
        trouble = (said or [f'exit status {process.returncode}'])[0][:160]
    else:
        trouble = None
    return Ran(trouble, ended, seconds, peak)


def command_of(mutant, build, repo):
    return [argument.format(build=build, repo=repo) for argument in mutant['command']]


def baseline(mutant, build, repo, jobs, limits, ask):
    """The mutant's target and command on the code as it is: None when the command passes there, else why no
    failure of it with a fault in is evidence; and how it ran."""
    trouble = build_target(build, mutant['target'], jobs)
    if trouble is not None:
        return f'unmutated, {mutant["target"]} does not build: {trouble}', None
    ran = ask(command_of(mutant, build, repo), repo, *limits)
    if ran.trouble is not None:
        return f'unmutated, the command fails too: {ran.trouble}', ran
    return None, ran


def run_one(mutant, build, repo, kept, jobs, limits, baselines, ask):
    name = mutant['file']
    text = kept.original(name)
    if text.count(mutant['old']) != 1:
        return 'NOT APPLIED', f"`old` occurs {text.count(mutant['old'])} times in {name}"
    key = (mutant['target'], tuple(command_of(mutant, build, repo)))
    if key not in baselines:
        baselines[key] = baseline(mutant, build, repo, jobs, limits, ask)
    unjudged, usual = baselines[key]
    if unjudged is not None:
        return 'NOT JUDGED', unjudged
    (repo / name).write_text(text.replace(mutant['old'], mutant['new']))
    try:
        trouble = build_target(build, mutant['target'], jobs)
        if trouble is not None:
            return 'NOT COMPILED', trouble
        ran = ask(command_of(mutant, build, repo), repo, *limits)
        patience, memory = limits
        if ran.trouble is None:
            return 'SURVIVED', ''
        if ran.ended == 'outside':
            return 'NOT JUDGED', ran.trouble
        if not ran.ended:
            return 'KILLED', ''
        said = f'{ran.trouble}, ' + \
            (f'{usual.seconds:.1f} s' if ran.ended ==
             'time' else f'{usual.peak:.0f} MB')
        said += ' on the code as it is'
        if ran.ended == 'time' and patience < HANGS * usual.seconds:
            return 'TIMEOUT', f'{said}: --patience {math.ceil(HANGS * usual.seconds)} or more'
        if ran.ended == 'memory' and memory < ROOM * usual.peak:
            return 'MEMORY', f'{said}: --memory {math.ceil(ROOM * usual.peak)} or more'
        return 'KILLED', said
    finally:
        kept.restore(name)


def run(mutants, build, repo, jobs, limits, say=print, ask=run_command):
    """Every mutant in turn, every file put back at the end (also when interrupted), the targets built again from
    them; the verdict of each mutant run, in order, as (verdict, detail). `limits` are the seconds and the MB of a
    command, `ask` runs one."""
    kept = Kept(build, repo)
    kept.repair()
    files = sorted({mutant['file'] for mutant in mutants})
    for name in files:
        if not (repo / name).exists():
            sys.exit(f'net_mutate: {name} does not exist')
    kept.keep(files)
    verdicts = []
    baselines = {}
    try:
        for mutant in mutants:
            verdict, detail = run_one(
                mutant, build, repo, kept, jobs, limits, baselines, ask)
            verdicts.append((verdict, detail))
            say(f"{verdict:13} {mutant['target']}: {mutant['name']}" +
                (f'\n              {detail}' if detail else ''))
    except KeyboardInterrupt as stop:
        print(
            f'net_mutate: interrupted ({stop}); restoring', file=sys.stderr)
    finally:
        kept.done(files)
        # What the last mutant left built is put back as well.
        targets = sorted({mutant['target'] for mutant in mutants})
        subprocess.run(['cmake', '--build', str(build), f'-j{jobs}', '--target', *targets],
                       capture_output=True)
    return verdicts


def counted(verdicts):
    counts = dict.fromkeys(VERDICTS, 0)
    for verdict, _ in verdicts:
        counts[verdict] += 1
    return counts


def exit_status(counts, total):
    """0 only when every mutant was run and killed."""
    return 0 if counts['KILLED'] == total else 1


def summary(counts, total):
    return (f"{sum(counts.values())} of {total} mutants run: {counts['KILLED']} killed, {counts['SURVIVED']} survived, "
            f"{counts['NOT APPLIED']} not applied, {counts['NOT COMPILED']} not compiled, "
            f"{counts['TIMEOUT']} timed out, {counts['MEMORY']} out of memory, {counts['NOT JUDGED']} not judged; "
            'every file is as it was')


# ---- the self-test: a project made here, and one mutant of every verdict ------------------------------------------

_PROJECT = '''cmake_minimum_required(VERSION 3.20)
project(net_mutate_self_test NONE)
# "Building" is a check of code.py: a target that does not build is one whose check fails.
add_custom_target(code COMMAND "${PYTHON}" -B "${CMAKE_SOURCE_DIR}/check.py" build)
add_custom_target(never COMMAND "${PYTHON}" -B "${CMAKE_SOURCE_DIR}/check.py" never)
'''

# The "test": appends what it was asked and what it saw to runs.log, then passes or fails.
#   limit   fails unless LIMIT is 3      broken  always fails      build / never: the targets' checks
_CHECK = '''import pathlib, runpy, sys
here = pathlib.Path(__file__).resolve().parent
code = runpy.run_path(str(here / 'code.py'))
mode = sys.argv[1]
with open(here / 'runs.log', 'a') as log:
    log.write(f"{mode} {code['LIMIT']}\\n")
if mode == 'build':
    sys.exit(1 if code.get('BROKEN') else 0)
if mode == 'never':
    sys.exit(1)
if mode == 'limit':
    sys.exit(0 if code['LIMIT'] == 3 else 1)
sys.exit(1)   # broken
'''

_CODE = "LIMIT = 3\nGREETING = 'hello'\nBROKEN = False\n"


# A file before and after a change: `conn.turn = false;` and the cost of 84 went elsewhere, `keep` was renamed, `count`
# only moved down, a call of two lines came in front of `send`, and a function in front of `unit`, which is in none.
_BEFORE = '''struct Tcp {
    void emit(Conn& conn,
              Time  now) {
        conn.turn = false;
        send(conn, now);
    }
    bool keep(Conn& conn) {
        return conn.kept;
    }
    int count() { return 1 + 1; }
    static constexpr int unit
      = 3;
};
constexpr Chip small{
    .cost = 84,
};
constexpr Chip large{
    .cost = 90,
};
'''
_AFTER = '''struct Tcp {
    void withdraw(Conn& conn) {
        conn.turn = false;
    }
    void emit(Conn& conn,
              Time  now) {
        exchange(conn.turn,
                 false);
        send(conn, now);
    }
    bool kept(Conn& conn) {
        return conn.kept;
    }
    int count() { return 1 + 1; }
    int units(int octets) {
        return octets / unit;
    }
    static constexpr int unit
      = 3;
};
constexpr Chip small{
    .cost = 56,
};
constexpr Chip large{
    .cost = 84,
};
'''


def self_test_moved(expect, directory):
    """moved() on _BEFORE and _AFTER, the earlier state as a directory and as git has it."""
    then, now = directory / 'then', directory / 'now'
    mutants = [('told', 'conn.turn = false;'), ('the cost of the small one', '.cost = 84,'),
               ('kept', 'return conn.kept;'), ('count',
                                               'return 1 + 1;'), ('sent', 'send(conn, now);'),
               ('unit', '= 3;')]
    listed = [{'name': name, 'file': 'Tcp.hpp', 'old': old, 'new': '', 'target': 'code', 'command': []}
              for name, old in mutants]
    for root, text in ((then, _BEFORE), (now, _AFTER)):
        specs = root / SPECS.relative_to(REPO)
        specs.mkdir(parents=True)
        (specs / 'spec.py').write_text(f'MUTANTS = {listed!r}\n')
        (root / 'Tcp.hpp').write_text(text)
    # And one whose entry names that text only since the change: whoever wrote it there has looked.
    (then / SPECS.relative_to(REPO) / 'spec.py').write_text(
        f"MUTANTS = {listed + [dict(listed[0], name='rewritten', old='Time  now')]!r}\n")
    mutants = load([now / SPECS.relative_to(REPO) / 'spec.py']) + [
        dict(listed[0], name='rewritten', spec='spec.py')]

    def git(*arguments):
        return subprocess.run(['git', '-C', str(then), *arguments], capture_output=True, text=True).stdout.strip()

    git('init', '-q')
    git('add', '-A')
    archived = directory / 'archived'
    archived.mkdir()
    for what, state in (('a directory', then), ('git', state_of(git('write-tree'), then, archived))):
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            status = moved(mutants, state, now)
        expect(f'what moved, the earlier state from {what}',
               [line.strip() for line in said.getvalue().splitlines()],
               ['MOVED         spec.py: told',
                'Tcp.hpp: `old` was in emit, now it is in withdraw',
                'MOVED         spec.py: the cost of the small one',
                'Tcp.hpp: `old` was in small, now it is in large',
                '7 mutant(s), 6 with the same text in both states, 2 of them elsewhere'])
        expect(f'... and the exit status, from {what}', status, 1)
    with contextlib.redirect_stdout(io.StringIO()):
        expect('nothing moved: the exit status', moved(mutants, now, now), 0)
        expect('a state without the mutants: the exit status',
               moved(mutants, directory / 'none', now), 1)


# Holds as many MB as it is told, for good, and 1 GB that it only reserves; 0: more and more. Names itself first.
_HOLDS = '''import mmap, os, sys, time
reserved = mmap.mmap(-1, 2**30)
print(os.getpid(), file=open(sys.argv[2], 'w'), flush=True)
held, wanted = [], int(sys.argv[1])
while not wanted or len(held) < wanted:
    held.append(b'x' * 2**20)
print('holds them', flush=True)
time.sleep(60 if len(sys.argv) > 3 else 0.3)
'''


def runs(pid):
    """Whether a process still runs. One that has ended but that nobody waited for does not: a container's first process
    often collects none of the orphans it inherits, and /proc lists them for good."""
    try:
        state = pathlib.Path(
            f'/proc/{pid}/stat').read_text().rpartition(')')[2].split()[0]
    except OSError:
        return False
    return state not in 'ZX'


def self_test_limits(expect, directory):
    """run_command() on commands that do not end, allocate or print without end, or are ended by somebody else."""
    def command(text, *arguments):
        return [sys.executable, '-c', text, *map(str, arguments)]

    def ran(asked, patience, memory):
        result = run_command(asked, directory, patience, memory)
        return result.trouble, result.ended

    expect('a command that never ends', ran(command('import signal; signal.pause()'), 1, 4096),
           ('the test did not end in 1 s', 'time'))
    expect('a command that fails', ran(command("print('so FAILED it'); raise SystemExit(3)"), 60, 4096),
           ('so FAILED it', ''))
    expect('a command that says nothing about its failure', ran(command('raise SystemExit(3)'), 60, 4096),
           ('exit status 3', ''))
    expect('a command that somebody else ends', ran(command('import os; os.kill(os.getpid(), 9)'), 60, 4096),
           ('the test was ended by a SIGKILL from outside', 'outside'))
    expect('a command that holds 60 MB and reserves 1 GB', ran(command(_HOLDS, 60, directory / 'pid'), 60, 200),
           (None, ''))
    # Another program of the machine, over the limit as well: not below the command, so it has to live on.
    with subprocess.Popen(command(_HOLDS, 300, directory / 'neighbour', 'stays'), stdout=subprocess.PIPE) as neighbour:
        try:
            neighbour.stdout.readline()
            hungry = command(_HOLDS, 0, directory / 'pid')
            for how, asked in (('itself', hungry), ('below it', ['sh', '-c', '"$@"; exit $?', 'sh', *hungry])):
                expect(f'a command that allocates without end, {how}', ran(asked, 60, 200),
                       ('the test held more than 200 MB', 'memory'))
                pid, until = (
                    directory / 'pid').read_text().strip(), time.monotonic() + 20
                while runs(pid) and time.monotonic() < until:
                    time.sleep(LOOK)   # it gives its memory back first
                expect(f'... and still runs, {how}', runs(pid), False)
            expect('... and the neighbour of both was ended',
                   neighbour.poll(), None)
            expect('... which runs', runs(neighbour.pid), True)
        finally:
            neighbour.kill()
    before = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    prints = command(
        "for _ in range(300): print('x' * 2**20)\nprint('last FAILED')\nraise SystemExit(1)")
    expect('a command that prints 300 MB', ran(
        prints, 60, 4096), ('last FAILED', ''))
    grown = (resource.getrusage(resource.RUSAGE_SELF).ru_maxrss - before) // 1024
    expect(
        f'... of which the run keeps little ({grown} MB)', grown < 100, True)


def self_test():
    """Mutants of a project made in a temporary directory, through run(): what each was judged, how often each
    command ran, and that every file is as it was; and what moved() says. Exit status 0, or 1 with a line a failure."""
    failures = []

    def expect(what, got, wanted):
        if got != wanted:
            failures.append(f'{what}: {got!r}, expected {wanted!r}')

    def mutant(name, old, new, command, target='code'):
        return {'name': name, 'file': 'code.py', 'old': old, 'new': new, 'target': target,
                'command': [sys.executable, '-B', '{repo}/check.py', command], 'spec': 'self-test'}

    with tempfile.TemporaryDirectory(prefix='net_mutate_') as directory:
        repo = pathlib.Path(directory) / 'repo'
        build = pathlib.Path(directory) / 'build'
        repo.mkdir()
        (repo / 'CMakeLists.txt').write_text(_PROJECT)
        (repo / 'check.py').write_text(_CHECK)
        (repo / 'code.py').write_text(_CODE)
        configured = subprocess.run(['cmake', '-S', str(repo), '-B', str(build), f'-DPYTHON={sys.executable}'],
                                    capture_output=True, text=True)
        if configured.returncode != 0:
            print(
                f'net_mutate: the self-test project does not configure:\n{configured.stdout}{configured.stderr}')
            return 1
        mutants = [
            mutant('caught', 'LIMIT = 3', 'LIMIT = 4', 'limit'),
            mutant('not looked at', "GREETING = 'hello'",
                   "GREETING = 'hullo'", 'limit'),
            mutant('moved away', 'LIMIT = 30', 'LIMIT = 4', 'limit'),
            mutant('does not build', 'BROKEN = False',
                   'BROKEN = True', 'limit'),
            # a command that fails on the code as it is: neither of its mutants is evidence, nor run
            mutant('caught by a broken command',
                   'LIMIT = 3', 'LIMIT = 5', 'broken'),
            mutant('not looked at by a broken command',
                   "GREETING = 'hello'", "GREETING = 'hallo'", 'broken'),
            # the same command beside a target that does not build: its own baseline, not the one above
            mutant('a target that never builds', 'LIMIT = 3',
                   'LIMIT = 6', 'limit', target='never'),
        ]
        verdicts = run(mutants, build, repo, 2,
                       (120, 4096), say=lambda _: None)
        counts = counted(verdicts)
        expect('the verdicts, in order', [verdict for verdict, _ in verdicts],
               ['KILLED', 'SURVIVED', 'NOT APPLIED', 'NOT COMPILED', 'NOT JUDGED', 'NOT JUDGED', 'NOT JUDGED'])
        expect('a run with a mutant not judged fails',
               exit_status(counts, len(mutants)), 1)
        expect('a run with every mutant killed passes',
               exit_status(counted([('KILLED', ''), ('KILLED', '')]), 2), 0)
        expect('a run with every mutant killed or not judged fails',
               exit_status(counted([('KILLED', ''), ('NOT JUDGED', '')]), 2), 1)
        expect('why the broken command judged nothing',
               'the command fails too' in verdicts[4][1], True)
        expect('... and its second mutant', verdicts[5][1], verdicts[4][1])
        expect('why the target that never builds judged nothing',
               'never does not build' in verdicts[6][1], True)
        runs = (repo / 'runs.log').read_text().split('\n')
        # limit: once on the code as it is, then with the mutant it catches and the one it does not look at; the
        # mutant that does not build never runs. broken: once, on the code as it is - its two mutants are not run.
        expect('how often each command ran', sorted(line for line in runs if line.startswith(('limit', 'broken'))),
               ['broken 3', 'limit 3', 'limit 3', 'limit 4'])
        # never: built on the code as it is (and again at the end, from the files put back), never with its mutant
        expect('the target that never builds, built with its mutant',
               'never 6' in runs, False)
        expect('every file as it was', (repo / 'code.py').read_text(), _CODE)
        expect('no copies left', (build / 'net_mutate_kept').exists(), False)

        # A command that takes a second on the code as it is and does not end with the fault in, by its own account.
        # And one that holds 100 MB, and allocates without end with the fault in.
        def judged(ended, limits):
            def ask(_command, repo, *_limits):
                usual = (repo / 'code.py').read_text() == _CODE
                return Ran(None, '', 1.0, 100.0) if usual else Ran(f'ended: {ended}', ended, 1.0, 100.0)

            return run(mutants[:1], build, repo, 2, limits, say=lambda _: None, ask=ask)[0]

        for ended, limits, verdict, said in (
                ('time', (9, 4096), 'TIMEOUT',
                 'ended: time, 1.0 s on the code as it is: --patience 10 or more'),
                ('time', (10, 100), 'KILLED',
                 'ended: time, 1.0 s on the code as it is'),
                ('memory', (300, 399), 'MEMORY',
                 'ended: memory, 100 MB on the code as it is: --memory 400 or more'),
                ('memory', (1, 400), 'KILLED',
                 'ended: memory, 100 MB on the code as it is'),
                ('outside', (300, 4096), 'NOT JUDGED', 'ended: outside'),
                ('', (300, 4096), 'KILLED', '')):
            expect(f'a run ended by {ended or "itself"} within {limits[0]} s and {limits[1]} MB', judged(ended, limits),
                   (verdict, said))
        for verdict in ('TIMEOUT', 'MEMORY'):
            expect(f'a run with every mutant killed or {verdict} fails',
                   exit_status(counted([('KILLED', ''), (verdict, '')]), 2), 1)
        self_test_limits(expect, pathlib.Path(directory))
        self_test_moved(expect, pathlib.Path(directory))
    for line in failures:
        print(f'net_mutate: {line}')
    print(f"net_mutate: {'FAILED' if failures else 'ok'}")
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        'specs', nargs='*', help=f'spec files (default: all of {SPECS.relative_to(REPO)})')
    parser.add_argument(
        '--build', help='the configured build directory of the test tree')
    parser.add_argument('--check', action='store_true',
                        help='say which mutants no longer apply to the code; build and run nothing')
    parser.add_argument('--moved', nargs='?', const='HEAD', metavar='WHERE',
                        help='say which mutants lie in another function than in WHERE, a git revision (default HEAD) '
                             'or a directory')
    parser.add_argument(
        '--only', help='run the mutants whose name, file, target or spec contains this')
    parser.add_argument('--list', action='store_true',
                        help='show the mutants and run nothing')
    parser.add_argument('--jobs', type=int, default=6,
                        help='build jobs (default 6)')
    parser.add_argument('--patience', type=int, default=300,
                        help='seconds a test command may run (default 300)')
    parser.add_argument('--memory', type=int, default=4096,
                        help='MB a test command may hold (default 4096)')
    parser.add_argument('--self-test', action='store_true',
                        help='mutants of a project made in a temporary directory, one of every verdict')
    options = parser.parse_args()
    if options.self_test:
        return self_test()

    paths = [pathlib.Path(spec)
             for spec in options.specs] or sorted(SPECS.glob('*.py'))
    mutants = load(paths)
    if options.only:
        mutants = [mutant for mutant in mutants
                   if any(options.only in str(mutant[field]) for field in ('name', 'file', 'target', 'spec'))]
    if options.check:
        return check(mutants)
    if options.moved:
        if pathlib.Path(options.moved).is_dir():
            return moved(mutants, pathlib.Path(options.moved).resolve())
        with tempfile.TemporaryDirectory(prefix='net_mutate_') as directory:
            return moved(mutants, state_of(options.moved, REPO, pathlib.Path(directory)))
    if not options.list:
        if not options.build:
            parser.error('--build is needed to run mutants')
        build = pathlib.Path(options.build).resolve()
        if not (build / 'build.ninja').exists() and not (build / 'Makefile').exists():
            sys.exit(f'net_mutate: {build} is no configured build directory')
    if options.list or not mutants:
        for mutant in mutants:
            print(
                f"{mutant['spec']:28} {mutant['target']:26} {mutant['name']}")
        print(f'{len(mutants)} mutant(s)')
        return 0 if mutants or options.list else 2

    with open(build / 'net_mutate.lock', 'w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            sys.exit(f'net_mutate: another run is using {build}')

        def interrupted(number, _):
            raise KeyboardInterrupt(f'signal {number}')

        signal.signal(signal.SIGTERM, interrupted)
        counts = counted(run(mutants, build, REPO, options.jobs, (options.patience, options.memory),
                             say=lambda line: print(line, flush=True)))
        print(summary(counts, len(mutants)))
        return exit_status(counts, len(mutants))


if __name__ == '__main__':
    sys.exit(main())
