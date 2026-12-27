#!/usr/bin/env python3
"""The network stack's long run: every check that is too slow, or too fond of the real clock, for the test suite.

    tools/net_long_run.py [--out DIR] [--seeds 500] [--first 1] [--fuzz-seconds 110] [--lock FILE]
                          [--only STEP]... [--skip STEP]... [--list]

The test suite (ctest, CI) is what is deterministic and quick. The rest was run when somebody thought of it:

    tests       the suite itself, first - a long run on a tree that does not pass it says nothing
    sim         the simulated transfers over --seeds seeds a cell from --first on (just net-sim)
    live        the stack as a process against the kernel in a private namespace (just net-live)
    matrix      the kernel across its settings and across bad wires, every cell, with the kernel-to-kernel
                reference beside it (just net-matrix --full --reference)
    bridge      the same wires as a process of its own between the kernel's device and the node - what a board
                is tested through (just net-matrix --through-bridge)
    bench       the instructions a frame costs the stack, by default and with each optional mechanism - a count
                for the log, no verdict but "every run completed" (just net-bench)
    fuzz        every fuzz target for --fuzz-seconds (just net-fuzz)
    mutants     every kept fault put into the code, built and run (just net-mutate)

One after the other; a step that fails does not stop the next. DIR (default build/long_run) gets one log a step
and `status.txt`, written as the run goes - a line a step: its name, `ok` or `FAILED`, the seconds it took and the
last line it said - and a last line with the verdict. The exit status is 0 when every step that ran was ok.

`mutants` changes the source tree while it runs. Where something else builds from this tree, give the lock file
that something takes (--lock): the step holds it, exclusively, for as long as it runs.

Hours: the mutants are one of them, `sim` at 500 seeds half of another. Meant for a night, by whatever starts things
at night; `--only` for one step by hand.
"""
import argparse
import fcntl
import pathlib
import subprocess
import sys
import time

REPO = pathlib.Path(__file__).resolve().parent.parent


def steps(options):
    just = ['just', '--justfile', str(REPO / 'justfile')]
    return (
        ('tests', just + ['test']),
        ('sim', just + ['net-sim', str(options.seeds), str(options.first)]),
        ('live', just + ['net-live']),
        ('matrix', just + ['net-matrix', '--full', '--reference']),
        ('bridge', just + ['net-matrix', '--through-bridge']),
        ('bench', just + ['net-bench']),
        ('fuzz', just + ['net-fuzz', str(options.fuzz_seconds)]),
        ('mutants', just + ['net-mutate']),
    )


def last_line(log):
    lines = [line.strip() for line in log.read_text(
        errors='replace').splitlines() if line.strip()]
    return lines[-1][:160] if lines else ''


def run(name, command, log, lock):
    """The step, with everything it says in `log`; (ok, seconds)."""
    began = time.monotonic()
    with open(log, 'w') as out:
        held = None
        try:
            if lock is not None:
                held = open(lock, 'a')
                fcntl.flock(held, fcntl.LOCK_EX)
            status = subprocess.run(
                command, stdout=out, stderr=subprocess.STDOUT, cwd=REPO).returncode
        except OSError as error:
            out.write(f'net_long_run: {name}: {error}\n')
            status = 1
        finally:
            if held is not None:
                held.close()
    return status == 0, time.monotonic() - began


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', default=str(REPO / 'build' /
                        'long_run'), help='where the logs and status.txt go')
    parser.add_argument('--seeds', type=int, default=500,
                        help='seeds a cell of the simulation (default 500)')
    parser.add_argument('--first', type=int, default=1,
                        help='the first of them (default 1)')
    parser.add_argument('--fuzz-seconds', type=int, default=110,
                        help='seconds a fuzz target runs (default 110)')
    parser.add_argument(
        '--lock', help='a lock file to hold while the source tree is changed (the mutants)')
    parser.add_argument('--only', action='append', default=[],
                        metavar='STEP', help='run this step only')
    parser.add_argument('--skip', action='append', default=[],
                        metavar='STEP', help='leave this step out')
    parser.add_argument('--list', action='store_true',
                        help='show the steps and their commands, run nothing')
    options = parser.parse_args()

    planned = steps(options)
    names = [name for name, _ in planned]
    for name in options.only + options.skip:
        if name not in names:
            parser.error(f"no step '{name}' (the steps: {', '.join(names)})")
    chosen = [(name, command) for name, command in planned
              if (not options.only or name in options.only) and name not in options.skip]
    if options.list:
        for name, command in chosen:
            print(f"{name:8} {' '.join(command)}")
        return 0

    out = pathlib.Path(options.out)
    out.mkdir(parents=True, exist_ok=True)
    status_file = out / 'status.txt'
    began = time.monotonic()
    with open(status_file, 'w') as status:
        def say(line):
            print(line, flush=True)
            status.write(line + '\n')
            status.flush()

        say(f"net_long_run: started {time.strftime('%Y-%m-%d %H:%M')}, seeds {options.first}.."
            f"{options.first + options.seeds - 1}, logs in {out}")
        failed = []
        for name, command in chosen:
            log = out / f'{name}.log'
            ok, seconds = run(name, command, log,
                              options.lock if name == 'mutants' else None)
            if not ok:
                failed.append(name)
            say(f"{name:8} {'ok' if ok else 'FAILED':7} {seconds:7.0f} s  {last_line(log)}")
        verdict = 'ok' if not failed else 'FAILED: ' + ', '.join(failed)
        say(f"net_long_run: {verdict}; {len(chosen)} step(s) in {(time.monotonic() - began) / 60:.0f} min, "
            f"ended {time.strftime('%Y-%m-%d %H:%M')}")
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
