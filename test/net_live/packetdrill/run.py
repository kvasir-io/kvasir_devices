#!/usr/bin/env python3
"""packetdrill scripts against the network stack: every .pkt beside this file, through packetdrill's shared-object
interface (`--so_filename`, test/net_live/packetdrill_stack.cpp).

    run.py --so <build>/net_live/libkvasir_packetdrill.so --small-so <build>/net_live/libkvasir_packetdrill_small.so
           [--packetdrill PATH] [--only TEXT] [--trace] [SCRIPT...]

packetdrill (github.com/google/packetdrill) is not packaged by the distributions, tools/net_packetdrill.sh builds it;
--packetdrill names the binary, else `packetdrill` on PATH is taken. Without one the run ends with exit 2 (ctest: the
test net_packetdrill exists only with -DKVASIR_NET_PACKETDRILL=<path>). It needs no privilege and no network: the
stack under test is the shared object, its clock is packetdrill's (the scripts' "+3" costs no three seconds). It does
need memory it may lock (`ulimit -l`), more than the 8 MiB that are a usual limit: packetdrill locks all of its own.

The scripts are this repository's own, written from the RFCs: each names the rule it drives the stack into, and
where Linux behaves otherwise or chooses another of the answers an RFC allows, it says so with the kernel function.
A script with a line

    // expect-fail: TEXT

documents a deviation of the stack (docs/Net/Conformance.md): it must fail, with TEXT in packetdrill's report. When it
passes the deviation is gone - remove the line - and the run fails until then.

A script with a line

    // stack: small

is written for the stack in the second object (--small-so): receive queues of a few blocks from a shared arena, and the
switches that are off by default (PACKETDRILL_SMALL in packetdrill_stack.cpp). A script whose object is not given is
skipped, and said so; a run in which none is left fails.

Exit status: 0 every script as expected, 1 a script not (or none run), 2 no packetdrill.
"""
import argparse
import pathlib
import re
import resource
import shutil
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent

# The node's address and the script's, on 192.0.2.0/24 (RFC 5737), as packetdrill_stack.cpp has them by default.
ADDRESSES = ['--ip_version=ipv4', '--local_ip=192.0.2.2', '--remote_ip=192.0.2.1', '--netmask_ip=255.255.255.0',
             '--gateway_ip=192.0.2.1']


def expected_failure(script):
    for line in script.read_text().splitlines():
        found = re.match(r'\s*//\s*expect-fail:\s*(.+?)\s*$', line)
        if found:
            return found.group(1)
    return None


def needs_small_stack(script):
    return any(re.match(r'\s*//\s*stack:\s*small\s*$', line) for line in script.read_text().splitlines())


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--so', help='libkvasir_packetdrill.so')
    parser.add_argument(
        '--small-so', help='libkvasir_packetdrill_small.so, for the scripts marked "stack: small"')
    parser.add_argument('--packetdrill', default=shutil.which('packetdrill'))
    parser.add_argument('--only', default='',
                        help='the scripts whose name contains TEXT')
    parser.add_argument('--trace', action='store_true',
                        help='every segment the stack sends, on the standard error')
    parser.add_argument('scripts', nargs='*')
    options = parser.parse_args()
    if not options.packetdrill or not pathlib.Path(options.packetdrill).exists():
        print('run.py: no packetdrill (--packetdrill PATH): skipped')
        return 2
    # packetdrill runs each script from its own directory
    objects = {small: pathlib.Path(given).resolve()
               for small, given in ((False, options.so), (True, options.small_so)) if given}
    packetdrill = str(pathlib.Path(options.packetdrill).resolve())
    for so in objects.values():
        if not so.exists():
            print(f'run.py: no {so}')
            return 1
    scripts = [pathlib.Path(s).resolve()
               for s in options.scripts] or sorted(HERE.glob('*.pkt'))
    scripts = [s for s in scripts if options.only in s.name]
    # packetdrill locks its memory (mlockall), the shared object and its second thread's stack with it
    lockable = resource.getrlimit(resource.RLIMIT_MEMLOCK)[1]
    resource.setrlimit(resource.RLIMIT_MEMLOCK, (lockable, lockable))
    flags = 'counters' + (',trace' if options.trace else '')
    failed = 0
    skipped = 0
    for script in scripts:
        so = objects.get(needs_small_stack(script))
        if so is None:
            print(
                f'{script.name}: skipped, its object is not given (--so, --small-so)')
            skipped += 1
            continue
        result = subprocess.run([packetdrill, f'--so_filename={so}', f'--so_flags={flags}',
                                 *ADDRESSES, script.name], cwd=script.parent, capture_output=True, text=True,
                                timeout=300)
        report = (result.stdout + result.stderr).strip()
        expected = expected_failure(script)
        if expected is None:
            ok = result.returncode == 0
            verdict = 'pass' if ok else 'FAIL'
        elif result.returncode == 0:
            ok, verdict = False, 'PASSES, but expects to fail (remove its expect-fail line)'
        else:
            ok = expected in report
            verdict = 'fails as documented' if ok else f'FAILS, but not with "{expected}"'
        print(f'{script.name}: {verdict}')
        if not ok or options.trace:
            print('  ' + report.replace('\n', '\n  '))
        failed += not ok
    if failed and lockable != resource.RLIM_INFINITY:
        print(f'run.py: packetdrill may lock no more than {lockable // 1024} KiB of memory here (ulimit -l) and locks '
              'all of its own: "Resource temporarily unavailable", "Cannot allocate memory" or "failed to map segment" '
              'above is that limit, not the stack')
    ran = len(scripts) - skipped
    print(f'{ran} scripts, {failed} not as expected' +
          (f', {skipped} skipped' if skipped else ''))
    return 1 if failed or not ran else 0


if __name__ == '__main__':
    sys.exit(main())
