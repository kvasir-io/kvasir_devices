#!/usr/bin/env python3
"""Fetch real URLs through host_node's SOCKS front and directly, and compare.

    fetch.py --socks 127.0.0.1:1080 --urls urls.txt [--parallel 1,8] [--repeat 1] [--pause 0.5] [--only stack|direct]

Every URL of the list is fetched twice with curl: once the way this machine always fetches, once through the front,
that is through the stack's own TCP and resolver (`--socks5-hostname`: the name goes to the stack). The two must agree:
the same HTTP status and, unless the line says the page changes from one request to the next, the same bytes. With
HTTPS that is two oracles at once - TLS at the far end checks every byte the stack carried, and the comparison checks
what came out of it.

The list: one URL a line, `#` starts a comment, and after the URL optionally

    status          compare the HTTP status only (a page that differs from one request to the next)
    sha256=<hex>    the body must have this SHA-256 on both ways (a file with a published checksum)

`--parallel 1,8` runs the list once one at a time and once eight at a time through the front (more at once than the
front has sessions is allowed: the rest wait). `--pause` seconds lie between two requests of the sequential pass: this
talks to other people's servers.

`--only stack` (or `direct`) fetches one way and compares nothing: a pass whose capture holds that side's traffic
alone, so that the stack's retransmissions can be laid beside the kernel's on the same list.

One line a URL and pass; the exit status is 1 when anything disagreed (with `--only`: failed). No environment
variable is read - and curl is told to ignore the proxy variables too (`--noproxy` for the direct fetch, an explicit
proxy for the other).
"""
import argparse
import hashlib
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path


def parse_list(path):
    entries = []
    for line in Path(path).read_text().splitlines():
        fields = line.split('#', 1)[0].split()
        if not fields:
            continue
        entry = {'url': fields[0], 'status_only': False, 'sha256': None}
        for field in fields[1:]:
            if field == 'status':
                entry['status_only'] = True
            elif field.startswith('sha256='):
                entry['sha256'] = field.removeprefix('sha256=').lower()
            else:
                sys.exit(
                    f'fetch: {path}: do not understand {field!r} behind {fields[0]}')
        entries.append(entry)
    return entries


def fetch(url, directory, name, socks=None, timeout=600):
    """One curl. Returns (HTTP status, size, SHA-256 of the body, seconds, curl's own complaint if any)."""
    body = Path(directory) / name
    command = ['curl', '--silent', '--show-error', '--location', '--max-time', str(timeout), '--output', str(body),
               '--write-out', '%{http_code} %{time_total}']
    command += ['--proxy',
                f'socks5h://{socks}'] if socks else ['--noproxy', '*']
    result = subprocess.run(command + [url], capture_output=True, text=True)
    digest = hashlib.sha256()
    size = 0
    if body.exists():
        with open(body, 'rb') as data:
            while chunk := data.read(1 << 20):
                digest.update(chunk)
                size += len(chunk)
        body.unlink()
    fields = result.stdout.split()
    status = fields[0] if fields else '000'
    seconds = float(fields[1]) if len(fields) > 1 else 0.0
    complaint = result.stderr.strip().splitlines(
    )[-1] if result.returncode != 0 and result.stderr.strip() else ''
    return status, size, digest.hexdigest(), seconds, complaint


def fetch_one_way(entry, socks, directory, tag):
    """One way only (`--only`): no comparison, a result line. For a capture of one side's traffic alone."""
    url = entry['url']
    status, size, _, seconds, complaint = fetch(
        url, directory, f'{tag}.only', socks)
    passed = not complaint and status != '000'
    line = f'status {status}, {size} bytes in {seconds:.2f} s' + \
        (f'; curl said: {complaint}' if complaint else '')
    return passed, f"[{'PASS' if passed else 'FAIL'}] {url}: {line}"


def compare(entry, socks, directory, tag):
    """Both ways for one URL; returns (passed, the line to print)."""
    url = entry['url']
    direct = fetch(url, directory, f'{tag}.direct')
    through = fetch(url, directory, f'{tag}.stack', socks)
    problems = []
    if through[4]:
        problems.append(f'through the stack curl said: {through[4]}')
    if direct[0] != through[0]:
        problems.append(
            f'status {through[0]} through the stack, {direct[0]} directly')
    if not entry['status_only'] and direct[0] == through[0]:
        if direct[2] != through[2]:
            problems.append(
                f'{through[1]} bytes through the stack differ from the {direct[1]} fetched directly')
        if entry['sha256'] and through[2] != entry['sha256']:
            problems.append(
                'the body through the stack does not have the published checksum')
    megabytes = through[1] / 1e6
    rate = f', {megabytes * 8 / through[3]:.1f} Mbit/s' if through[3] > 0 and megabytes > 1 else ''
    seen = f'status {through[0]}, {through[1]} bytes in {through[3]:.2f} s{rate} (directly {direct[3]:.2f} s)'
    if problems:
        return False, f'[FAIL] {url}: ' + '; '.join(problems)
    return True, f'[PASS] {url}: {seen}'


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--socks', required=True,
                        metavar='HOST:PORT', help="host_node's SOCKS front")
    parser.add_argument('--urls', required=True,
                        help='the list of URLs (see above)')
    parser.add_argument('--parallel', default='1',
                        help='how many at once, a pass for each number (default 1)')
    parser.add_argument('--repeat', type=int, default=1,
                        help='how often the whole thing runs (default 1)')
    parser.add_argument('--only', choices=('direct', 'stack'),
                        help='fetch one way only and compare nothing: for a capture of that side alone')
    parser.add_argument('--pause', type=float, default=0.5,
                        help='seconds between two requests of a one-at-a-time pass (default 0.5)')
    options = parser.parse_args()
    entries = parse_list(options.urls)
    if not entries:
        sys.exit(f'fetch: {options.urls} names no URL')
    widths = [int(width) for width in options.parallel.split(',')]

    failed = 0
    done = 0
    with tempfile.TemporaryDirectory(prefix='net_fetch_') as directory:
        for round_number in range(options.repeat):
            for width in widths:
                again = f', round {round_number + 1}' if options.repeat > 1 else ''
                print(f'-- {len(entries)} URLs, {width} at once' + again,
                      flush=True)

                def one(index_entry, width=width, round_number=round_number):
                    index, entry = index_entry
                    tag = f'{round_number}_{width}_{index}'
                    if options.only:
                        return fetch_one_way(entry, options.socks if options.only == 'stack' else None, directory, tag)
                    return compare(entry, options.socks, directory, tag)

                if width == 1:
                    outcomes = []
                    for item in enumerate(entries):
                        outcomes.append(one(item))
                        print(outcomes[-1][1], flush=True)
                        time.sleep(options.pause)
                else:
                    with ThreadPoolExecutor(max_workers=width) as pool:
                        outcomes = list(pool.map(one, enumerate(entries)))
                    for _, line in outcomes:
                        print(line, flush=True)
                done += len(outcomes)
                failed += sum(1 for passed, _ in outcomes if not passed)
    print(f'\n{done} fetches ' + ('done' if options.only else 'compared') + f', {failed} ' +
          ('failed' if options.only else 'disagreed'))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
