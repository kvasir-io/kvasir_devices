#!/usr/bin/env bash
# Builds packetdrill (github.com/google/packetdrill), which no distribution packages, for the test net_packetdrill: the
# scripts of test/net_live/packetdrill/ against the stack. Its source at one commit, the program alone, nothing
# installed. The last line printed is the program's path, for -DKVASIR_NET_PACKETDRILL (.github/workflows/ci.yml,
# `just net-packetdrill`).
#
#   tools/net_packetdrill.sh [DIR]         # the clone (default build/packetdrill); a second call builds what is missing
#
# Needs git (2.49: clone --revision), a C compiler, make, bison and flex.
set -euo pipefail

commit=953fe85185896634a07fbe84cadc9a185a2bafd7

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
dir="$(realpath -m "${1:-$root/build/packetdrill}")"
program_dir="$dir/gtests/net/packetdrill"

# .git, not the directory: git would take the repository around DIR for the clone
[[ -e "$dir/.git" ]] ||
    git clone --quiet -c advice.detachedHead=false --depth 1 --revision="$commit" \
        https://github.com/google/packetdrill.git "$dir"
if [[ "$(git -C "$dir" rev-parse HEAD)" != "$commit" ]]; then # cloned for an earlier commit
    git -C "$dir" fetch --quiet --depth 1 origin "$commit"
    git -C "$dir" checkout --quiet --detach "$commit"
    git -C "$dir" clean -fdxq
fi

cd "$program_dir"
[[ -e Makefile ]] || ./configure
# Its CFLAGS without -Wall -Werror: what the next compiler warns about in packetdrill is no failure of this repository.
make --silent -j"$(nproc)" packetdrill CFLAGS='-g -O1 -w'
echo "$program_dir/packetdrill"
