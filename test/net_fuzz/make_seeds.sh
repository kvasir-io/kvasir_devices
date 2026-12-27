#!/usr/bin/env bash
# Minimise the working corpora into the committed seed corpus.
#
#   ./make_seeds.sh                 # every target
#   ./make_seeds.sh fuzz_icmp       # one target
#   ./make_seeds.sh --build DIR     # the fuzz targets built in DIR (default ../../build/clang/net_fuzz)
#
# WHY THIS EXISTS
#
# `corpus/` is gitignored, and rightly so: it is 99 MB of libFuzzer output that
# regenerates itself on every run. But that meant the coverage bought by hours
# of fuzzing lived only on one developer's disk, and CI had nothing to replay -
# so the replay (ctest net_fuzz_*) had no inputs and a fresh clone started from zero
# every time.
#
# `-merge=1` solves it: it keeps only the inputs that add edge coverage and
# drops the rest. Thousands of near-duplicate files collapse to a few hundred
# small ones, which is small enough to commit and is the thing worth keeping -
# the corpus's *coverage*, not its bulk.
#
# Run this after a long soak, then `git add seeds/` (the seeds directory is
# deliberately NOT gitignored, unlike corpus/).

set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"

# the fuzz targets of a clang test tree (`just net-fuzz` builds them): --build, else build/clang's
BUILD="../../build/clang/net_fuzz"
ONLY=""
while [[ $# -gt 0 ]]; do
    case "$1" in
    --build)
        BUILD="$2"
        shift 2
        ;;
    *)
        ONLY="$1"
        shift
        ;;
    esac
done

TARGETS=(fuzz_frame fuzz_ipv6 fuzz_icmp fuzz_tlv fuzz_dhcp fuzz_dns fuzz_tc6 fuzz_ch390 fuzz_tcp fuzz_tcp_board)
TARGETS+=(fuzz_tcp_dsack fuzz_tcp_frto fuzz_tcp_ring fuzz_tcp_ring_of_four fuzz_tcp_arena fuzz_tcp_service)
TARGETS+=(fuzz_tcp_staging fuzz_tcp_queue fuzz_services fuzz_line_server)
TARGETS+=(fuzz_w5500_rx fuzz_cyw43_control fuzz_cyw43_join fuzz_address_text fuzz_iperf fuzz_captive_dns)
# Not here: fuzz_sim. One of its runs is a whole transfer between two nodes (a tenth of a second), so a merged corpus
# of some hundred inputs would make its replay a minute long. Its seeds are eight schedules written by hand.

[[ -d "$BUILD" ]] || {
    echo "$BUILD is missing - run \`just net-fuzz\` first" >&2
    exit 1
}

for target in "${TARGETS[@]}"; do
    [[ -n "$ONLY" && "$ONLY" != "$target" ]] && continue
    [[ -x "$BUILD/$target" ]] || {
        echo "no $BUILD/$target - skipping" >&2
        continue
    }

    mkdir -p "seeds/$target"

    # Merge INTO the existing seeds rather than replacing them. A seed that was
    # added by hand - a crash reproducer, a frame from a capture - is kept for
    # the same reason any other input is: because it covers an edge nothing else
    # does. Rebuilding the directory from scratch would silently drop it.
    before=$(find "seeds/$target" -type f | wc -l)
    sources=("corpus/$target")
    [[ -d "regressions/$target" ]] && sources+=("regressions/$target")

    "$BUILD/$target" -merge=1 -timeout=10 -rss_limit_mb=2048 \
        "seeds/$target" "${sources[@]}" >/dev/null 2>&1 || true

    after=$(find "seeds/$target" -type f | wc -l)
    printf '%-12s %5d seeds (was %d), %s\n' \
        "$target" "$after" "$before" "$(du -sh "seeds/$target" | cut -f1)"
done

echo
echo "seeds/ is committed - review with 'git status seeds' and 'git add seeds'"
