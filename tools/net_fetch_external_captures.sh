#!/usr/bin/env bash
# Fetch two public capture collections and turn them into frame-corpus cases under test/net/frames/external/, which
# is gitignored: this script is how anyone reproduces them, so nobody's captures are redistributed.
#
#   tools/net_fetch_external_captures.sh                     # both collections
#   tools/net_fetch_external_captures.sh tcpdump             # just one: tcpdump | wireshark
#   tools/net_fetch_external_captures.sh --output DIR ...    # somewhere else than frames/external
#
#   tcpdump    tests/*.pcap and *.pcapng of tcpdump 4.99.7 (BSD-3), the GitHub archive of the tag's commit
#   wireshark  the attachments of the Wireshark wiki's SampleCaptures page (no licence stated), out of the wiki's git
#              repository at a pinned commit: .pcap, .pcapng, .cap, .ntar and their .gz up to 32 MB - archives and
#              other formats are skipped. Through git, not the web: gitlab.com's bot protection challenges a script
#              downloading the attachments one by one after a few dozen.
#
# Each capture becomes external/<collection>/<file>/, at most four cases named <collection>-<file>-<kind>-<n>,
# converted by net_capture_to_frames.py --adopt-destination: the stack is configured as the host each frame was sent
# to, so the frames are replayed byte for byte (frames/README.md, "Public captures"). Packets of other link types,
# and frames longer than a jumbo frame, are left out.
# A collection's directory is replaced as a whole on every run.
#
# Downloads are untrusted data. They go into a new temporary directory (removed on exit), never into the repository;
# nothing in them is executed, symbolic links in the tcpdump archive are dropped, and the converter reads them with
# `python3 -I` from outside that directory. Only the generated JSON reaches DIR. Needs curl, tar, git, python3.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONVERT="${ROOT}/tools/net_capture_to_frames.py"
OUTPUT="${ROOT}/test/net/frames/external"
JOBS="$(nproc)"

TCPDUMP_TAG="tcpdump-4.99.7"
TCPDUMP_COMMIT="1c950db294b52c99461c89e2a8d0e541d344cf5a"
TCPDUMP_URL="https://github.com/the-tcpdump-group/tcpdump/archive/${TCPDUMP_COMMIT}.tar.gz"
WIKI_REPO="https://gitlab.com/wireshark/wireshark.wiki.git"
WIKI_COMMIT="9039b6417288a235ca209239e389046bfa82163f"
WIKI_DIR="uploads/__moin_import__/attachments/SampleCaptures"
MAX_SIZE="32M"   # per wiki capture; the larger ones add bulk, not kinds of frame
MAX_FRAMES=20000 # read per capture
# Cases per capture, the kinds taken in turn. Every case is mutated byte by byte under the sanitizers, and once
# fetched these run with the rest of the corpus in every test run: uncapped, the two collections gave 11,000 cases.
MAX_CASES=4

collections=()
while [[ $# -gt 0 ]]; do
    case "$1" in
    --output)
        OUTPUT="$2"
        shift 2
        ;;
    tcpdump | wireshark)
        collections+=("$1")
        shift
        ;;
    -h | --help)
        sed -n '2,/^set -euo/{/^set -euo/d;s/^# \{0,1\}//;p}' "${BASH_SOURCE[0]}"
        exit 0
        ;;
    *)
        echo "unknown argument: $1 (tcpdump, wireshark, --output DIR)" >&2
        exit 2
        ;;
    esac
done
[[ ${#collections[@]} -gt 0 ]] || collections=(tcpdump wireshark)

TMP="$(mktemp -d "${TMPDIR:-/tmp}/net_captures.XXXXXX")"
trap 'rm -rf -- "${TMP:?}"' EXIT
cd "$TMP" # never inside a download directory

# tcpdump: the tests/ captures of the pinned commit.
fetch_tcpdump() {
    local into="$1"
    echo "tcpdump: ${TCPDUMP_URL} (${TCPDUMP_TAG})" >&2
    curl -fsSL --retry 3 --max-filesize 100M -o "$TMP/tcpdump.tar.gz" "$TCPDUMP_URL"
    tar -xzf "$TMP/tcpdump.tar.gz" -C "$into" --no-same-owner --no-same-permissions \
        --wildcards '*/tests/*.pcap' '*/tests/*.pcapng'
    find "$into" -type l -delete
    find "$into" -type f \( -name '*.pcap' -o -name '*.pcapng' \) -exec mv -n -t "$into" {} +
}

# wireshark: the SampleCaptures attachments at the pinned wiki commit - only that directory's blobs are fetched.
fetch_wireshark() {
    local into="$1" repo="$TMP/wiki"
    echo "wireshark: ${WIKI_REPO} at ${WIKI_COMMIT}, ${WIKI_DIR}/" >&2
    git init -q "$repo"
    git -C "$repo" remote add origin "$WIKI_REPO"
    git -C "$repo" fetch -q --depth 1 --filter=blob:none origin "$WIKI_COMMIT"
    git -C "$repo" sparse-checkout set --no-cone "/${WIKI_DIR}/"
    git -C "$repo" -c advice.detachedHead=false checkout -q "$WIKI_COMMIT"
    find "$repo/$WIKI_DIR" -maxdepth 1 -type f -size -"$MAX_SIZE" \( -iname '*.pcap' -o -iname '*.pcapng' \
        -o -iname '*.cap' -o -iname '*.ntar' -o -iname '*.pcap.gz' -o -iname '*.pcapng.gz' -o -iname '*.cap.gz' \
        -o -iname '*.ntar.gz' \) -exec mv -n -t "$into" {} +
}

# Convert every capture of a collection into $1/<file>/, in parallel.
convert_all() {
    local collection="$1" captures="$2" into="$3" origin="$4"
    # shellcheck disable=SC2016
    find "$captures" -maxdepth 1 -type f -print0 | sort -z |
        xargs -0 -P "$JOBS" -I {} bash -c '
            file="${1##*/}"
            id="${file//[^A-Za-z0-9._-]/_}"
            python3 -I "$2" "$1" --adopt-destination --quiet --max-cases "$6" --max-frames "$7" \
                --prefix "$3-$id-" --output "$4/$id" --origin "$5" >"$4/.log.$id" 2>&1 ||
                echo "unreadable" >>"$4/.log.$id"
        ' _ {} "$CONVERT" "$collection" "$into" "$origin" "$MAX_CASES" "$MAX_FRAMES" || true
}

status=0
for collection in "${collections[@]}"; do
    downloads="$TMP/download/$collection"
    staged="$TMP/out/$collection"
    mkdir -p "$downloads" "$staged"
    case "$collection" in
    tcpdump)
        fetch_tcpdump "$downloads"
        origin="tcpdump's test suite, ${TCPDUMP_TAG} tests/ (BSD-3)"
        ;;
    wireshark)
        fetch_wireshark "$downloads"
        origin="the Wireshark wiki's SampleCaptures (no licence stated)"
        ;;
    esac
    total=$(find "$downloads" -maxdepth 1 -type f | wc -l)
    convert_all "$collection" "$downloads" "$staged" "$origin"

    unreadable=0
    for log in "$staged"/.log.*; do
        if [[ ! -e "$log" ]] || ! grep -qx unreadable "$log"; then continue; fi
        echo "           unreadable: ${log##*/.log.}: $(head -n 1 "$log")" >&2
        unreadable=$((unreadable + 1))
    done
    used=$(find "$staged" -mindepth 1 -maxdepth 1 -type d | wc -l)
    cases=$(find "$staged" -name '*.json' -exec grep -ho '"name": ' {} + 2>/dev/null | wc -l || true)
    printf '%-10s %4d captures: %4d gave %5d cases, %d unreadable, the rest no Ethernet frame\n' \
        "$collection" "$total" "$used" "$cases" "$unreadable" >&2
    [[ "$used" -gt 0 ]] || status=1

    rm -f -- "$staged"/.log.*
    mkdir -p "$OUTPUT"
    rm -rf -- "${OUTPUT:?}/${collection:?}"
    mv -- "$staged" "$OUTPUT/$collection"
done
echo "-> $OUTPUT" >&2
exit "$status"
