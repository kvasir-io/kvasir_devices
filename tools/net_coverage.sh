#!/usr/bin/env bash
# Region coverage of the network stack (src/kvasir/Net, without drivers/) and, apart, of its link drivers
# (src/kvasir/Net/drivers, through their host models) from the unit tests (test/net), each against a floor that only
# ever goes up: lowering one to make a red build green is the one change that makes the check pointless.
#
#   tools/net_coverage.sh                                          # report
#   tools/net_coverage.sh --threshold 90                           # fail under 90 % (the stack)
#   tools/net_coverage.sh --threshold 90 --driver-threshold 68     # and under 68 % (the drivers)
#   tools/net_coverage.sh --html             # and build/coverage/html/index.html
#   tools/net_coverage.sh --lines            # and, per file, the lines NO run reaches (below)
#   tools/net_coverage.sh --lines --fuzz --live              # ... with the fuzz seeds and a live run counted in
#   tools/net_coverage.sh --unreached Tcp.hpp                # those lines of one file, as ranges
#   tools/net_coverage.sh --run-jobs 4                       # that many test programs at a time (default: as --jobs,
#                                                            # one core each, fewer where memory is short)
#
# --lines reads every program with its own profile and merges the result (tools/net_coverage_lines.py): the region
# report above merges the profiles first, and functions of one name that differ by their traits then lose their
# counters ("functions have mismatched data"), so it under-reports and is kept only for the floors. --fuzz adds each
# fuzz target on its committed seeds and reproducers, --live the stack as a process against the kernel in a private
# namespace (test/net_live/live_smoke.py through net_ns.py: needs unshare, dnsmasq and the real clock - a bench
# option, not CI's).
#
# Its own clang tree (build/coverage, instrumented: -fprofile-instr-generate -fcoverage-mapping), so a plain test run
# never rebuilds the world or measures a stale profile. Needs clang, clang++, llvm-profdata and llvm-cov.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${ROOT}/build/coverage"
THRESHOLD=""
DRIVER_THRESHOLD=""
HTML=""
LINES=""
FUZZ=""
LIVE=""
UNREACHED=""
JOBS="$(nproc)"
RUN_JOBS=""
RUN_MEMORY=1000 # MB a test program may need beside the others: more than the largest takes

while [[ $# -gt 0 ]]; do
    case "$1" in
    --threshold)
        THRESHOLD="$2"
        shift 2
        ;;
    --driver-threshold)
        DRIVER_THRESHOLD="$2"
        shift 2
        ;;
    --html)
        HTML=1
        shift
        ;;
    --lines)
        LINES=1
        shift
        ;;
    --fuzz)
        FUZZ=1
        LINES=1
        shift
        ;;
    --live)
        LIVE=1
        LINES=1
        shift
        ;;
    --unreached)
        UNREACHED="$2"
        LINES=1
        shift 2
        ;;
    --jobs | -j)
        JOBS="$2"
        shift 2
        ;;
    --run-jobs)
        RUN_JOBS="$2"
        shift 2
        ;;
    -h | --help)
        sed -n '2,24p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'
        exit 0
        ;;
    *)
        echo "unknown argument: $1" >&2
        exit 2
        ;;
    esac
done

for tool in clang clang++ llvm-profdata llvm-cov; do
    command -v "$tool" >/dev/null || {
        echo "$tool is required" >&2
        exit 1
    }
done

sdk=()
[[ -n "${KVASIR_ROOT:-}" ]] || { [[ -f "${ROOT}/../Kvasir_SDK/cmake/kvasir_sdk_targets.cmake" ]] && sdk=(-DKVASIR_ROOT="$(cd "${ROOT}/../Kvasir_SDK" && pwd)"); }
if [[ ! -f "${BUILD_DIR}/build.ninja" ]]; then
    CC=clang CXX=clang++ cmake -S "${ROOT}/test" -B "${BUILD_DIR}" -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_CXX_FLAGS_RELEASE=-O0 -DCMAKE_COMPILE_WARNING_AS_ERROR=ON \
        -DCMAKE_CXX_FLAGS="-fprofile-instr-generate -fcoverage-mapping" \
        -DCMAKE_EXE_LINKER_FLAGS="-fprofile-instr-generate" "${sdk[@]}" >/dev/null
fi

# an existing tree learns of tests added since it was configured - and of its C compiler: one configured before a test
# brought C sources in has none, and CMake would take cc, which does not know the flags of an instrumented build
cmake -DCMAKE_C_COMPILER="$(command -v clang)" "${BUILD_DIR}" >/dev/null

# the unit tests of label `net` whose command is their own executable (not the python checks, not the fuzz replays);
# one not built yet has no command in ctest's listing, which is every one in a fresh tree
mapfile -t TESTS < <(ctest --test-dir "${BUILD_DIR}" -N -L net --show-only=json-v1 | python3 -c '
import json, os, sys
for t in json.load(sys.stdin)["tests"]:
    c = t.get("command")
    if t["name"].startswith("test_") and (not c or os.path.basename(c[0]) == t["name"]):
        print(t["name"])')
[[ ${#TESTS[@]} -gt 0 ]] || {
    echo "no net unit tests in ${BUILD_DIR}" >&2
    exit 1
}
cmake --build "${BUILD_DIR}" -j"${JOBS}" --target "${TESTS[@]}"

PROFILES="${BUILD_DIR}/profiles"
rm -rf "${PROFILES}"
mkdir -p "${PROFILES}"
# Several at a time, each with a profile file of its own: what the merge below adds up does not depend on their order.
if [[ -z "$RUN_JOBS" ]]; then
    fit=$(awk -v each="$RUN_MEMORY" '/^MemAvailable:/ { print int($2 / 1024 / each) }' /proc/meminfo)
    RUN_JOBS=$((fit < 1 ? 1 : fit < JOBS ? fit : JOBS))
fi
# shellcheck disable=SC2016  # expanded by the inner shell, a program each
mapfile -t FAILED < <(printf '%s\n' "${TESTS[@]}" |
    PROFILES="$PROFILES" PROGRAMS="${BUILD_DIR}/net" xargs -P "$RUN_JOBS" -I '{}' bash -c \
        'LLVM_PROFILE_FILE="$PROFILES/$1.profraw" "$PROGRAMS/$1" >/dev/null 2>&1 || echo "$1"' _ '{}')
((${#FAILED[@]} == 0)) ||
    echo "note: ${#FAILED[@]} test(s) failed (${FAILED[*]}) - coverage below is still valid, but fix them first"
BINARIES=("${TESTS[@]/#/${BUILD_DIR}/net/}")

llvm-profdata merge -sparse "${PROFILES}"/*.profraw -o "${BUILD_DIR}/coverage.profdata"
OBJECTS=("${BINARIES[0]}")
for binary in "${BINARIES[@]:1}"; do OBJECTS+=(-object "$binary"); done
SCOPE="${ROOT}/src/kvasir/Net"
IGNORE=(-ignore-filename-regex='/drivers/')

llvm-cov report "${OBJECTS[@]}" -instr-profile="${BUILD_DIR}/coverage.profdata" "${IGNORE[@]}" "${SCOPE}"
echo
echo "link drivers (src/kvasir/Net/drivers, their host models):"
llvm-cov report "${OBJECTS[@]}" -instr-profile="${BUILD_DIR}/coverage.profdata" "${SCOPE}/drivers" | tail -n 1
if [[ -n "$HTML" ]]; then
    llvm-cov show "${OBJECTS[@]}" -instr-profile="${BUILD_DIR}/coverage.profdata" -format=html \
        -output-dir="${BUILD_DIR}/html" "${IGNORE[@]}" "${SCOPE}" >/dev/null
    echo "HTML report: ${BUILD_DIR}/html/index.html"
fi
# regions <what> <floor> <llvm-cov path arguments...>: the region percentage against its floor
regions() {
    local what="$1" floor="$2" percent
    shift 2
    percent=$(llvm-cov export "${OBJECTS[@]}" -instr-profile="${BUILD_DIR}/coverage.profdata" -summary-only "$@" \
        2>/dev/null |
        python3 -c 'import json,sys; print("%.2f" % json.load(sys.stdin)["data"][0]["totals"]["regions"]["percent"])')
    if python3 -c "import sys; sys.exit(0 if ${percent} >= ${floor} else 1)"; then
        echo "pass: ${what} region coverage ${percent} % (floor ${floor} %)"
    else
        echo "FAIL: ${what} region coverage ${percent} % is below the ${floor} % floor" >&2
        return 1
    fi
}

# The lines no run reaches: every program with its own profile, the results merged.
if [[ -n "$LINES" ]]; then
    PAIRS=()
    for t in "${TESTS[@]}"; do PAIRS+=("${BUILD_DIR}/net/${t}=${PROFILES}/${t}.profraw"); done
    if [[ -n "$FUZZ" ]]; then
        # The sources, and the shapes CMakeLists.txt builds of one: net_fuzz_target(<source> SHAPE <shape>).
        mapfile -t FUZZERS < <(
            cd "${ROOT}/test/net_fuzz" && ls fuzz_*.cpp | sed 's/\.cpp$//'
            sed -n 's/^net_fuzz_target(\([a-z0-9_]*\) SHAPE \([a-z0-9_]*\)).*/\1_\2/p' \
                "${ROOT}/test/net_fuzz/CMakeLists.txt"
        )
        cmake --build "${BUILD_DIR}" -j"${JOBS}" --target "${FUZZERS[@]}"
        for f in "${FUZZERS[@]}"; do
            inputs=()
            for d in "${ROOT}/test/net_fuzz/seeds/$f" "${ROOT}/test/net_fuzz/regressions/$f"; do
                [[ -d "$d" ]] && inputs+=("$d")
            done
            [[ ${#inputs[@]} -gt 0 ]] || continue
            LLVM_PROFILE_FILE="${PROFILES}/${f}.profraw" "${BUILD_DIR}/net_fuzz/$f" "${inputs[@]}" -runs=0 \
                -timeout=10 -rss_limit_mb=4096 >/dev/null 2>&1 || echo "note: $f did not replay clean"
            PAIRS+=("${BUILD_DIR}/net_fuzz/${f}=${PROFILES}/${f}.profraw")
        done
    fi
    if [[ -n "$LIVE" ]]; then
        cmake --build "${BUILD_DIR}" -j"${JOBS}" --target host_node
        live="${ROOT}/test/net_live"
        # %p: the node's own process; it writes its profile when net_ns.py ends it
        LLVM_PROFILE_FILE="${PROFILES}/live_%p.profraw" python3 -B "$live/net_ns.py" \
            --node "${BUILD_DIR}/net_live/host_node" --dhcp --node-arg=--socks5 --node-arg=1080 -- \
            python3 -B "$live/live_smoke.py" --ip4 '{ip4}' --ip6 '{ip6}' --iface '{iface}' --socks 1080 \
            --name kernel.test --megabytes 2 >"${BUILD_DIR}/live.log" 2>&1 ||
            echo "note: the live run failed (${BUILD_DIR}/live.log) - what it reached before is still counted"
        profiles=$(ls "${PROFILES}"/live_*.profraw 2>/dev/null | paste -sd, -)
        [[ -n "$profiles" ]] && PAIRS+=("${BUILD_DIR}/net_live/host_node=${profiles}")
    fi
    echo
    echo "lines no run reaches (every program read with its own profile):"
    if [[ -n "$UNREACHED" ]]; then
        python3 -B "${ROOT}/tools/net_coverage_lines.py" --scope "${SCOPE}" --jobs "${JOBS}" \
            --unreached "$UNREACHED" "${PAIRS[@]}"
    else
        python3 -B "${ROOT}/tools/net_coverage_lines.py" --scope "${SCOPE}" --jobs "${JOBS}" "${PAIRS[@]}"
    fi
fi

status=0
if [[ -n "$THRESHOLD" ]]; then regions "stack" "$THRESHOLD" "${IGNORE[@]}" "${SCOPE}" || status=1; fi
if [[ -n "$DRIVER_THRESHOLD" ]]; then regions "driver" "$DRIVER_THRESHOLD" "${SCOPE}/drivers" || status=1; fi
exit "$status"
