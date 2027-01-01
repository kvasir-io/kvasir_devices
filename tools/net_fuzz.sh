#!/usr/bin/env bash
# The network stack's fuzz targets (test/net_fuzz), fuzzed for a while - the test suite only replays what is kept.
#
#   tools/net_fuzz.sh                          # every target for 60 s
#   tools/net_fuzz.sh --seconds 300            # ... for five minutes each
#   tools/net_fuzz.sh --target fuzz_tcp        # one target (fuzz_tcp_board, fuzz_tcp_dsack, fuzz_tcp_frto: the same
#                                              # source at a device's sizing, plain, with D-SACK, with F-RTO;
#                                              # fuzz_tcp_ring, fuzz_tcp_ring_of_four, fuzz_tcp_arena,
#                                              # fuzz_tcp_service (their port of the service class): with other
#                                              # connections that receive beside it, on a shared receive ring of two
#                                              # or four frames or a contended arena; fuzz_tcp_staging,
#                                              # fuzz_tcp_queue: behind a driver's staging ring)
#   tools/net_fuzz.sh --without fuzz_tcp_ring  # every target but this one; may come more than once
#   tools/net_fuzz.sh --build DIR              # the clang tree they are built in (default build/clang; configured
#                                              # here when it is none yet)
#   tools/net_fuzz.sh --summary FILE           # the closing table once more, as Markdown, appended to FILE
#
# Each target runs on its working corpus (test/net_fuzz/corpus/<target>: kept between runs, not in git) and on its
# committed seeds. What one finds lands in test/net_fuzz/crashes/ (triage: test/net_fuzz/regressions/README.md),
# its whole output in <build>/net_fuzz/logs/<target>.log. At the end a line a target: how often it ran its input
# function, how often a second, how many inputs its corpus has now, and whether it found something. Exit 1 when any
# target did, or did not run at all.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="${ROOT}/build/clang"
SECONDS_EACH=60
TARGET=""
WITHOUT=()
SUMMARY=""
JOBS="$(nproc)"

while [[ $# -gt 0 ]]; do
    case "$1" in
    --seconds)
        SECONDS_EACH="$2"
        shift 2
        ;;
    --target)
        TARGET="$2"
        shift 2
        ;;
    --without)
        WITHOUT+=("$2")
        shift 2
        ;;
    --build)
        BUILD="$2"
        shift 2
        ;;
    --summary)
        SUMMARY="$2"
        shift 2
        ;;
    --jobs)
        JOBS="$2"
        shift 2
        ;;
    *)
        sed -n '2,/^#$/p; /^#   tools/,/^#$/p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2
        exit 2
        ;;
    esac
done
case "$SECONDS_EACH" in
'' | *[!0-9]*)
    echo "net_fuzz: --seconds takes a number" >&2
    exit 2
    ;;
esac

FUZZ="${ROOT}/test/net_fuzz"
# A target is a source, fuzz_<name>.cpp - or one built from another's source at another sizing, as the line
# net_fuzz_target(<source> SHAPE <shape>) of test/net_fuzz/CMakeLists.txt declares: <source>_<shape>.
shaped=()
while read -r source shape; do
    shaped+=("${source}_${shape}")
done < <(sed -n 's/^net_fuzz_target(\([a-z0-9_]*\) SHAPE \([a-z0-9_]*\)).*/\1 \2/p' "${FUZZ}/CMakeLists.txt")
if [[ -n "$TARGET" ]]; then
    [[ -f "${FUZZ}/${TARGET}.cpp" || " ${shaped[*]} " == *" ${TARGET} "* ]] || {
        echo "net_fuzz: no target '${TARGET}' (test/net_fuzz/${TARGET}.cpp, or a SHAPE in its CMakeLists.txt)" >&2
        exit 2
    }
    targets=("$TARGET")
else
    targets=()
    for source in "${FUZZ}"/fuzz_*.cpp; do
        targets+=("$(basename "$source" .cpp)")
    done
    targets+=("${shaped[@]}")
fi
for left_out in "${WITHOUT[@]}"; do
    [[ " ${targets[*]} " == *" ${left_out} "* ]] || {
        echo "net_fuzz: no target '${left_out}' to leave out" >&2
        exit 2
    }
    kept=()
    for target in "${targets[@]}"; do
        [[ "$target" == "$left_out" ]] || kept+=("$target")
    done
    targets=("${kept[@]}")
    echo "net_fuzz: ${left_out} is left out"
done
[[ ${#targets[@]} -ne 0 ]] || {
    echo "net_fuzz: every target is left out" >&2
    exit 2
}

# A tree of its own making where there is none: clang (libFuzzer is clang's), the SDK beside this checkout where
# there is one - the test tree fetches it otherwise.
if [[ ! -f "${BUILD}/CMakeCache.txt" ]]; then
    sdk=()
    [[ -f "${ROOT}/../Kvasir_SDK/cmake/kvasir_sdk_targets.cmake" ]] &&
        sdk=(-DKVASIR_ROOT="$(cd "${ROOT}/../Kvasir_SDK" && pwd)")
    cmake -S "${ROOT}/test" -B "${BUILD}" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O3 \
        -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ \
        -DCMAKE_COMPILE_WARNING_AS_ERROR=ON "${sdk[@]}" >/dev/null || exit 1
fi
cmake --build "${BUILD}" -j"${JOBS}" --target "${targets[@]}" || exit 1

LOGS="${BUILD}/net_fuzz/logs"
mkdir -p "${FUZZ}/crashes" "${LOGS}"
failed=()
rows=()
for target in "${targets[@]}"; do
    mkdir -p "${FUZZ}/corpus/${target}"
    echo "=== ${target} (${SECONDS_EACH} s)"
    log="${LOGS}/${target}.log"
    result="nothing found"
    "${BUILD}/net_fuzz/${target}" "${FUZZ}/corpus/${target}" "${FUZZ}/seeds/${target}" \
        -max_total_time="${SECONDS_EACH}" -timeout=10 -rss_limit_mb=2048 -artifact_prefix="${FUZZ}/crashes/" \
        -print_final_stats=1 >"$log" 2>&1 || {
        failed+=("$target")
        result="FOUND SOMETHING"
    }
    tail -3 "$log"
    # libFuzzer's closing lines: "stat::number_of_executed_units: N", "stat::average_exec_per_sec: N".
    executed="$(sed -n 's/^stat::number_of_executed_units: *//p' "$log" | tail -1)"
    rate="$(sed -n 's/^stat::average_exec_per_sec: *//p' "$log" | tail -1)"
    if [[ -z "$executed" || "$executed" = 0 ]]; then
        # A target that ran nothing says nothing about the code: not a pass.
        [[ "$result" = "nothing found" ]] && {
            failed+=("$target")
            result="DID NOT RUN"
        }
        executed="${executed:-0}"
    fi
    inputs="$(find "${FUZZ}/corpus/${target}" -type f | wc -l)"
    rows+=("${target}|${executed}|${rate:-0}|${inputs}|${result}")
done

echo
printf '%-22s %14s %10s %8s  %s\n' target executions "a second" corpus result
for row in "${rows[@]}"; do
    IFS='|' read -r target executed rate inputs result <<<"$row"
    printf '%-22s %14s %10s %8s  %s\n' "$target" "$executed" "$rate" "$inputs" "$result"
done
if [[ -n "$SUMMARY" ]]; then
    {
        echo "| target | executions | a second | corpus | result |"
        echo "|---|---:|---:|---:|---|"
        for row in "${rows[@]}"; do
            IFS='|' read -r target executed rate inputs result <<<"$row"
            echo "| ${target} | ${executed} | ${rate} | ${inputs} | ${result} |"
        done
    } >>"$SUMMARY"
fi

if [[ ${#failed[@]} -ne 0 ]]; then
    echo "net_fuzz: ${failed[*]}: reproducers in test/net_fuzz/crashes/, triage: test/net_fuzz/regressions/README.md" >&2
    exit 1
fi
