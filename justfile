# Local development helpers for kvasir_devices.
#
# The library itself is header-only and has no build of its own: the top-level
# CMakeLists.txt is an INTERFACE target meant to be add_subdirectory'd by a
# firmware project. What is buildable here are the host test suites under
# test/, one CMake project: i2c - the I2C device engine and every chip
# description against a fake bus -, spi - the SPI drivers against the queued
# master's core -, usb - the USB device against a fake controller with the host
# on its other side -, display, gpio, input, net - the network stack and its
# link drivers (test/net; test/net_fuzz, its libFuzzer targets, replayed in a
# clang tree) -, and headers - every header compiled on its own. What they share
# is test/cmake/KvasirDevicesTest.cmake. Builds live in build/<config>/.
#
#   just                    # build + run the tests with the default config
#   just test gcc           # same, with gcc
#   just test clang Bme     # only tests matching "Bme" (and only their executables built)
#   just ci                 # the CI workflow through act, then the layer check
#   just test-all           # every config
#   just net                # the network stack's checks only (ctest label net)
#   just net-coverage       # its region coverage against the floors (build/coverage)
#   just net-live           # the stack as a Linux process against the kernel, in a private network namespace
#   just net-packetdrill    # packetdrill from source: its scripts are then among the network stack's checks
#   just net-mirror eth0 60 # this machine's own traffic on eth0, 60 s, through a stack that only listens
#   just net-fuzz 60        # fuzz each net target for a minute
#
# The Kvasir SDK is found or fetched: test/cmake/KvasirDevicesTest.cmake takes
# KVASIR_ROOT, else the sibling checkout, else clones it from GitHub - see `kvasir_root`.
#
# `just --list` shows everything.

set shell := ["bash", "-euo", "pipefail", "-c"]

root := source_directory()
self := source_file()   # not justfile(): that names the ROOT justfile when loaded as a module
tree := parent_directory(root)
build_root := root / "build"
jobs := num_cpus()

# Override with `just kvasir_root=/path test` or $KVASIR_ROOT. Passed to CMake only
# when it exists; without it the test tree fetches the SDK.
kvasir_root := env('KVASIR_ROOT', tree / 'Kvasir_SDK')
# The SDK's tools (tidy.py, layer_check.py): kvasir_root if it has them, else a shallow clone of master (no submodules)
# in .kvasir_sdk/, made by the first recipe that needs it (sdk-tools); `just clean-all` removes it.
sdk_tools := if path_exists(kvasir_root / "tools" / "tidy.py") == "true" { kvasir_root } else { root / ".kvasir_sdk" }

default_config := "clang"

# clang builds the suites with -Weverything and asan+ubsan (test/cmake/KvasirDevicesTest.cmake),
# gcc with the -Wall -Wextra -Wconversion set - they catch different things.
configs := "clang gcc"

default: test

[private]
flags config:
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{ config }}" in
        clang) echo "clang clang++" ;;
        gcc)   echo "gcc g++" ;;
        *)
            echo "unknown config '{{ config }}'; known: {{ configs }}" >&2
            exit 1 ;;
    esac

# Wipe a build tree whose recorded source directory is not this one any more -
# what a moved checkout leaves behind. Without this CMake refuses outright:
# "the current CMakeCache.txt directory ... is different than the directory".
#
# Also wipes a tree configured with another generator: every recipe here drives
# Ninja, and CMake refuses to switch a tree's generator in place.
[private]
guard dir src:
    #!/usr/bin/env bash
    set -euo pipefail
    cache="{{ dir }}/CMakeCache.txt"
    [ -f "$cache" ] || exit 0
    why=""
    home=$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$cache")
    [ "$home" = "{{ src }}" ] || why="source moved ($home)"
    p=$(sed -n 's/^KVASIR_ROOT:[A-Za-z]*=//p' "$cache" | head -1)
    [ -z "$p" ] || [ -d "$p" ] || why="KVASIR_ROOT gone ($p)"
    gen=$(sed -n 's/^CMAKE_GENERATOR:INTERNAL=//p' "$cache")
    [ "$gen" = Ninja ] || why="generator is '$gen', not Ninja"
    if [ -n "$why" ]; then
        echo "==> wiping {{ dir }}: $why"
        rm -rf "{{ dir }}"
    fi

# Configure build/<config> if it does not exist yet, as CI does (.github/workflows/ci.yml): Release with its assert()s
# (-O3 without -DNDEBUG), warnings as errors. A tree configured with other values (the Debug trees of before, -O0) gets
# them in place, once.
configure config=default_config: (guard (build_root / config) (root / "test"))
    #!/usr/bin/env bash
    set -euo pipefail
    dir="{{ build_root }}/{{ config }}"
    opts=(-DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE=-O3 -DCMAKE_COMPILE_WARNING_AS_ERROR=ON)
    # the test net_packetdrill, once `just net-packetdrill` has built its program
    packetdrill="{{ build_root }}/packetdrill/gtests/net/packetdrill/packetdrill"
    [ ! -x "$packetdrill" ] || opts+=(-DKVASIR_NET_PACKETDRILL="$packetdrill")
    if [ -f "$dir/build.ninja" ]; then
        stale=()
        for opt in "${opts[@]}"; do
            kv=${opt#-D}
            [ "$(sed -n "s/^${kv%%=*}:[A-Z]*=//p" "$dir/CMakeCache.txt")" = "${kv#*=}" ] || stale+=("$opt")
        done
        [ ${#stale[@]} -eq 0 ] || cmake -S "{{ root }}/test" -B "$dir" "${stale[@]}" > /dev/null
        exit 0
    fi
    sdk=""
    [ -f "{{ kvasir_root }}/cmake/kvasir_sdk_targets.cmake" ] && sdk="-DKVASIR_ROOT={{ kvasir_root }}"
    read -r cc cxx < <(just --justfile "{{ self }}" flags "{{ config }}")
    launcher=""
    command -v ccache >/dev/null && launcher="-DCMAKE_CXX_COMPILER_LAUNCHER=ccache"
    env CC="$cc" CXX="$cxx" cmake -S "{{ root }}/test" -B "$dir" -G Ninja \
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON "${opts[@]}" $sdk $launcher

# Wipe build/<config> and configure it again
reconfigure config=default_config: (clean config) (configure config)

# Build the test binaries of a configuration (incremental)
build config=default_config: (configure config)
    cmake --build "{{ build_root }}/{{ config }}" -j{{ jobs }}

# A must-not-compile case is built by its test itself, so a filter builds only the matching test executables.
# Build and run the tests; FILTER is a ctest -R regex (then only the matching tests are built)
test config=default_config filter="": (configure config)
    #!/usr/bin/env bash
    set -euo pipefail
    dir="{{ build_root }}/{{ config }}"
    if [ -z "{{ filter }}" ]; then
        cmake --build "$dir" -j{{ jobs }}
        exec ctest --test-dir "$dir" --output-on-failure -j{{ jobs }}
    fi
    # a test whose command is its own executable is a target of that name (kvasir_devices_test)
    mapfile -t targets < <(ctest --test-dir "$dir" -N -R '{{ filter }}' --show-only=json-v1 | python3 -c '
    import json, os, sys
    for t in json.load(sys.stdin)["tests"]:
        if t.get("command") and os.path.basename(t["command"][0]) == t["name"]:
            print(t["name"])')
    if [ ${#targets[@]} -ne 0 ]; then
        cmake --build "$dir" -j{{ jobs }} --target "${targets[@]}"
    fi
    ctest --test-dir "$dir" --output-on-failure -j{{ jobs }} -R '{{ filter }}' --no-tests=error

# --- the network stack (src/kvasir/Net, test/net, test/net_fuzz, docs/Net) --------------------------------------------

# The network stack's host checks: unit tests, the fuzz replays (clang), the docs and counters checks - ctest label net
net config=default_config: (configure config)
    #!/usr/bin/env bash
    set -euo pipefail
    dir="{{ build_root }}/{{ config }}"
    # build.ninja first: a test added since the tree was configured is in ctest's list only once CMake has re-run
    # (else it is listed by nobody, built by nobody, and "Not Run")
    ninja -C "$dir" build.ninja > /dev/null
    mapfile -t targets < <(ctest --test-dir "$dir" -N -L net --show-only=json-v1 | python3 -c '
    import json, os, sys
    known = {line.split(":")[0] for line in open(sys.argv[1])}
    for t in json.load(sys.stdin)["tests"]:
        c = t.get("command") or []
        # a python check runs a script, a compile-fail case a build of its own (kvasir_devices_compile_fail): no target
        # but the files of this build it is given (net_packetdrill: the stack as a shared object).
        # The rest are their own executables, named as the test (a fuzz replay net_fuzz_X: fuzz_X) - by the name,
        # because ctest gives an executable not built yet no command. A second test of one executable (net_flow_judge_finds)
        # is named after it plus a suffix: the longest known target the name starts with.
        if c and os.path.basename(c[0]).startswith(("python", "cmake")):
            for file in (os.path.relpath(a, sys.argv[2]) for a in c[1:] if a.startswith("/")):
                if file in known:
                    print(file)
            continue
        n = t["name"]
        n = n[len("net_"):] if n.startswith("net_fuzz_") else n
        parts = n.split("_")
        n = next(("_".join(parts[:k]) for k in range(len(parts), 0, -1) if "_".join(parts[:k]) in known), n)
        # else the same with test_ for net_ (net_sim_addresses_drop_each: test_sim_addresses)
        if n not in known and parts[0] == "net":
            parts[0] = "test"
            n = next(("_".join(parts[:k]) for k in range(len(parts), 1, -1) if "_".join(parts[:k]) in known), n)
        print(n)' <(ninja -C "$dir" -t targets all) "$dir" | sort -u)
    cmake --build "$dir" -j{{ jobs }} --target "${targets[@]}"
    ctest --test-dir "$dir" --output-on-failure -j{{ jobs }} -L net --no-tests=error

# packetdrill from its source, into build/packetdrill (tools/net_packetdrill.sh; seconds): every tree configured or
# built after it has the test net_packetdrill, the scripts of test/net_live/packetdrill (docs/Net/HostNode.md)
net-packetdrill:
    "{{ root }}/tools/net_packetdrill.sh"

# Mutation runs: every fault in test/net/mutants/*.py put into the code in turn, its test built and run, the file put
# back - a mutant that survives is a gap in that test. Changes the source tree while it runs (nothing else may build
# from it meanwhile); `just net-mutate --only Tcp.hpp`, `--list`. An hour for all of them: by hand, after a change to
# code a spec covers (docs/Net/Testing.md)
net-mutate *args: (configure default_config)
    python3 -B "{{ root }}/tools/net_mutate.py" --build "{{ build_root }}/{{ default_config }}" --jobs {{ jobs }} {{ args }}

# Everything that is too slow or too fond of the real clock for the test suite, one step after the other: the
# suite, the simulation over 500 seeds, the live checks, the whole kernel matrix with its reference, every fuzz
# target, every mutant. Hours; `build/long_run/status.txt` has a line a step. `just net-long --only sim`,
# `--lock FILE` where something else builds from this tree while the mutants run (tools/net_long_run.py)
net-long *args:
    python3 -B "{{ root }}/tools/net_long_run.py" {{ args }}

# The simulation over more seeds than ctest runs: two nodes, a bad wire, a transfer - every kind of wire, both
# families, and ends that do not offer the same TCP options; `seeds` seeds a cell from `first` on. A failing seed prints the line that runs it again as a capture
# (docs/Net/Simulation.md)
net-sim seeds="30" first="1" config=default_config: (configure config)
    #!/usr/bin/env bash
    set -uo pipefail
    dir="{{ build_root }}/{{ config }}"
    ninja -C "$dir" build.ninja > /dev/null
    tests=(test_sim_tcp test_sim_options test_sim_options_board test_sim_options_roomy test_sim_options_recovery)
    if ! build=$(cmake --build "$dir" -j{{ jobs }} --target "${tests[@]}" 2>&1); then
        echo "$build"
        exit 1
    fi
    status=0
    for test in "${tests[@]}"; do
        "$dir/net/$test" --seeds {{ first }} {{ seeds }} || status=1
    done
    exit $status

# The kernel as peer across its own settings (no SACK, no timestamps, no window scaling, ECN, reno, a small MTU)
# and across bad wires (host_node --impair-in/--impair-out: loss, reordering, duplicates, damage, delay, a slow
# queue): a megabyte echoed over each family in every cell, the node's verdict and counters. The real clock, minutes;
# a bench check. `just net-matrix --full` for every setting on every wire, `--reference` for the same cells with the
# kernel on both ends beside them, `--through-bridge` with the bad wire as a process of its own between the kernel's
# device and the node (net_bridge: what a board is tested through) (docs/Net/HostNode.md)
net-matrix *args: (configure default_config)
    #!/usr/bin/env bash
    set -uo pipefail
    dir="{{ build_root }}/{{ default_config }}"
    ninja -C "$dir" build.ninja > /dev/null
    if ! build=$(cmake --build "$dir" -j{{ jobs }} --target host_node_static net_bridge 2>&1); then
        echo "$build"
        exit 1
    fi
    python3 -B "{{ root }}/test/net_live/live_matrix.py" --node "$dir/net_live/host_node_static" {{ args }}

# The same matrix against the node at a board's size (host_node_static_small: 16 KiB windows, eight out-of-order
# blocks, a 32-block arena), where what a board runs out of runs out too (docs/Net/HostNode.md)
net-matrix-small *args: (configure default_config)
    #!/usr/bin/env bash
    set -uo pipefail
    dir="{{ build_root }}/{{ default_config }}"
    ninja -C "$dir" build.ninja > /dev/null
    if ! build=$(cmake --build "$dir" -j{{ jobs }} --target host_node_static_small net_bridge 2>&1); then
        echo "$build"
        exit 1
    fi
    python3 -B "{{ root }}/test/net_live/live_matrix.py" --node "$dir/net_live/host_node_static_small" {{ args }}

# The stack as a Linux process against the kernel's own stack: host_node (fixed address, then DHCP + router
# advertisements from dnsmasq) in a private network namespace, live_smoke.py against it. No privilege, nothing on the
# host changes; the real clock, so a bench check and no ctest test (docs/Net/HostNode.md)
net-live config=default_config: (configure config)
    #!/usr/bin/env bash
    set -uo pipefail
    dir="{{ build_root }}/{{ config }}"
    ninja -C "$dir" build.ninja > /dev/null
    if ! build=$(cmake --build "$dir" -j{{ jobs }} --target host_node host_node_static 2>&1); then
        echo "$build"
        exit 1
    fi
    live="{{ root }}/test/net_live"
    status=0
    # --socks5: the node's SOCKS front on the namespace's own loopback; the DHCP run has dnsmasq, which knows a name
    for run in "host_node_static" "host_node --dhcp"; do
        set -- $run
        served=""
        held=""
        # the run without dnsmasq takes the 45 s case: a neighbour nothing confirms is probed, and not lost
        [ -z "${2:-}" ] && served="--reachability"
        # the DHCP run has a name server and a DHCPv6 server too, and this end holds all but one of the addresses
        # that one has to give
        [ -n "${2:-}" ] && served="--name kernel.test --dhcp6 {dhcp6_free}" && held="--held6"
        out=$(python3 -B "$live/net_ns.py" --node "$dir/net_live/$1" ${2:-} $held --node-arg=--socks5 --node-arg=1080 -- \
            python3 -B "$live/live_smoke.py" --ip4 {ip4} --ip6 {ip6} --iface {iface} --socks 1080 $served 2>&1)
        code=$?
        # silence is the pass: the summary line alone, the whole output on a failure
        if [ $code -eq 0 ]; then
            echo "$run: $(echo "$out" | grep -E '^[0-9]+ cases')"
        else
            echo "$out"
            echo "$run: FAILED (exit $code)"
            status=1
        fi
    done
    # Once more, small and captured, and Wireshark judges what the node sent (tools/net_pcap_judge.py): its
    # dissectors are an implementation that shares nothing with the stack. No iperf: a capture of that is gigabytes.
    capture="$dir/net_live/judged.pcap"
    out=$(python3 -B "$live/net_ns.py" --node "$dir/net_live/host_node" --dhcp --pcap "$capture" -- \
        python3 -B "$live/live_smoke.py" --ip4 {ip4} --ip6 {ip6} --iface {iface} --megabytes 2 --no-iperf 2>&1) \
        && judged=$(python3 -B "{{ root }}/tools/net_pcap_judge.py" "$capture" --node-mac 02:00:00:00:00:02 2>&1)
    code=$?
    if [ $code -eq 0 ]; then
        echo "captured: $(echo "$out" | grep -E '^[0-9]+ cases'); $(echo "$judged" | tail -1)"
        rm -f "$capture"
    else
        # what was said and what was on the wire are the evidence: kept, where the next run does not write over them
        kept="$dir/net_live/judged_failed_$(date +%Y%m%d_%H%M%S)"
        mv "$capture" "$kept.pcap" 2> /dev/null
        { echo "$out"; echo "${judged:-}"; } > "$kept.txt"
        echo "$out"
        echo "${judged:-}"
        echo "captured: FAILED (exit $code); kept: $kept.pcap and .txt"
        status=1
    fi
    exit $status

# This machine's own traffic through a stack that only listens: SECONDS of what INTERFACE receives, piped from dumpcap
# into net_replay with the interface's addresses. Every frame must have one outcome, and everything the stack would
# have answered must be a frame a host may send. Nothing is sent, nothing is stored, and no privilege is needed where
# dumpcap may capture (docs/Net/HostNode.md)
net-mirror interface seconds="60" config=default_config: (configure config)
    #!/usr/bin/env bash
    set -uo pipefail
    dir="{{ build_root }}/{{ config }}"
    ninja -C "$dir" build.ninja > /dev/null
    if ! build=$(cmake --build "$dir" -j{{ jobs }} --target net_replay 2>&1); then
        echo "$build"
        exit 1
    fi
    mac=$(cat "/sys/class/net/{{ interface }}/address") || exit 2
    ip4=$(ip -4 -br addr show "{{ interface }}" | awk '{print $3}' | cut -d/ -f1)
    [ -n "$ip4" ] || { echo "net-mirror: {{ interface }} has no IPv4 address"; exit 2; }
    # -p: not promiscuous - what this machine really receives. -P: classic pcap, which net_replay reads.
    dumpcap -i "{{ interface }}" -p -P -w - -a "duration:{{ seconds }}" -q 2> /dev/null \
        | "$dir/net_live/net_replay" --mac "$mac" --ip4 "$ip4" -

# What a frame costs the stack, counted in instructions (test/net/net_bench.cpp): a UDP datagram echoed, a TCP
# stream received, one sent - from the optimised tree without sanitizers (gcc), on this machine's instruction set;
# the stack as it is by default, and with each of its two optional per-frame mechanisms. A counted number: it
# repeats to an instruction or two, so two builds compare without a sweep (docs/Net/Testing.md)
net-bench frames="20000": (configure "gcc")
    #!/usr/bin/env bash
    set -uo pipefail
    dir="{{ build_root }}/gcc"
    ninja -C "$dir" build.ninja > /dev/null
    if ! build=$(cmake --build "$dir" -j{{ jobs }} \
        --target net_bench_plain net_bench_loss_probe net_bench_no_reachability 2>&1); then
        echo "$build"
        exit 1
    fi
    status=0
    echo "the stack as it is by default"
    "$dir/net/net_bench_plain" --frames {{ frames }} | tail -n +2 || status=1
    echo "with RFC 8985's loss recovery (features.lossProbe)"
    "$dir/net/net_bench_loss_probe" --frames {{ frames }} | tail -n +2 || status=1
    echo "without neighbour unreachability detection (neighborReachability off)"
    "$dir/net/net_bench_no_reachability" --frames {{ frames }} | tail -n +2 || status=1
    exit $status

# Region coverage of the stack (without drivers/) from its unit tests, in build/coverage; the floor only goes up
net-coverage threshold="92" driver_threshold="69":
    "{{ root }}/tools/net_coverage.sh" --threshold {{ threshold }} --driver-threshold {{ driver_threshold }} --jobs {{ jobs }}

# Fuzz for SECONDS per target (every target, or TARGET) into test/net_fuzz/corpus/; crashes into test/net_fuzz/crashes/;
# a line a target at the end: executions, corpus, what it found (tools/net_fuzz.sh - the nightly CI job runs the same).
# The targets: test/net_fuzz/fuzz_*.cpp, and the SHAPEs of CMakeLists - fuzz_tcp at a device's sizing, plain, with
# D-SACK and with F-RTO (fuzz_tcp_board, fuzz_tcp_dsack, fuzz_tcp_frto), and beside other connections that receive, on
# a shared receive ring of two or four frames and on a contended arena (fuzz_tcp_ring, fuzz_tcp_ring_of_four,
# fuzz_tcp_arena; fuzz_tcp_service: their port of the service class), and behind a driver's staging ring
# (fuzz_tcp_staging, fuzz_tcp_queue)
net-fuzz seconds="60" target="": (configure "clang")
    "{{ root }}/tools/net_fuzz.sh" --seconds {{ seconds }} --build "{{ build_root }}/clang" --jobs {{ jobs }} {{ if target != "" { "--target " + target } else { "" } }}

# List the tests of a configuration
list config=default_config: (configure config)
    ctest --test-dir "{{ build_root }}/{{ config }}" -N

# Run the tests in every configuration (continues after failures)
test-all filter="":
    #!/usr/bin/env bash
    set -uo pipefail
    failed=()
    for c in {{ configs }}; do
        echo "==> test $c"
        just --justfile "{{ self }}" test "$c" "{{ filter }}" || failed+=("$c")
    done
    if [ ${#failed[@]} -ne 0 ]; then
        echo "FAILED: ${failed[*]}" >&2
        exit 1
    fi
    echo "all configurations passed"

# Build every configuration
build-all:
    #!/usr/bin/env bash
    set -euo pipefail
    for c in {{ configs }}; do
        echo "==> build $c"
        just --justfile "{{ self }}" build "$c"
    done

# The build-and-test job runs through act (gcc and clang, warnings as errors, against the SDK it fetches from GitHub),
# the layer job's check against the sibling Kvasir_SDK's table.
# What .github/workflows/ci.yml runs: build-and-test, then the layer check
ci: sdk-tools
    #!/usr/bin/env bash
    set -euo pipefail
    cd "{{ root }}"
    docker image inspect archlinux:latest >/dev/null 2>&1 || docker pull archlinux:latest
    act push -j build-and-test --reuse --pull=false
    python3 -B "{{ sdk_tools }}/tools/layer_check.py" --repo "kvasir_devices={{ root }}"

# Format every header and test source in place (.clang-format at the repo root)
format:
    clang-format -i $(find src test -name '*.hpp' -o -name '*.cpp')

# Fail if anything is not formatted, without changing it
format-check:
    clang-format --dry-run -Werror $(find src test -name '*.hpp' -o -name '*.cpp')

# Remove build/<config>
clean config=default_config:
    rm -rf "{{ build_root }}/{{ config }}"

# Remove every build directory and the cloned SDK tools (.kvasir_sdk/)
clean-all:
    rm -rf "{{ build_root }}" "{{ root }}/.kvasir_sdk"

# Clone the SDK's tools into .kvasir_sdk/ when there is no Kvasir_SDK to take them from
[private]
sdk-tools:
    @[ -f "{{ sdk_tools }}/tools/tidy.py" ] || git clone --quiet --depth 1 https://github.com/kvasir-io/Kvasir_SDK.git "{{ sdk_tools }}"

# --- clang-tidy ----------------------------------------------------------------

# Kvasir_SDK/tools/tidy.py with the SDK's .clang-tidy over build/clang: findings in this repository fail, the
# other libraries' count as foreign. `just tidy --changed`, `just tidy --fix`, `--audit <check>`, `--only '<glob>'`.
# clang-tidy over the clang host tree (exit 0 clean, 1 findings)
[positional-arguments]
tidy *args: sdk-tools (configure "clang")
    python3 -B "{{ sdk_tools }}/tools/tidy.py" --tree "{{ build_root }}/clang" --repo "{{ root }}" "$@"

# The configured clang tree `tidy` reads, if there is one (the workspace's `just tidy` collects them)
tidy-trees:
    @[ ! -f "{{ build_root }}/clang/compile_commands.json" ] || echo "{{ build_root }}/clang"
