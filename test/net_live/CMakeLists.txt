# The network stack as a Linux process (src/kvasir/Net/drivers/Linux): the example program host_node, built here so that
# it cannot rot, and the scripts that give it a network and test it against the kernel's own stack (net_ns.py,
# live_smoke.py - run by hand, `just net-live`; they need the real clock and a network namespace, so they are no ctest
# tests: docs/Net/HostNode.md).
#
# host_node takes its address from a DHCP server; host_node_static is the same program with a fixed one (192.0.2.2/24).
# Both carry the suite's checks (kvasir_devices_warnings: the firmware's language settings, ASan + UBSan on clang) and
# the standard library's bounds checks, as the unit tests do: a run against a real peer is then a sanitizer run too.
function(net_live_program name source)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE kvasir::net)
    # WireCheck.hpp, the test suite's judge of every frame sent: the node runs it on its own frames.
    target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../net)
    target_compile_options(${name} PRIVATE -D_GLIBCXX_ASSERTIONS -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_DEBUG
                                           ${ARGN})
    kvasir_devices_warnings(${name})
endfunction()

net_live_program(host_node host_node.cpp)
net_live_program(host_node_static host_node.cpp -DHOST_NODE_STATIC=1)
# The static node with RFC 8985's loss recovery switched on (features.lossProbe, off by default): what the kernel matrix
# is run with to see what the switch is worth against an independent peer.
net_live_program(host_node_static_probe host_node.cpp -DHOST_NODE_STATIC=1 -DHOST_NODE_LOSS_PROBE=1)
# The static node at a board's size (HOST_NODE_SMALL: the T1S/radio board's windows, out-of-order blocks, arena and
# packet pool, and its loss probe): the kernel matrix against what runs out on a board - live_matrix.py --node
# host_node_static_small.
net_live_program(host_node_static_small host_node.cpp -DHOST_NODE_STATIC=1 -DHOST_NODE_SMALL=1)
# The static node as a wired board's device: the stack sized as the board's and, in front of its link, the bus and ring
# of the chip (test/net/SimChips.hpp, DeviceTime.hpp) - the simulation's device against the kernel and the board's load
# scripts, the sender being Linux.
net_live_program(host_node_w5500 host_node.cpp -DHOST_NODE_STATIC=1 -DHOST_NODE_CHIP_W5500=1)
net_live_program(host_node_ch390 host_node.cpp -DHOST_NODE_STATIC=1 -DHOST_NODE_CHIP_CH390=1)
# A 10BASE-T1S device: its bus, its receive buffer of two frames, and a half-duplex segment shared with the kernel.
net_live_program(host_node_tc6 host_node.cpp -DHOST_NODE_STATIC=1 -DHOST_NODE_CHIP_TC6=1)
# net_replay: a capture - a file, or a live one piped in from dumpcap - through a stack that only listens, every frame
# judged (one outcome, WireCheck on what it would have sent, nothing held at the end).
net_live_program(net_replay net_replay.cpp)
# net_flow_judge: a capture's TCP conversations judged by FlowCheck (test/net/FlowCheck.hpp) - windows and
# acknowledgements of each end that sent TCP, or of the ends --mac names.
net_live_program(net_flow_judge net_flow_judge.cpp)
# net_bridge: the simulation's bad wire between two devices of this machine - what host_node --impair-in/--impair-out
# is, without the node, so that the station at either end can be a board (its pieces: test/net/test_wire_bridge.cpp).
net_live_program(net_bridge net_bridge.cpp)

# kvasir_packetdrill: the stack as the shared object packetdrill (github.com/google/packetdrill) loads with
# --so_filename, so that packetdrill scripts run against it (packetdrill_stack.cpp; the scripts, written for this
# repository from the RFCs, and their runner: packetdrill/). The suite's warnings, without the sanitizers: packetdrill
# opens the object with RTLD_DEEPBIND, which their runtime refuses. kvasir_packetdrill_small is the same with receive
# queues out of a small shared arena and the switches that are off by default, for what the first one's full-size rings
# never come to (the scripts with a line "stack: small").
foreach(object kvasir_packetdrill kvasir_packetdrill_small)
    add_library(${object} MODULE packetdrill_stack.cpp)
    target_link_libraries(${object} PRIVATE kvasir::net)
    target_include_directories(${object} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../net)
    target_compile_options(${object} PRIVATE -D_GLIBCXX_ASSERTIONS
                                             -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_DEBUG)
    kvasir_host_test_flags(${object} CLANG_OPTIONS -fno-sanitize=all)
    target_link_options(${object} PRIVATE $<$<CXX_COMPILER_ID:Clang>:-fno-sanitize=all>)
endforeach()
target_compile_definitions(kvasir_packetdrill_small PRIVATE PACKETDRILL_SMALL=1)
# packetdrill is in no distribution (tools/net_packetdrill.sh builds it): the test net_packetdrill exists when its
# binary is given, -DKVASIR_NET_PACKETDRILL=<path> (empty, the default: no test).
set(KVASIR_NET_PACKETDRILL
    ""
    CACHE FILEPATH "packetdrill binary to run test/net_live/packetdrill/*.pkt with (empty: none)")

# The replay as a test: what the Linux kernel sent to a node, through a listening stack with the capture's own clock -
# no network and no real time, so it runs with the unit tests.
add_test(NAME net_replay COMMAND net_replay --mac 02:00:00:00:00:02 --ip4 192.0.2.146
                                 ${CMAKE_CURRENT_SOURCE_DIR}/captures/kernel_mix.pcap)
set_tests_properties(
    net_replay
    PROPERTIES
        LABELS net PASS_REGULAR_EXPRESSION
        "52 handed to the stack.*every frame has one outcome; WireCheck accepts everything the stack would have sent"
        ENVIRONMENT "UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1")

# The judge as a test: Linux's conversations with a node, and two simulated ones over a wire that spoils frames.
add_test(NAME net_flow_judge COMMAND net_flow_judge ${CMAKE_CURRENT_SOURCE_DIR}/captures/kernel_mix.pcap)
add_test(NAME net_flow_judge_simulation COMMAND net_flow_judge ${CMAKE_CURRENT_SOURCE_DIR}/captures/sim_corrupt4.pcap)
add_test(NAME net_flow_judge_simulation6 COMMAND net_flow_judge ${CMAKE_CURRENT_SOURCE_DIR}/captures/sim_corrupt6.pcap)
set_tests_properties(net_flow_judge net_flow_judge_simulation net_flow_judge_simulation6 PROPERTIES LABELS net)
# And it finds: the client of the same conversation held to an acknowledgement within a millisecond - it delays them.
add_test(NAME net_flow_judge_finds COMMAND net_flow_judge --delayed-ack 1 --mac 02:00:00:00:00:0a
                                           ${CMAKE_CURRENT_SOURCE_DIR}/captures/sim_corrupt4.pcap)
set_tests_properties(net_flow_judge_finds PROPERTIES LABELS net WILL_FAIL TRUE)

# What can be said about the program without a network: it refuses a command line it does not understand, and says how
# it is called. Named as their executables: `just net` builds a test's target by the test's name.
foreach(
    program
    host_node
    host_node_static
    host_node_static_probe
    host_node_static_small
    host_node_w5500
    host_node_ch390
    host_node_tc6)
    add_test(NAME ${program} COMMAND ${program} --no-such-option value)
    set_tests_properties(${program} PROPERTIES LABELS net PASS_REGULAR_EXPRESSION "usage: host_node")
endforeach()
# The same of the bridge - and a wire it is asked for in words that are none is refused, not replaced by a clean one.
add_test(NAME net_bridge COMMAND net_bridge --a fd:0 --b fd:1 --a-to-b loss=1)
set_tests_properties(net_bridge PROPERTIES LABELS net PASS_REGULAR_EXPRESSION "usage: net_bridge")

# Two readings of the same captures, frame by frame: the stack's (net_replay --outcomes) and the independent dissector's
# (tools/net_capture_to_frames.py). What the kernel sent, and two transfers of the simulation over a wire that flips
# bits (test/net/test_sim_tcp.cpp, "corrupt 2 %"): damaged frames among them.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
    add_test(
        NAME net_replay_compare_kernel
        COMMAND
            Python3::Interpreter -B ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/net_replay_compare.py --replay
            $<TARGET_FILE:net_replay> --mac 02:00:00:00:00:02 --ip4 192.0.2.146
            ${CMAKE_CURRENT_SOURCE_DIR}/captures/kernel_mix.pcap)
    add_test(
        NAME net_replay_compare_simulation
        COMMAND
            Python3::Interpreter -B ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/net_replay_compare.py --replay
            $<TARGET_FILE:net_replay> --mac 02:00:00:00:00:0b --ip4 192.0.2.20
            ${CMAKE_CURRENT_SOURCE_DIR}/captures/sim_corrupt4.pcap
            ${CMAKE_CURRENT_SOURCE_DIR}/captures/sim_corrupt6.pcap)
    # The kernel matrix's verdict on a cell and the order of its cells (live_matrix.py, a bench check itself: `just
    # net-matrix`) against made-up results - its self-test cell above all, which must fail by the clean verdict alone.
    add_test(NAME live_matrix_self_test COMMAND Python3::Interpreter -B ${CMAKE_CURRENT_SOURCE_DIR}/live_matrix.py
                                                --self-test)
    # tools/net_host_link.sh as far as it goes without root: its look at this machine's connections before `up wire`
    # takes an interface's traffic away from its own stack, what reaches `metrics-flush` and `up avahi` - with made-up
    # ip, ss and id in front of the real ones (no root, no interface read; mutants: test/net/mutants/net_host_link.py).
    add_test(NAME net_host_link COMMAND Python3::Interpreter -B ${CMAKE_CURRENT_SOURCE_DIR}/net_host_link_test.py)
    # The capture judge (tools/net_pcap_judge.py) against captures it makes: frames of the node Wireshark refuses, and a
    # peer's zero-window probes the node leaves unanswered. Skipped where tshark is not installed (exit 2).
    add_test(NAME net_pcap_judge_self_test
             COMMAND Python3::Interpreter -B ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/net_pcap_judge.py --self-test)
    set_tests_properties(net_pcap_judge_self_test PROPERTIES SKIP_RETURN_CODE 2)
    # The packetdrill scripts (packetdrill/*.pkt) against the stack: no network, no privilege, the scripts' clock. Only
    # where a packetdrill binary is configured; a path that names none fails the test (run.py exit 2).
    if(KVASIR_NET_PACKETDRILL)
        add_test(
            NAME net_packetdrill
            COMMAND
                Python3::Interpreter -B ${CMAKE_CURRENT_SOURCE_DIR}/packetdrill/run.py --so
                $<TARGET_FILE:kvasir_packetdrill> --small-so $<TARGET_FILE:kvasir_packetdrill_small> --packetdrill
                ${KVASIR_NET_PACKETDRILL})
        set_tests_properties(net_packetdrill PROPERTIES LABELS net)
    endif()
    set_tests_properties(net_replay_compare_kernel net_replay_compare_simulation live_matrix_self_test net_host_link
                         net_pcap_judge_self_test PROPERTIES LABELS net)
endif()
