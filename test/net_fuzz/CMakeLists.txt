# libFuzzer targets for the network stack (src/kvasir/Net) and its link drivers. clang only: test/CMakeLists.txt adds
# this directory in a clang tree.
#
# The stack is header-only and hardware-independent above the driver, so it compiles and runs natively. That makes
# fuzzing far more effective than packet injection: every parser branch is reachable, the sanitizers see every
# out-of-bounds access, a crash is a saved reproducer, and a run costs microseconds instead of a round trip over a link.
#
# ctest runs each target once over its committed inputs - seeds/<target> (the corpora minimised with -merge=1,
# make_seeds.sh) and regressions/<target> (inputs that once crashed, kept for ever; regressions/README.md) - as
# net_fuzz_<target>, label `net`. Fuzzing for a while: `just net-fuzz [seconds] [target]`.
set(net_fuzz_flags
    -g
    -O1
    -fsanitize=fuzzer,address,undefined
    -fno-omit-frame-pointer
    -fno-sanitize-recover=all
    -fno-exceptions
    -fno-rtti
    # The standard library's own bounds checks (libstdc++, libc++): a span cut past its end inside a larger buffer is
    # invisible to AddressSanitizer - see ../net/CMakeLists.txt.
    -D_GLIBCXX_ASSERTIONS
    -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_DEBUG)

# net_fuzz_target(<name> [DRIVER] [SHAPE <shape>]): <name>.cpp; DRIVER links kvasir::devices (the SDK) instead of
# kvasir::net. SHAPE builds the same source as the target <name>_<shape>, with NET_FUZZ_SHAPE_<SHAPE> defined (board:
# the stack at a device's sizing; dsack, frto: the same with D-SACK or F-RTO on; ring, ring_of_four, arena, service:
# several connections that share the link's receive ring, or an arena without one; staging, queue: behind a driver's
# staging ring - test/net/HostEnvironment.hpp) and inputs of its own.
function(net_fuzz_target source)
    cmake_parse_arguments(PARSE_ARGV 1 arg "DRIVER" "SHAPE" "")
    set(name ${source})
    if(arg_SHAPE)
        set(name ${source}_${arg_SHAPE})
    endif()
    add_executable(${name} ${source}.cpp)
    if(arg_SHAPE)
        string(TOUPPER ${arg_SHAPE} shape)
        target_compile_definitions(${name} PRIVATE NET_FUZZ_SHAPE_${shape})
    endif()
    target_include_directories(${name} BEFORE PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../net/shims)
    target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../net)
    if(arg_DRIVER)
        target_link_libraries(${name} PRIVATE kvasir::devices)
    else()
        target_link_libraries(${name} PRIVATE kvasir::net)
    endif()
    target_compile_options(${name} PRIVATE ${net_fuzz_flags})
    target_link_options(${name} PRIVATE ${net_fuzz_flags})

    set(inputs)
    foreach(dir seeds regressions)
        if(IS_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/${dir}/${name})
            list(APPEND inputs ${CMAKE_CURRENT_SOURCE_DIR}/${dir}/${name})
        endif()
    endforeach()
    if(NOT inputs)
        message(FATAL_ERROR "${name}: no seeds/${name} - run make_seeds.sh")
    endif()
    add_test(NAME net_${name} COMMAND ${name} ${inputs} -runs=0 -timeout=10 -rss_limit_mb=2048)
    set_tests_properties(net_${name} PROPERTIES LABELS net)
endfunction()

net_fuzz_target(fuzz_frame) # whole stack, via NetStack::on_frame
net_fuzz_target(fuzz_tlv) # TLV codec + writer/reader round-trip
net_fuzz_target(fuzz_dhcp) # DHCP message and option parsers
net_fuzz_target(fuzz_dns) # DNS names and compression pointers
net_fuzz_target(fuzz_ipv6) # IPv6 extension-header chains and fragments
net_fuzz_target(fuzz_icmp) # ICMP, ICMPv6 and Neighbor Discovery - the paths that answer
net_fuzz_target(fuzz_tcp) # the TCP state machine, driven as a scripted peer
net_fuzz_target(fuzz_tcp SHAPE board) # the same at a device's sizing: arena, kept segments, loss probe
net_fuzz_target(fuzz_tcp SHAPE dsack) # the same with D-SACK (RFC 2883): a segment that came twice reported
net_fuzz_target(fuzz_tcp SHAPE frto) # the same with F-RTO (RFC 5682): a timeout judged by the ACKs after it
net_fuzz_target(fuzz_tcp SHAPE ring) # the same beside other peers, on a link whose receive ring holds two frames
net_fuzz_target(fuzz_tcp SHAPE ring_of_four) # ... of four frames: one stays free, acknowledgements wait for answers
net_fuzz_target(fuzz_tcp SHAPE arena) # ... and on a contended arena, the link without a ring
net_fuzz_target(fuzz_tcp SHAPE service) # ... and there with the other peers' port of the service class
net_fuzz_target(fuzz_tcp SHAPE staging) # the same behind a driver's staging ring that keeps a reserve
net_fuzz_target(fuzz_tcp SHAPE queue) # ... and behind one that keeps none
net_fuzz_target(fuzz_services) # SNTP, PTP, mDNS, HTTP text, DHCPv6 client, a bound UDP socket
net_fuzz_target(fuzz_line_server) # the admin port (LineCommandServer over TCP) and LineReader
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    net_fuzz_target(fuzz_sim) # two nodes and a wire whose every decision is the fuzzer's (test/net/SimNet.hpp)
endif()
net_fuzz_target(fuzz_tc6 DRIVER) # the LAN8650 driver's chunk parser: the fuzzer's bytes are the SPI bus
net_fuzz_target(fuzz_ch390 DRIVER) # the CH390 driver's receive path over its chip model
net_fuzz_target(fuzz_address_text) # the address text parsers and formatters, and their round trip
net_fuzz_target(fuzz_iperf) # the iperf2 UDP server: sequence numbers, timestamps, the report
net_fuzz_target(fuzz_captive_dns) # the captive portal's DNS responder, its reply checked against RFC 1035
net_fuzz_target(fuzz_cyw43_control DRIVER) # the CYW43 SDPCM frame, ioctl replies, events, escan results off a scripted
                                           # bus
net_fuzz_target(fuzz_cyw43_join DRIVER) # the CYW43 driver's join against the chip model, the events in any order
kvasir_cyw43_firmware() # the chip's images, which the model's power-up downloads (cmake/cyw43_firmware.cmake)
target_link_libraries(fuzz_cyw43_join PRIVATE kvasir::cyw43_firmware)
net_fuzz_target(fuzz_w5500_rx DRIVER) # the W5500 driver's RX ring parse: ring bytes and pointers from the fuzzer
