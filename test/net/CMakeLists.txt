# The network stack's unit tests (src/kvasir/Net): deterministic tests of the algorithms whose correctness is about
# timing and sequence arithmetic - things a device test can only observe indirectly - and of the four link drivers
# against register-level host models of their chips (Tc6Harness, W5500Harness, Ch390Harness, Cyw43Harness). Named
# test_<topic> in ctest, label `net`.
#
# They drive the real stack with a manually advanced clock (HostEnvironment.hpp, shared with the fuzz targets in
# ../net_fuzz). uc_log is the shim in shims/ (it comes before every other include directory): a test counts what the
# stack does, not what it logs - but a warning or error line no test expected fails it (net_test() defines
# KVASIR_NET_TEST_LOG_VERDICT; the fuzz targets, net_bench and a firmware's host build are not judged). The core tests
# link kvasir::net only - the C++ standard library -, the driver tests kvasir::devices.
#
# The language and the checks are the firmware's (kvasir_devices_warnings: C++26, -fno-exceptions, -fno-rtti, the SDK's
# warning set, ASan + UBSan on clang), plus the standard library's own bounds checks: AddressSanitizer does not see a
# `span::first(n)` or an `operator[]` that runs past the span and stays inside the storage behind it - a window into a
# pool slot, a prefix of a scratch buffer - and that is what most spans in this stack are.
set(net_library_checks -D_GLIBCXX_ASSERTIONS -D_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_DEBUG)

# net_test(<name> [DRIVER] [SOURCE <file>])
function(net_test name)
    cmake_parse_arguments(PARSE_ARGV 1 arg "DRIVER" "SOURCE" "")
    if(NOT arg_SOURCE)
        set(arg_SOURCE ${name}.cpp)
    endif()
    add_executable(${name} ${arg_SOURCE})
    target_include_directories(${name} BEFORE PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/shims)
    target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(arg_DRIVER)
        target_link_libraries(${name} PRIVATE kvasir::devices)
    else()
        target_link_libraries(${name} PRIVATE kvasir::net)
    endif()
    target_compile_options(${name} PRIVATE ${net_library_checks})
    # A warning or error log line no test expected fails the test (shims/uc_log/uc_log.hpp).
    target_compile_definitions(${name} PRIVATE KVASIR_NET_TEST_LOG_VERDICT=1)
    kvasir_devices_warnings(${name})
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES LABELS net ENVIRONMENT "UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1")
endfunction()

foreach(
    test
    test_arena
    test_arena_starvation
    test_captive_dns
    test_checksum
    test_codecs
    test_connection_pool
    test_constexpr
    test_attachment_change
    test_dhcp_client
    test_dhcp_server
    test_dhcpv6_client
    test_dhcpv6_server
    test_dns_resolver
    test_dns_sntp
    net_bench
    test_fault_points
    test_fd_link
    test_flow_check
    test_fragment_reassembly
    test_frame_sized_reassembly
    test_handles
    test_host_services
    test_http_text
    test_icmp_echo
    test_icmp_hard_error
    test_icmp_path_mtu
    test_icmpv6
    test_impairment
    test_ip_options
    test_frame_repair
    test_ip_refusals
    test_iperf
    test_isn_ephemeral
    test_lease_pool
    test_line_server
    test_link_contract_fd
    test_link_cycle
    test_memory_frames
    test_lease_full_ring
    test_link_silence
    test_log_gate
    test_mdns
    test_mdns_querier
    test_multicast_leave
    test_neighbor_cache
    test_neighbor_check
    test_neighbor_full_ring
    test_neighbor_reachability
    test_neighbor_responder
    test_option_check
    test_net_security
    test_node
    test_packet_pool
    test_port_classes
    test_ptp
    test_rate_limit
    test_reaction_check
    test_refused_probes
    test_rto_audit
    test_router_advertiser
    test_service_group
    test_slaac_ra
    test_sim_addresses
    test_sim_arena_close
    test_sim_both_directions
    test_sim_full_ring
    test_sim_downloads
    test_sim_options
    test_sim_options_board
    test_sim_options_recovery
    test_sim_options_roomy
    test_sim_ring_chips
    test_sim_ring_radio
    test_sim_ring_segment
    test_sim_shared_ring
    test_sim_standstill
    test_sim_tcp
    test_sntp
    test_tcp_abort_purge
    test_tcp_ack_staging
    test_tcp_active_open
    test_tcp_address_lost
    test_tcp_client
    test_tcp_discards
    test_tcp_fin_ahead
    test_tcp_first_request
    test_tcp_gap_ack
    test_tcp_handshake_rtt
    test_tcp_loss_grid
    test_tcp_loss_probe
    test_tcp_mss_probe
    test_tcp_no_renege
    test_tcp_link_mtu
    test_tcp_options
    test_tcp_out_of_order
    test_tcp_parked_lifetime
    test_tcp_receiver_holds
    test_tcp_released_unread
    test_tcp_recovery
    test_tcp_requirements
    test_tcp_reserving
    test_tcp_reset_at_sack_edge
    test_tcp_ring_offer
    test_tcp_ring_peers
    test_tcp_side_channel
    test_tcp_transfer
    test_tcp_turns
    test_tcp_window_recovery
    test_tcp_window_sizing
    test_text_and_null_variants
    test_udp_client
    test_udp_answer
    test_udp_pool
    test_udp_port
    test_window_ring
    test_wire_bridge
    test_wire_check
    test_wscale)
    net_test(${test})
endforeach()

# The link drivers, against their chip models. The CYW43 driver needs the chip's firmware images
# (cmake/cyw43_firmware.cmake). test_link_contract_<driver>: one behaviour contract (LinkContract.hpp) run against each
# driver on its model - test_link_contract_fd, over a socket pair, is with the core tests above.
kvasir_cyw43_firmware()
foreach(
    test
    test_application_shapes
    test_ch390_raw
    test_cyw43_association
    test_cyw43_events
    test_cyw43_ll_control
    test_cyw43_queued_spi
    test_cyw43_restart
    test_cyw43_roam
    test_cyw43_scan
    test_cyw43_stored_networks
    test_cyw43_transmit_stall
    test_device_identity
    test_link_contract_ch390
    test_link_contract_cyw43
    test_link_contract_tc6
    test_link_contract_w5500
    test_tc6_datapath
    test_tc6_lan8650
    test_tc6_lan8650_model
    test_w5500_raw)
    net_test(${test} DRIVER)
endforeach()
# the radio's networks in the flash, on the SDK's NOR flash in RAM (its tests/support: not held to this warning set)
target_include_directories(test_cyw43_stored_networks SYSTEM PRIVATE ${KVASIR_ROOT}/tests)
# net_bench as it is measured (`just net-bench`, from the optimised tree): without the library's bounds checks, and once
# more with each of the stack's two switchable mechanisms that work on every frame flipped (the tail loss probe on,
# neighbour unreachability detection off). Built everywhere, so that they cannot rot; run by hand - a count is no
# verdict.
foreach(variant plain loss_probe no_reachability)
    add_executable(net_bench_${variant} net_bench.cpp)
    target_include_directories(net_bench_${variant} BEFORE PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/shims)
    target_include_directories(net_bench_${variant} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_compile_definitions(net_bench_${variant} PRIVATE NET_NO_DCHECK=1) # as a release image
    target_link_libraries(net_bench_${variant} PRIVATE kvasir::net)
    kvasir_devices_warnings(net_bench_${variant})
endforeach()
target_compile_definitions(net_bench_loss_probe PRIVATE NET_BENCH_LOSS_PROBE=1)
target_compile_definitions(net_bench_no_reachability PRIVATE NET_BENCH_NO_REACHABILITY=1)

foreach(
    test
    test_cyw43_association
    test_cyw43_events
    test_cyw43_ll_control
    test_cyw43_queued_spi
    test_cyw43_restart
    test_cyw43_roam
    test_cyw43_scan
    test_cyw43_transmit_stall
    test_link_contract_cyw43)
    target_link_libraries(${test} PRIVATE kvasir::cyw43_firmware)
endforeach()

# test_cyw43_gspi_wire: the CYW43's PIO bus (Cyw43PioSpi.hpp) and its programs, cycle by cycle on chip_rp_common's
# simulated PIO block (its tests/PioSim.hpp) against the chip's pins (Cyw43GspiWire.hpp). pio_shims/ stands in for the
# chip package: its assembler is the real one, its state machine drives the simulation, over the register layer's host
# mock. chip_rp_common: KVASIR_CHIP_RP_COMMON_ROOT, else the checkout next to the SDK, else fetched.
if(NOT KVASIR_CHIP_RP_COMMON_ROOT AND EXISTS "${KVASIR_ROOT}/../chip_rp_common/tests/PioSim.hpp")
    get_filename_component(KVASIR_CHIP_RP_COMMON_ROOT "${KVASIR_ROOT}/../chip_rp_common" ABSOLUTE)
elseif(NOT KVASIR_CHIP_RP_COMMON_ROOT)
    include(FetchContent)
    FetchContent_Declare(
        chip_rp_common
        GIT_REPOSITORY https://github.com/kvasir-io/chip_rp_common.git
        GIT_TAG master
        GIT_SHALLOW TRUE
        SOURCE_SUBDIR fetch-only)
    FetchContent_MakeAvailable(chip_rp_common)
    set(KVASIR_CHIP_RP_COMMON_ROOT "${chip_rp_common_SOURCE_DIR}")
endif()
net_test(test_cyw43_gspi_wire DRIVER)
target_include_directories(test_cyw43_gspi_wire PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/pio_shims)
target_include_directories(test_cyw43_gspi_wire SYSTEM PRIVATE ${KVASIR_CHIP_RP_COMMON_ROOT})
target_compile_definitions(test_cyw43_gspi_wire PRIVATE KVASIR_REGISTER_MOCK)

# The admin port is off unless the traits switch it on (Traits::adminServer): a server over the default traits must not
# compile, judged by its own assert.
kvasir_devices_compile_fail(
    net_admin
    SOURCE
    admin_off_fail.cpp
    DEFINE_PREFIX
    ADMIN_FAIL
    CASES
    "OFF|the admin port is off")
set_tests_properties(net_admin_off PROPERTIES LABELS net)

# Configurations validateTraits refuses, each judged by its check's own text.
kvasir_devices_compile_fail(
    net_traits
    SOURCE
    traits_fail.cpp
    DEFINE_PREFIX
    TRAITS_FAIL
    CASES
    "MAX_RETRIES|the retransmission count is eight bits"
    "RECEIVING_FOR|the upper and the lower bound of the time that room offered"
    "UDP_SOCKETS|At least two UDP sockets"
    "WINDOW_W5500|the W5500's receive ring holds"
    "WINDOW_CH390|the CH390's receive ring holds"
    "WINDOW_TC6|the LAN8650's receive buffer holds"
    "LINK_RX_FILLS|tcp.linkRxFills is zero"
    "RAM_BUDGET|total exceeds Traits::ramBudget"
    "DHCP_CONTROL_IN_CONFIG|dhcpServerControl belongs in the TRAITS struct")
set_tests_properties(
    net_traits_max_retries
    net_traits_receiving_for
    net_traits_udp_sockets
    net_traits_window_w5500
    net_traits_window_ch390
    net_traits_window_tc6
    net_traits_link_rx_fills
    net_traits_ram_budget
    net_traits_dhcp_control_in_config
    PROPERTIES LABELS net)

# Configs validateConfig and a driver refuse, each judged by its check's own text.
kvasir_devices_compile_fail(
    net_config
    SOURCE
    config_fail.cpp
    DEFINE_PREFIX
    CONFIG_FAIL
    CASES
    "MAC_FUNCTION_CH390|this driver takes Config::mac as a value, not as a function"
    "MAC_FUNCTION_TC6|this driver takes Config::mac as a value, not as a function"
    "MAC_FUNCTION_CYW43|this driver takes Config::mac as a value, not as a function"
    "MAC_FUNCTION_FD|this driver takes Config::mac as a value, not as a function"
    "MAC_RETURNS_INT|Config::mac is a function that returns no MacAddress"
    "HOSTNAME_RETURNS_STRING|Config::hostname is a function that returns no std::string_view")
target_link_libraries(net_config_mac_function_cyw43 PRIVATE kvasir::cyw43_firmware)
set_tests_properties(
    net_config_mac_function_ch390 net_config_mac_function_tc6 net_config_mac_function_cyw43 net_config_mac_function_fd
    net_config_mac_returns_int net_config_hostname_returns_string PROPERTIES LABELS net)

# Each frame of the address and name conversations lost once, in turn: every service done within its protocol's
# retransmission interval of the clean run (test_sim_addresses.cpp, dropEach).
add_test(NAME net_sim_addresses_drop_each COMMAND test_sim_addresses --drop-each)
set_tests_properties(net_sim_addresses_drop_each PROPERTIES LABELS net)

# echo_node.cpp: the smallest complete application - Node, a service, ServiceGroup, the loop - on the LAN8650 host
# harness; an example rather than a test, built and run here so it cannot rot.
net_test(echo_node DRIVER)

# The frame corpus reads its cases from frames/ at run time rather than having them compiled in, so adding a case is
# dropping a JSON file in that directory - no C++ to edit and nothing to regenerate. glaze reads them: reflection off
# the schema structs, and an unknown key is rejected rather than ignored, so a mistyped expectation fails the run.
if(NOT TARGET glaze::glaze)
    include(FetchContent)
    FetchContent_Declare(
        glaze
        GIT_REPOSITORY https://github.com/stephenberry/glaze.git
        GIT_TAG v9.1.0
        GIT_SHALLOW TRUE
        SYSTEM)
    FetchContent_MakeAvailable(glaze)
endif()
net_test(test_frame_corpus)
target_link_libraries(test_frame_corpus PRIVATE glaze::glaze)
target_compile_definitions(test_frame_corpus PRIVATE FRAME_CORPUS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/frames")

# test_sim_lwip: our stack against lwIP 2.2.1 on the simulation's wire (LwipStation.hpp) - a TCP/IP stack that is not
# ours as the peer. lwIP's C sources are built here as a library of their own, without an operating system (NO_SYS) and
# with lwip/lwipopts.h and the port in lwip/; not this repository's code, so not held to its warnings (-w) and seen as a
# system header. AddressSanitizer as in the tests on clang, not UBSan: lwIP's option parser shifts an octet into the
# sign bit of an int (tcp_in.c, tcp_parseopt), its undefined behaviour and not ours. lwIP's state is global: the test
# runs each case in a process of its own. Fetched at a release tag; offline: -DFETCHCONTENT_SOURCE_DIR_LWIP=<an lwIP
# checkout at that tag> (pico-sdk's lib/lwip is one).
set(KVASIR_LWIP_TAG
    STABLE-2_2_1_RELEASE
    CACHE STRING "the lwIP release test_sim_lwip runs against")
include(FetchContent)
FetchContent_Declare(
    lwip
    GIT_REPOSITORY https://github.com/lwip-tcpip/lwip.git
    GIT_TAG ${KVASIR_LWIP_TAG}
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR fetch-only)
FetchContent_MakeAvailable(lwip)
enable_language(C)
file(GLOB kvasir_lwip_sources ${lwip_SOURCE_DIR}/src/core/*.c ${lwip_SOURCE_DIR}/src/core/ipv4/*.c
     ${lwip_SOURCE_DIR}/src/core/ipv6/*.c)
add_library(kvasir_lwip STATIC ${kvasir_lwip_sources} ${lwip_SOURCE_DIR}/src/netif/ethernet.c
                               ${CMAKE_CURRENT_SOURCE_DIR}/lwip/kvasir_lwip_port.c)
target_include_directories(kvasir_lwip SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/lwip ${lwip_SOURCE_DIR}/src/include)
target_compile_options(kvasir_lwip PRIVATE -w)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(kvasir_lwip PRIVATE -fsanitize=address -fno-omit-frame-pointer)
endif()
net_test(test_sim_lwip)
target_link_libraries(test_sim_lwip PRIVATE kvasir_lwip)

# The documentation and counter checks (tools/): every header has a page under docs/Net and every identifier a page
# names exists; every counter a report lists is incremented somewhere and every one has a row.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
# The search for the seeds of the mutants that need one (tools/net_find_seeds.py), on made-up answers.
add_test(NAME net_find_seeds_self_test COMMAND ${Python3_EXECUTABLE} -B ${KVASIR_DEVICES_ROOT}/tools/net_find_seeds.py
                                               --self-test)
add_test(NAME net_docs COMMAND ${Python3_EXECUTABLE} -B ${KVASIR_DEVICES_ROOT}/tools/net_check_docs.py)
add_test(NAME net_counters COMMAND ${Python3_EXECUTABLE} -B ${KVASIR_DEVICES_ROOT}/tools/net_check_counters.py)
# docs/Net/Conformance.md, RFC 9293's requirement summary row by row: every requirement has a row, every test and every
# check message a row names exists, every MUST the stack leaves out is said on its component's page.
add_test(NAME net_conformance COMMAND ${Python3_EXECUTABLE} -B ${KVASIR_DEVICES_ROOT}/tools/net_check_conformance.py)
# Every mutant of test/net/mutants still applies to the code it names (nothing is built or changed): a spec the code has
# moved away from fails here, with the change that moved it.
add_test(NAME net_mutants_apply COMMAND ${Python3_EXECUTABLE} -B ${KVASIR_DEVICES_ROOT}/tools/net_mutate.py --check)
# ...and the runner's verdicts, on a project it makes in a temporary directory: a command that fails on the code as it
# is judges none of its mutants (NOT JUDGED), where a missing environment would otherwise read as every one killed.
add_test(NAME net_mutate_self_test COMMAND ${Python3_EXECUTABLE} -B ${KVASIR_DEVICES_ROOT}/tools/net_mutate.py
                                           --self-test)
# The count of a change's hunks no mutant touches (tools/net_mutant_hunks.py), on a repository it makes in a temporary
# directory: a hunk with a mutant inside its changed lines is covered, one with a mutant in its context only is not.
add_test(NAME net_mutant_hunks_self_test COMMAND ${Python3_EXECUTABLE} -B
                                                 ${KVASIR_DEVICES_ROOT}/tools/net_mutant_hunks.py --self-test)
# The never-compiled table's reading of trait structs (tools/net_trait_census.py), on sources it writes itself:
# inherited values, an aggregate's own defaults, template instances, durations of any unit.
add_test(NAME net_trait_census_self_test COMMAND ${Python3_EXECUTABLE} -B
                                                 ${KVASIR_DEVICES_ROOT}/tools/net_trait_census.py --self-test)
# The radio's networks as a flash cell (tools/cyw43_networks.py): the credentials file's checks, the cell's octets, and
# a cell it writes from made-up networks loaded by the C++ that defines the cell.
add_test(NAME net_cyw43_networks COMMAND ${Python3_EXECUTABLE} -B ${KVASIR_DEVICES_ROOT}/tools/cyw43_networks.py
                                         --self-test --reader $<TARGET_FILE:test_cyw43_stored_networks>)
set_tests_properties(
    net_docs
    net_counters
    net_conformance
    net_mutants_apply
    net_mutate_self_test
    net_find_seeds_self_test
    net_mutant_hunks_self_test
    net_trait_census_self_test
    net_cyw43_networks
    PROPERTIES LABELS net)
