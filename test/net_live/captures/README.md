# Captures

`kernel_mix.pcap`: 96 frames between the Linux kernel (02:00:00:00:00:01, 192.0.2.1, 2001:db8:0:1::1; dnsmasq's
DHCP, DNS and router advertisements among them) and a `host_node` (02:00:00:00:00:02, 192.0.2.146), taken with
`net_ns.py --dhcp --mtu 1280 --pcap`: address resolution and neighbour discovery, echo requests small and fragmented in
both families, TCP and UDP in both families, the admin port. Time stamps start at zero.

ctest replays it through a listening stack (`net_replay`): every frame the kernel sent must have exactly one outcome,
and everything the stack would have answered must be a frame a host may send. `test/net/test_wire_check.cpp` takes its
known-good frames from the same capture.

`sim_corrupt4.pcap`, `sim_corrupt6.pcap`: 173 frames each of the simulation (`test/net/test_sim_tcp.cpp`, scenario
`slow reader`, wire `corrupt 2 %`, seed 3, IPv4 and IPv6) between the client (02:00:00:00:00:0a, 192.0.2.10) and
the server (02:00:00:00:00:0b, 192.0.2.20), as they arrived: three segments to the server with a flipped bit among
them. Written by `test_sim_tcp --scenario 'slow reader' --profile 'corrupt 2 %' --family 4 --seed 3 --pcap FILE`;
the time stamps are the simulation's.

`tools/net_replay_compare.py` (ctest `net_replay_compare_kernel`, `net_replay_compare_simulation`) reads all three
twice - the stack through `net_replay --outcomes`, and the dissector of `tools/net_capture_to_frames.py`, written from
the RFCs - and asks that every frame's outcome is one the dissector allows.
