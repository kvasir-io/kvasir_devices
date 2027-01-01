# Conformance: RFC 9293's requirement summary, row by row

## Purpose

RFC 9293 appendix B lists every requirement of TCP by an identifier - `MUST-1` ... `MUST-69`,
`SHLD-1` ... `SHLD-31`, `MAY-1` ... `MAY-18`, `REC-1`. This page has one row for each: what
the stack does about it, and the test that would fail if it stopped. It is the place to look
before saying "the stack conforms", and the list of what it knowingly does not do.

`tools/net_check_conformance.py` (ctest `net_conformance`) keeps the page honest as far as a
script can: every identifier of the appendix has a row and no row has another; every test
file named exists and has the function named; every quoted check message is in that file,
every quoted rule in the oracle, every quoted sentence in the page it is quoted from; and a
MUST that is not implemented is named by its identifier on the page of the component that
leaves it out. It cannot tell whether a test really fails when the requirement is broken -
that was read by hand when the row was written, and is what a mutant in `test/net/mutants` proves for
the rows that have one.

## How to read a row

- **level** is the keyword of the RFC's own sentence. Where appendix B puts its mark in
  another column, the row says so.
- **status**: `tested` - a named check fails when the requirement is broken; `tested
  (oracle)` - `WireCheck` or `OptionCheck`, which judge the frames the stack sends in the
  test links ([Testing](Testing.md)), have a rule for it; `tested (in part)` - the row says
  which part has no check; `implemented, no test found`; `not implemented`; `not
  applicable` - a rule for applications, or for an interface this stack has not.
- **evidence**: `` `test_x.cpp :: function` - "message" `` is a check in `test/net` (or
  `test/net_fuzz`), its message copied from the source. Several suites keep their checks in
  one function (`everyCheck`) or in `main`. Three kinds of evidence build their message at
  run time - the frame corpus and the two simulations - and are given by the name of the
  case instead.

## The table

| ReqID | level | requirement (RFC body) | status | evidence |
|---|---|---|---|---|
| **PUSH flag** | | | | |
| MAY-16 | MAY | A series of SENDs without the PUSH flag may be aggregated internally without being sent | tested | `test_tcp_active_open.cpp :: testTheHandleReportsWhyAConnectionEnded` - "with Nagle a second small segment waits for the first's ACK". There is no PUSH flag at all: every write goes into the send ring and only Nagle holds a partial segment (`Tcp.hpp`). |
| SHLD-27 | SHOULD | Collapse successive PSH bits when packetizing, to send the largest possible segment | tested | `test_tcp_window_sizing.cpp :: everyCheck` - "a send ring above 2 x MSS sends close-to-full segments" (4096-octet writes leave as MSS-sized segments: a segment boundary is not a write boundary). PSH is set on every data segment (`Tcp.hpp`), so there is no PSH state to collapse. |
| MAY-15 | MAY | SEND call can specify PUSH | not implemented | `TcpConnection::send(std::span<std::byte const>)`, `TcpConnection.hpp`, and `TcpStream::send` (`Handles.hpp`) take no flag. Docs, `Tcp.md` Known limitations: "**URG is not honoured** (PSH is set on every data segment we send), and there is no out-of-band data support" |
| MUST-60 | MUST NOT | Without PUSH flags on SEND: the sender must not buffer data indefinitely | tested | `test_tcp_active_open.cpp :: testDataFlowsBothWaysOnAnActiveConnection` - "they go out in one segment" (seven octets leave on the next service pass); the Nagle hold ends: `testTheFinFollowsTheLastDataWithoutWaitingForItsAcknowledgement` - "after close it does not wait: the held bytes go, and the FIN behind them"; `test_tcp_transfer.cpp :: main` - "the transfer resumes once the window reopens". |
| MUST-61 | MUST | Without PUSH flags on SEND: set PSH in the last buffered segment | tested | `test_tcp_client.cpp :: testConnectByAddressEstablishesAndCarriesData` - "and onto the wire" (counts frames with `tcp_flag::psh`, `framesTo`). PSH on every data segment: `Tcp.hpp`. |
| MAY-17 | MAY | Pass a received PSH to the application | not implemented | `receive()` returns octets only (`TcpConnection.hpp`); the parsed flags are not kept. Not stated in docs. |
| SHLD-28 | SHOULD | Send a maximum-sized segment whenever possible | tested | `test_tcp_window_sizing.cpp :: everyCheck` - "a send ring above 2 x MSS sends close-to-full segments"; `test_tcp_options.cpp :: everyCheck` - "payload is the negotiated MSS minus the 12 option bytes". |
| **Window** | | | | |
| MUST-1 | MUST | The window size is treated as an unsigned number | tested | `test_wscale.cpp :: everyCheck` - "a full 16-bit field with shift 7 becomes an ~8 MiB window" (0xffff read as negative would not); `test_tcp_active_open.cpp :: testThePersistBackoffIsForgottenWhenTheWindowReopens` - "a pure window update reopens the window" (`sndWnd == 65535`). |
| REC-1 | RECOMMENDED (table: SHOULD) | 32-bit fields for the send and receive windows, all window arithmetic in 32 bits | tested | `test_wscale.cpp :: everyCheck` - "a post-handshake window is scaled by the peer's shift" (`8192 << 7`), "the window we advertise, unscaled by the peer, exceeds 64 KiB". `std::uint32_t sndWnd`, `TcpConnection.hpp`. |
| SHLD-14 | SHOULD NOT | A receiver should not shrink the window (move the right edge left) | tested | `test_arena_starvation.cpp :: everyCheck` - "the right edge of the advertised window did not move left". Code: `Tcp::receiveWindow`, `Tcp.hpp`. |
| SHLD-15 | SHOULD NOT | When the peer shrank the window (usable window negative): send no new data | tested | `test_tcp_active_open.cpp :: testAPeerThatTakesWindowBackIsSentNothingNew` - "the window shrank below what is in flight: nothing new is sent, and the connection is ", "the retransmission is from SND.UNA and no longer than the window the peer left" (without Nagle, which alone held the new data back in a first version of the test: the mutant survived it). Code: `Tcp::usableWindow`. |
| SHLD-16 | SHOULD | ... but retransmit normally the old data between SND.UNA and SND.UNA+SND.WND | tested | `test_tcp_transfer.cpp :: main` - "every retransmission stays within the advertised window". Code: `Tcp::resendOldest`, `Tcp.hpp`. |
| SHLD-17 | SHOULD NOT | Do not time the connection out because data beyond the right window edge is not acknowledged | tested (in part) | The retry budget: `test_tcp_transfer.cpp :: main` - "probes do not count against the retransmission retry budget", "a shut window never closes the connection (RFC 1122 4.2.2.17)" (40 s). Against it: the user timeout ends such a connection after `tcpUserTimeout` (120 s) - see MUST-37. |
| MUST-34 | MUST | The sender is robust against window shrinking (a negative usable window) | tested | `test_tcp_active_open.cpp :: testAPeerThatTakesWindowBackIsSentNothingNew` - "the window shrank below what is in flight: nothing new is sent, and the connection is ", "the retransmission is from SND.UNA and no longer than the window the peer left" (without Nagle, which alone held the new data back in a first version of the test: the mutant survived it). Code: `Tcp::usableWindow`. |
| MAY-8 | MAY | The receiver may keep its offered window closed indefinitely | implemented, no test found | Nothing times a closed receive window out in ESTABLISHED (only FIN-WAIT-2 has a timer, `Tcp.hpp`). That zero is advertised is tested: `test_tcp_active_open.cpp :: testDelayedAcksAndWindowUpdatesRunInFinWait` - "and was told it is zero". That it stays so for any length of time is not. |
| MUST-35 | MUST | A window that shrinks to zero is probed in the standard way | tested | `test_tcp_transfer.cpp :: main` - "the peer's window is closed", then "the device keeps probing a closed window instead of giving up". |
| MUST-36 | MUST | Probing of zero (offered) windows is supported | tested | `test_tcp_active_open.cpp :: testAZeroWindowProbeThePeerTakesIsDataItAcknowledged` - "into the shut window goes a probe of one octet, the first that waits". Code: `Tcp::retransmit` / `resendOldest`, `Tcp.hpp`. |
| SHLD-29 | SHOULD | The first probe goes out when the zero window has existed for one retransmission timeout | tested | `Tcp::holdForShutWindow`, `Tcp.hpp`, arms the RTO afresh. `test_tcp_requirements.cpp :: testTheFirstZeroWindowProbe` - "nothing for a retransmission timeout", "then a probe of one octet". |
| SHLD-30 | SHOULD | The interval between successive probes increases exponentially | tested | `test_tcp_active_open.cpp :: testThePersistBackoffIsForgottenWhenTheWindowReopens` - "persisting has backed the RTO off to the maximum". Code: `Tcp.hpp`. |
| MUST-37 | MUST | As long as the peer acknowledges the probes, the connection is allowed to stay open | not implemented | Deviation by default: `Tcp::withinUserTimeout`, `Tcp.hpp`, aborts (RST) a connection whose peer holds the window at zero for `tcpUserTimeout` = 120 s (`NetTraits.hpp`; 0 switches it off). A test pins the deviation: `test_tcp_active_open.cpp :: testAPeerThatNeverLetsUsDeliverIsGivenUpOn` - "the connection is aborted once nothing has been deliverable for tcpUserTimeout". Stated in [Tcp](Tcp.md), Known limitations. |
| MAY-7 | MAY | Old data beyond SND.UNA+SND.WND may also be retransmitted | not implemented | `Tcp.hpp`: a retransmission is cut to the window (one octet when it is zero). Docs, `Tcp.md`: "**A retransmission must fit the receiver's advertised window.**" |
| MUST-66 | MUST | RST and URG of every incoming segment are processed even when the receive window is zero | tested (in part) | The RST half: `test_tcp_active_open.cpp :: testAResetIsObeyedWhenTheReceiveWindowIsShut` - "precondition: the receive buffer is full, the window zero", "a reset at RCV.NXT is obeyed although the window is shut". URG is not implemented at all (MUST-30). |
| **Urgent Data** | | | | |
| MUST-30 | MUST | The urgent mechanism is supported | not implemented | Docs, `Tcp.md` Known limitations: "**URG is not honoured** (PSH is set on every data segment we send), and there is no out-of-band data support" Code: `TcpOptions::parse` reads no urgent pointer; `Tcp::emit` writes it as 0 (`Tcp.hpp`); `tcp_flag::urg` is never tested or set. |
| MUST-62 | MUST | The urgent pointer points to the octet following the urgent data | not implemented | as MUST-30 (never sent, never read) |
| MUST-31 | MUST | A sequence of urgent data of any length is supported | not implemented | as MUST-30 |
| MUST-32 | MUST | The application is informed asynchronously when urgent data arrives or the pointer advances | not implemented | as MUST-30; `TcpStream` (`Handles.hpp`) has no such call |
| MUST-33 | MUST | The application can learn how much urgent data remains to be read | not implemented | as MUST-30 |
| SHLD-13 | SHOULD NOT | New applications should not employ the urgent mechanism | not applicable | A rule for applications. Checked: `TcpConnection::send` and `TcpStream::send` have no URGENT flag, so an application here cannot. |
| **TCP Options** | | | | |
| MUST-4 | MUST | End of Option List, No-Operation and Maximum Segment Size are supported | tested | MSS: `test_tcp_active_open.cpp :: testASynAckEstablishesAndIsAcked` - "the peer's smaller MSS was adopted". NOP: `test_wscale.cpp :: everyCheck` - "the peer's shift is remembered" (the option follows a NOP). EOL: only as trailing padding of SYNs the tests build (`test_tcp_options.cpp :: everyCheck` - "SACK-permitted is returned to a peer that offered it"); no test puts an option behind an EOL and expects it ignored. Code: `TcpOptions.hpp`. |
| MUST-5 | MUST | A TCP option can be received in any segment | tested | `test_tcp_options.cpp :: everyCheck` - "a segment with a fresh timestamp is accepted" (a data segment), "every malformed option area is survived without losing the connection" (options on pure ACKs). |
| MUST-6 | MUST | An option that is not implemented is ignored without error (it has a length) | tested | `test_tcp_options.cpp :: everyCheck` - "a bare stack transfers with a full peer" (window scale, SACK and timestamps compiled out; the peer sends all three), and kind 0xfe in "every malformed option area is survived without losing the connection". |
| MUST-68 | MUST | Every option except EOL and NOP has a length field | tested (oracle) | What the stack sends: `WireCheck.hpp`, `Detail::tcp` - "TCP: an option without its length byte", "TCP: an option runs past the header". What it receives is skipped by its length: `TcpOptions.hpp`. |
| MUST-7 | MUST | An illegal option length (e.g. zero) is coped with | tested | `test_tcp_options.cpp :: everyCheck` - "every malformed option area is survived without losing the connection", "and real data still arrives after them"; memory safety by `fuzz_tcp.cpp` (option bytes from the input). The stack stops reading the options there (`TcpOptions.hpp`); it does not reset. |
| MUST-64 | MUST | Options are processed even when they do not begin on a word boundary | tested | `test_wscale.cpp :: everyCheck` - "the peer's shift is remembered" (the SYN's options are NOP, then window scale at octet 1). |
| MUST-14 | MUST | Sending and receiving the MSS option are both implemented | tested | sent: `test_tcp_active_open.cpp :: testConnectEmitsAWellFormedSyn` - "an MSS option advertising our MSS"; received: `testASynAckEstablishesAndIsAcked` - "the peer's smaller MSS was adopted". |
| SHLD-5 (IPv4) | SHOULD | An MSS option in every SYN when the receive MSS is not 536 | tested | `test_tcp_active_open.cpp :: testConnectEmitsAWellFormedSyn` - "an MSS option advertising our MSS"; SYN-ACK: `test_wscale.cpp :: everyCheck` - "and the SYN-ACK carries only the MSS option". |
| SHLD-5 (IPv6) | SHOULD | ... when it is not 1220 | tested | `test_tcp_active_open.cpp :: testAnIpv6ConnectionAdvertisesAnIpv6Mss` - "advertising MTU - 40 - 20, not MTU - 20 - 20"; `test_tcp_link_mtu.cpp :: testASynOffersWhatTheLinkCarries` - "a SYN of ours offers 1220 as well". |
| MAY-3 | MAY | The MSS option may be sent always | tested | It is unconditional (`TcpOptions::synOptions`); the checks of SHLD-5: `test_tcp_active_open.cpp :: testConnectEmitsAWellFormedSyn` - "an MSS option advertising our MSS". |
| MUST-15 (IPv4) | MUST | No MSS option received at setup: a send MSS of 536 is assumed | tested | `test_tcp_active_open.cpp :: testWithoutAnMssOptionTheDefaultIsAssumed` - "a SYN without an MSS option over IPv4: 536 is assumed", "and the first segment of a kilobyte is no longer than that". Code: `TcpCongestion::defaultMss`, `defaultIpv4Mss`. |
| MUST-15 (IPv6) | MUST | ... 1220 over IPv6 | tested | Passive open: `test_tcp_active_open.cpp :: testWithoutAnMssOptionTheDefaultIsAssumed` - "a SYN without an MSS option over IPv6: 1220 is assumed". Active open, before the SYN-ACK: `test_tcp_active_open.cpp :: testAnIpv6ConnectionAdvertisesAnIpv6Mss` - "and assuming RFC 8200's 1220 until the peer says otherwise". |
| MUST-16 | MUST | The effective send MSS is the smaller of the peer's MSS and what IP permits, less TCP and IP options | tested | `test_tcp_active_open.cpp :: testThePeersMssIsFlooredAndCapped` - "an MSS above ours is capped to ours"; `test_tcp_options.cpp :: everyCheck` - "payload is the negotiated MSS minus the 12 option bytes", "so no datagram exceeds the path MTU - the bug this catches is silent"; `test_tcp_link_mtu.cpp :: testASynOffersWhatTheLinkCarries` - "and the connection it opens sends 1220 at most, whatever the peer's SYN-ACK takes". Code: `TcpCongestion::effectiveMss`, `TcpCongestion.hpp`. |
| SHLD-6 | SHOULD | Where an interface's effective MTU varies packet to packet, the MSS option is computed from the smallest | not applicable | Checked: the links are Ethernet-framed with one compile-time MTU (`packets.ipMtu`, `NetTraits.hpp`); no header compression. The one MTU that can change at run time, an IPv6 router's advertised link MTU, is honoured and tested: `test_tcp_link_mtu.cpp :: testASynOffersWhatTheLinkCarries` - "a router said 1280: the SYN-ACK offers 1220". |
| MUST-65 | MUST NOT | The MSS option is not sent in segments without SYN | tested (oracle) | `WireCheck.hpp`, `Detail::tcp` - "TCP: MSS option outside a SYN (RFC 9293 3.7.1)". Also a named check: `test_tcp_options.cpp :: everyCheck` - "whose headers stay at the bare 20 bytes". |
| MUST-67 | MUST | The MSS value sent is at most MMS_R - 20 | tested | `test_tcp_link_mtu.cpp :: testASynOffersWhatTheLinkCarries` - "over IPv6, nothing said about the link: the traits' size, the MTU less sixty octets" (compared with `ipMtu - 60`, not with the trait). IPv4: `tcpMss = ipMtu - 40`, `NetTraits.hpp`; the IPv4 checks compare with `FuzzTraits::tcpMss` itself. |
| MUST-69 | MUST | What follows End of Option List in the header is zero padding | tested (oracle) | `WireCheck.hpp`, `Detail::tcp` - "TCP: something behind End of Option List (RFC 9293 3.1)"; the rule has its own case in `test_wire_check.cpp` ("something behind the End of Option List"). Code: the option builders of `TcpOptions.hpp` pad with zeros. |
| **TCP Checksums** | | | | |
| MUST-2 | MUST | The sender generates the checksum | tested (oracle) | `WireCheck.hpp`, `Detail::tcp` - "TCP: checksum wrong (RFC 9293 3.1)". Code: `Tcp.hpp`. |
| MUST-3 | MUST | The receiver checks the checksum | tested | `test_frame_corpus.cpp :: checkExpectations` (message `tcp-syn-30: frames_dropped_checksum`), case `tcp-syn-30` in `frames/captured/tcp-syn.json` with `"checksumError": true` (21 captured TCP cases in 12 files of `frames/captured/` carry it). Payload integrity: `test_sim_tcp.cpp :: cell` on the profile `"corrupt 2 %"` (every byte compared, `SimTransfer.hpp`). Code: `Tcp.hpp`. |
| **ISN Selection** | | | | |
| MUST-8 | MUST | The ISN generator has a clock-driven component (the 4 microsecond timer) | tested | `test_isn_ephemeral.cpp :: testIsnAdvancesWithTime` - "advancing by exactly one tick per 4 us". Code: `Isn.hpp`. |
| SHLD-1 | SHOULD | ISN = M + F(local, remote, secret) with F a PRF | tested | `test_isn_ephemeral.cpp :: testTheIsnIsTheReferencePrfPlusTheTimer` - "ISN = 250000 + low 32 bits of SipHash-2-4(key, connection id)"; used by the engine: `test_tcp_active_open.cpp :: testTwoConnectsPickDistinctPortsAndIsns` - "and different ISNs (RFC 6528)". |
| MUST-9 | MUST NOT | F is not computable from outside the host | tested | `test_isn_ephemeral.cpp :: testTheSecretActuallyKeysIt` - "the key changes the ISN"; the `static_assert(!std::is_default_constructible_v<NetFuzz::NullLink::Stack>)` there: no stack without a key. The key's quality is the platform's (docs, `Readiness.md`: "The stack's key never changes while it runs."). |
| **Opening Connections** | | | | |
| MUST-10 | MUST | Simultaneous open attempts are supported | tested | `test_tcp_active_open.cpp :: testSimultaneousOpen` - "a bare SYN in SYN_SENT moves to SYN_RECEIVED", "their SYN-ACK establishes the connection". |
| MUST-11 | MUST | SYN-RECEIVED remembers whether it was reached by a passive or an active OPEN | tested | Passive (back to listening, nobody told): `test_tcp_options.cpp :: everyCheck` - "A's RST frees its half-open". Active (a simultaneous open; the user is told): `test_tcp_requirements.cpp :: testAResetAfterASimultaneousOpen` - "a reset ends it, and the one who opened it is told"; and a SYN alone in it is challenged as in a synchronized state (RFC 9293 section 3.10.7.4, fourth step): `test_tcp_active_open.cpp :: testASynAloneInTheSynReceivedOfASimultaneousOpenIsChallenged` - "a challenge ACK, and the SYN counted in SYN-RECEIVED". |
| MUST-41 | MUST NOT | A passive OPEN does not affect any connection record created before | tested | `test_tcp_active_open.cpp :: testAListenLeavesAConnectionAloneAndAResetMayCarryData` - "two passive opens later the connection is as it was, and its data arrives" (a listen on another port and on the connection's own). Code: `Tcp::listen` writes the listeners' table only. |
| MUST-42 | MUST | LISTEN on a port is possible while a connection with the same local port is in SYN-SENT or SYN-RECEIVED | tested | SYN-RECEIVED: `test_net_security.cpp :: everyCheck` - "it fills the listen backlog, and only that". SYN-SENT: `test_tcp_requirements.cpp :: testAListenBesideAnOpen` - "a listen on its local port is accepted", "and takes a SYN of another peer port". |
| MUST-44 | MUST | With no local address given, IP is asked to select one before the first SYN | tested | `test_tcp_active_open.cpp :: testAnActiveConnectionKeepsTheAddressItStartedFrom` - "with a link-local address only, the SYN leaves from it". With none to select (no IPv4 address before a lease or after it ended, no IPv6 one of the destination's scope) the open is refused: `test_tcp_address_lost.cpp :: testAnOpenWithNoAddressToLeaveFromIsRefused` - "no address of the family: the open is refused, no connection taken", "and no SYN goes out", "the address back: the open goes, from it". Code: `Tcp.hpp` (`Tcp::connect`). |
| MUST-45 | MUST | At all other times the same local address as in the previous segments is used | tested | `test_tcp_active_open.cpp :: testAnActiveConnectionKeepsTheAddressItStartedFrom` - "an address the host is given meanwhile changes nothing: the SYN is sent again from the " (the literal goes on in a second one: "first one"); `test_tcp_active_open.cpp :: testAConnectionAnswersFromTheAddressItWasReachedAt` - "and so does every segment after it: the data, the data sent again, the FIN". |
| MUST-46 | MUST (table: MUST NOT) | A local OPEN to an invalid remote address (broadcast, multicast) is rejected as an error | tested | `test_tcp_active_open.cpp :: testAnOpenToAnAddressThatIsNoHostIsRefused` - " is refused: no connection, no SYN" (the limited and the subnet's broadcast address, a group, the unspecified and a loopback address, this host's own, an IPv6 group, `::`), "control: an open to a host's address sends its SYN". Code: `L3::mayBePeer`, asked by `Tcp::connect` before it takes a connection. Four mutants. |
| MUST-57 | MUST | A segment addressed to a broadcast or multicast address is silently discarded | tested | `test_tcp_discards.cpp :: testASynThatIsNotBetweenTwoHostsIsDiscarded` - ": no answer, no handshake" (a SYN to the limited broadcast address, to the subnet's, to a group of either family), "and counted as that, once". Code: `Tcp::onSegment`, `isOurUnicast`. A mutant that takes the check out is killed. |
| **Closing Connections** | | | | |
| SHLD-2 | SHOULD | A received RST may carry data | tested | `test_tcp_active_open.cpp :: testAListenLeavesAConnectionAloneAndAResetMayCarryData` - "a reset at RCV.NXT that carries twenty octets is obeyed like any other". |
| MUST-12 | MUST | The application is told whether the remote side closed normally or aborted | tested | `test_tcp_active_open.cpp :: testTheHandleReportsWhyAConnectionEnded` - "after both FINs: closed, not aborted, reason peer_fin", "a RST: reason peer_rst". |
| MAY-1 | MAY | Half-duplex close: after CLOSE the application cannot read any more | not implemented | `close()` only closes the sending side; receiving goes on in FIN-WAIT-1/2 (`Tcp::canReceive`, `Tcp.hpp`; `test_tcp_active_open.cpp :: testDelayedAcksAndWindowUpdatesRunInFinWait`). |
| SHLD-3 | SHOULD | (half-duplex close) data pending at CLOSE or arriving after it: send a RST | tested | The close after which the application can no longer read is `Tcp::release` (`Tcp.hpp`, a destroyed `TcpStream`); `close()` with the handle held is a half-close. `test_tcp_released_unread.cpp :: testLetGoUnread` - "a reset in the next pass"; behind an answer that is on the way, so that the peer does not lose it to the reset (section 3.10.7.4; Linux resets at once): `test_tcp_released_unread.cpp :: testTheAnswerGoesFirst` - "the FIN acknowledged: a reset"; `test_tcp_released_unread.cpp :: testOctetsAfterIt` - "octets with a FIN", "octets behind a hole"; `test_tcp_released_unread.cpp :: testAProbeIntoAShutWindow` - "an octet into the shut window: a reset"; not for a half-close: `test_tcp_released_unread.cpp :: testAHandleReadsOnAfterClose` - "closed, the handle held: all 5000 octets are read, no reset". The packetdrill script `test/net_live/packetdrill/close-with-unread-data-resets.pkt` compares it with Linux. |
| MUST-13 | MUST | An active close lingers in TIME-WAIT for 2 x MSL | not implemented | Deliberate deviation: 10 s, and it can end earlier. Docs, `Tcp.md` Known limitations: "**TIME-WAIT is `tcpTimeWait`, 10 s, not 2·MSL** (four minutes, RFC 9293 section 3.6.1, MUST-13), it ends early for a released connection when a new one needs the slot". The linger that exists is tested: `test_tcp_active_open.cpp :: testTimeWaitReacksARetransmittedFin` - "and the 2MSL timer was restarted", "then it closes"; `testWithTheSwitchOffALingeringConnectionKeepsItsSlot`. |
| MAY-2 | MAY | A new SYN may reopen the connection from TIME-WAIT | tested | `test_tcp_active_open.cpp :: testTimeWaitAcceptsANewConnectionOnTheSameTuple` - "a SYN above RCV.NXT on the same tuple opens a new connection"; condition (1): `testAReopenedConnectionStartsAboveTheOldOne` - "with an ISS above every sequence number the old incarnation used". Condition (2), back to TIME-WAIT for an old duplicate, is not implemented (docs, same Known-limitations entry). |
| SHLD-4 | SHOULD | Timestamps are used to reduce TIME-WAIT (RFC 6191) | tested | `test_tcp_active_open.cpp :: testTimeWaitReopensOnlyForAProvablyNewerSyn` - "timestamps both ways: a higher TSval reopens, below RCV.NXT", "a lower TSval does not, even far above RCV.NXT" (the messages are the `ReopenCase::what` texts; a refusal gets " (dropped silently, counted)" appended). Code: `Tcp::mayReopen`, `Tcp.hpp`. |
| **Retransmissions** | | | | |
| MUST-19 | MUST | Slow start, congestion avoidance and exponential backoff of the RTO are implemented | tested | Slow start: `test_tcp_transfer.cpp :: main` - "the first burst is limited by the congestion window", "the congestion window grows across successive round trips"; after a timeout `test_tcp_window_recovery.cpp :: testATimeoutRepairsTheFlightInSlowStart` - "its acknowledgement two", "theirs four". Congestion avoidance: `test_tcp_requirements.cpp :: testCongestionAvoidance` - "a window of acknowledgements grows the window by about one segment". Loss: `test_tcp_transfer.cpp :: main` - "a retransmission timeout collapses the window to one segment". Backoff: `test_tcp_active_open.cpp :: testTheSynIsRetransmittedWithBackoffThenGivenUp` - "with exponential backoff up to tcpRtoMax". |
| MAY-4 | MAY | A retransmission identical to the original may reuse its IPv4 Identification | implemented, no test found | Every unfragmented datagram carries ID 0 (`Ipv4Layer::atomicIdent`, `Ipv4.hpp`), a retransmission included. |
| MUST-18 | MUST | The RTO follows RFC 6298, with Karn's algorithm for the samples | tested | `test_tcp_recovery.cpp :: everyCheck` - "first sample of 20 ms derives a timeout of 3R = 60 ms", "no RTT sample is taken across a retransmission (Karn)"; `test_tcp_options.cpp :: everyCheck` - "Karn's sampler has given up on this segment"; `test_tcp_handshake_rtt.cpp` - the handshake's first sample (3R), none by the clock from a SYN or SYN-ACK sent again, none from one that waited for the neighbour, RTTVAR damped when the round trip falls (Linux tcp_rtt_estimator, beyond 2.3); a handshake that timed out starts the data's timeout at 3 s (5.7) - `testAHandshakeThatTimedOutStartsAtThreeSeconds`. Note: not RFC 6298 (2.4)'s least of 1 s (a SHOULD), but SRTT + max(`tcpRtoMin`, 4 x RTTVAR) with `tcpRtoMin` = 200 ms, as Linux: `test_tcp_window_recovery.cpp :: testASteadyLongRoundTripLeavesRoomForADelayedAcknowledgement`. |
| **Generating ACKs** | | | | |
| MUST-58 | MUST | ACKs are aggregated whenever possible | tested | `test_tcp_transfer.cpp :: testADuplicateOfReceivedDataIsAcknowledgedAtOnce` - "three small segments: their acknowledgement is delayed", "that says where we are: behind all three segments"; riding on data: `testADataSegmentHeldBackOwesNoAcknowledgement` - "no pure ACK goes out: none was owed". |
| SHLD-31 | SHOULD | Segments with higher beginning sequence numbers are held for later processing | tested | `test_tcp_active_open.cpp :: testSegmentsDelivered3Then1Then2AreReassembled` - "the segment ahead of the gap is held, not delivered", "in order A, B, C"; `test_tcp_transfer.cpp :: main` - "filling the hole delivers everything parked behind it". |
| MUST-59 | MUST | A series of queued segments is processed completely before any ACK is sent | tested (in part) | The only queue TCP has is the out-of-order cache, drained before the ACK: `test_tcp_options.cpp :: everyCheck` - "and the cumulative ACK jumps over everything parked". Frames from the driver are not queued: each is processed and acknowledged (by the delayed-ACK rules) as it is handed over. See Unsure. |
| MAY-13 | MAY | A valid segment in the window but not at its left edge may be acknowledged at once | tested | `test_tcp_transfer.cpp :: main` - "out-of-order data draws an immediate duplicate ACK, not a delayed one". |
| SHLD-18 | SHOULD | A delayed ACK is implemented | tested | `test_tcp_transfer.cpp :: main` - "a small in-order segment does not draw an immediate ACK", "and the delay timer is armed". |
| MUST-40 | MUST | The ACK delay is less than 0.5 s | tested | `test_tcp_transfer.cpp :: main` - "the delayed ACK goes out when the timer expires" (after `tcpDelayedAck` + 5 ms = 45 ms), "and the original deadline still stands". A firmware's own value: `validateTraits` (`NetTraits.hpp`) refuses 500 ms and more at compile time. |
| SHLD-19 | SHOULD | An ACK at least for every second full-sized segment (2 x RMSS of new data) | tested | `Tcp::acknowledge`, `Tcp.hpp` (`unackedBytes + 2U * dataOptionBytes(connection) >= 2U * connection.mss`: the first of the two counts to come - a full segment as it is sent, the MSS less its options, RFC 9293 section 3.8.6.2.2's Eff.snd.MSS and Linux's rcv_mss; 2 x RMSS alone would conform too). On a shared link ring, the second that uses its connection's part up waits, among others that receive and all answer, for the application's answer, two service passes at most and once for each answer, a third having no room: `test_tcp_ring_offer.cpp :: testThePartsSecondSegmentWaitsForTheAnswer`. `test_tcp_requirements.cpp :: testEverySecondSegmentIsAcknowledged` - "one segment may wait", "the second is acknowledged at once"; `testEverySecondTimestampedSegmentIsAcknowledged` - with timestamps, "the second is acknowledged at once". With `txStagingReserve` each is built, and takes the place of the older one of its connection still waiting in the driver's staging ring (`Tcp::takeOlderAcksPlace`; RFC 5681 section 4.2 leaves fewer to careful consideration): `test_tcp_ack_staging.cpp :: testTheNewerTakesTheOlderOnesPlace`. |
| MUST-39 | MUST | A receiver SWS avoidance algorithm is included | tested (in part) | The unsolicited window update is held until the window can grow by min(2 x MSS, half the buffer), or by the one MSS of section 3.8.6.2.2 once the peer has less than a segment of it left: `Tcp::service`, `Tcp::waitsForASegment` (`test_tcp_requirements.cpp :: testTheStepOfAWindowUpdate`). The buffer is what the queue holds and could still take; over a shared arena that may be a single block (`test_tcp_ring_offer.cpp :: testAShutWindowOpensToAnEmptyQueue`). `test_tcp_requirements.cpp :: testASmallIncreaseIsNotAnnounced` - "a hundred octets more of window are not announced", "a large increase is". Not covered by the code: any other segment that leaves advertises the ring's free space as it is (`Tcp::emit`, `Tcp.hpp`), so the right edge does advance in small steps there - kept fixed, a connection whose application waits for a whole message stood still for good (`testTheRestOfAMessageGetsItsRoom`); and on a link's shared receive ring (`linkRxBytes`) the window a turn or a quiet connection is told may move it by less than a segment, as [Tcp.md](Tcp.md) says where it tells who counts as receiving. See Judgement calls. |
| **Sending Data** | | | | |
| MUST-49 | MUST | The TTL used for TCP segments is configurable | tested | Compile-time traits for the whole stack, not per connection: `ipv4DefaultTtl`, `ipv6HopLimit` (`NetTraits.hpp`). `test_tcp_requirements.cpp :: testTheTtlIsConfigurable` - "a segment carries the configured TTL / hop limit". |
| MUST-38 | MUST | A sender SWS avoidance algorithm is included | tested | A segment the peer's window cuts short waits while it is less than half a segment, for 200 ms at most: `Tcp::windowCutHolds` (`Tcp.hpp`). `test_tcp_window_sizing.cpp :: lessThanHalfASegmentWaits` - "with nothing in flight half a segment goes too", "and an octet less waits", "for the override timeout"; `aWindowOfLessThanTwoSegments`; `aPeerWithLessThanASegment`; `aWindowThatShrinks`; and what thirteen kinds of receiver get, `whatAPeerGets`. The rules of section 3.8.6.2.1 are recommended, and one is departed from. See Judgement calls. |
| SHLD-7 | SHOULD | The Nagle algorithm is implemented | tested | `test_tcp_active_open.cpp :: testTheHandleReportsWhyAConnectionEnded` - "with Nagle a second small segment waits for the first's ACK"; `testTheFinFollowsTheLastDataWithoutWaitingForItsAcknowledgement` - "control: a second small write waits for the first one's acknowledgement". |
| MUST-17 | MUST | An application can disable Nagle on a connection | tested | `test_tcp_active_open.cpp :: testTheHandleReportsWhyAConnectionEnded` - "with TCP_NODELAY it goes out at once". API: `TcpStream::setNodelay`. |
| **Connection Failures** | | | | |
| MUST-20 (R1) | MUST | At R1 retransmissions negative advice is passed to the IP layer | tested | `test_neighbor_reachability.cpp :: testAConnectionOutlivesANewHardwareAddress` - "found, and the connection goes on", for the peer itself over IPv4 and IPv6 and for a gateway; `testAPeerThatIsOnlySlowStaysKnown` - "the third timeout asks the neighbour and puts the segment size on trial". Code: `Tcp::retransmit`, `Tcp::doubtRetries`, `L3::doubtReachable`. |
| MUST-20 (R2) | MUST | At R2 the connection is closed | tested | `test_tcp_active_open.cpp :: testGivingUpOnAConnectionTellsThePeer` - "unacknowledged data eventually aborts the connection", "and a RST was sent to the peer". |
| MUST-21 | MUST | An application can set R2 for a particular connection | not implemented | R2 is `tcpMaxRetries` and `tcpUserTimeout`, compile-time traits of the whole stack (`NetTraits.hpp`). Per connection only for the handshake: `connect(..., timeout)` - `test_tcp_active_open.cpp :: testTheHandleReportsWhyAConnectionEnded` - "a connect with a 3 s deadline gives up at 3 s, not after 243 s". Stated in [Tcp](Tcp.md), Known limitations. |
| SHLD-9 | SHOULD | The application is informed when R1 is reached and before R2 | not implemented | At R1 only the neighbour cache is told (MUST-20); `TcpStream` has no report before the connection ends (`reason()` is set at the end only). Stated in [Tcp](Tcp.md), Known limitations. |
| SHLD-10 | SHOULD | R1 corresponds to at least 3 retransmissions | tested | R1 is the third timeout in a row, which sends the third retransmission (`Tcp::doubtRetries`): `test_neighbor_reachability.cpp :: testAPeerThatIsOnlySlowStaysKnown` - "nothing is asked before the third timeout". |
| SHLD-11 | SHOULD | R2 corresponds to at least 100 seconds | tested | R2 is the timeout after the 8th retransmission in a row (`retries > tcpMaxRetries`, `NetTraits.hpp`, `Tcp.hpp`): 511 x the first RTO, 102.7 s at a round trip of a millisecond and less (SRTT + `tcpRtoMin` = 201 ms), and `tcpUserTimeout` (120 s) where it is longer than 34 ms. `test_tcp_active_open.cpp :: testUnacknowledgedDataIsGivenUpAfterAHundredSeconds` - "the data goes again 1, 3, 7, 15, 31, 63, 127 and 255 first timeouts after it left", "and the connection is given up 511 of them after it left, at the retransmission limit". [Tcp](Tcp.md), Known limitations. |
| MUST-22 | MUST | SYN retransmissions are handled in the same way, the application notified | tested | `test_tcp_active_open.cpp :: testTheSynIsRetransmittedWithBackoffThenGivenUp` - "with exponential backoff up to tcpRtoMax", "and gives up after tcpMaxRetries", "reporting an abort"; `test_tcp_client.cpp :: testAnUnansweredConnectTimesOut`. |
| MUST-23 | MUST | R2 for a SYN is large enough for retransmission during at least 3 minutes | tested | SYNs at 0, 1, 3, 7, 15, 31, 63, 123, 183 s, given up at 243 s (`tcpRtoStart` 1 s, `tcpMaxRetries` 8, `tcpRtoMax` 60 s; `tcpUserTimeout` has no say in SYN-SENT, `Tcp::withinUserTimeout`): `test_tcp_active_open.cpp :: testTheSynIsRetransmittedWithBackoffThenGivenUp` - "the SYN leaves at 0, 1, 3, 7, 15, 31, 63, 123 and 183 s", "the SYN is sent for at least 3 minutes", "and the open is given up 243 s after the first SYN, as connect_timeout". A forged unacceptable ACK brings only the first retransmission forward (`Tcp::processSynSent`): `test_tcp_active_open.cpp :: testAForgedAnswerToEverySynLeavesItsThreeMinutes` - "the SYN is sent for at least 3 minutes whatever a forger answers". The SYN|ACK of a handshake in the backlog is resent on the same count (`Tcp::retransmitHalfOpen`): `test_tcp_active_open.cpp :: testAnUnansweredSynAckIsGivenUpLikeAnUnansweredSyn` - "a SYN|ACK nobody acknowledges leaves at 0, 1, 3, 7, 15, 31, 63, 123 and 183 s", "and the half-open is given up 243 s after the first, with a reset". A deadline of the caller's own ends an open sooner (`connect(..., timeout)`; `TcpClient` 10 s by default), as section 3.8.3 lets the application. |
| **Keep-alive** | | | | |
| MAY-5 | MAY (table: SHOULD) | Keep-alives may be included | tested | `test_net_security.cpp :: everyCheck` - "every idle connection is probed once the idle time passes", "connections to a peer that stopped answering are given up on". Code: `Tcp::keepalive`, `Tcp.hpp`. |
| MUST-24 | MUST | The application can turn keep-alives on or off for each connection | not implemented | One compile-time trait for the whole stack: `tcpKeepaliveIdle` (0 = off), `Tcp.hpp`. `TcpStream` has no switch. Docs, `NetTraits.md`: "`0` disables keepalive, and with it the only mechanism that reclaims a slot from a peer that vanished." |
| MUST-25 | MUST | Keep-alives default to off | not implemented | Default on: `tcpKeepaliveIdle{30 * 1000}`, `NetTraits.hpp`. Stated in [Tcp](Tcp.md), Known limitations. `NetTraits.md` and `Security.md` give the value. |
| MUST-26 | MUST | Sent only when no data is outstanding and nothing was received within the interval | tested | No data outstanding: `test_tcp_active_open.cpp :: testKeepaliveDoesNotProbeWhileDataIsInFlight` - "no keepalive probe is sent while data is unacknowledged". Nothing received: `test_tcp_requirements.cpp :: testWhenAKeepAliveGoesOut` - "nothing until seven seconds after the last segment that was received", "then a probe"; a segment the connection does not take is nothing received: `test_tcp_requirements.cpp :: testOnlyASegmentTakenKeepsTheKeepaliveQuiet` - "refused segments do not hold the probe back: beyond the window, acknowledging the unsent", "nor one at RCV.NXT without the ACK bit, dropped past the first step"; an active open's interval starts at the SYN-ACK: `test_tcp_active_open.cpp :: testTheKeepaliveCountsFromALateSynAck` - "no keepalive until tcpKeepaliveIdle after the SYN-ACK, the peer's first word". |
| MUST-27 | MUST | The interval is configurable | tested | Compile-time traits: `tcpKeepaliveIdle`, `tcpKeepaliveInterval`, `tcpKeepaliveProbes`. `test_tcp_requirements.cpp :: testWhenAKeepAliveGoesOut` - "the next one not before two seconds", "three in all" (a stack with other values than the defaults). |
| MUST-28 | MUST | The interval defaults to no less than two hours | not implemented | 30 s (`NetTraits.hpp`). Stated in [Tcp](Tcp.md), Known limitations. |
| MUST-29 | MUST NOT | No single unanswered probe is taken as a dead connection | tested | `test_tcp_active_open.cpp :: testOneUnansweredKeepaliveProbeIsNotTheEnd` - "nobody answered it: a second probe one interval later, and the connection is still there", "tcpKeepaliveProbes probes in all, and after the last one it is still open", "one interval after the last probe it is given up, and no probe more is sent". A mutant that gives up after one unanswered probe is killed (the checks of `test_net_security.cpp` passed it). |
| SHLD-12 | SHOULD | A keep-alive segment carries no data | tested | `test_tcp_active_open.cpp :: testOneUnansweredKeepaliveProbeIsNotTheEnd` - "then one probe: a segment from SND.NXT - 1 with no data". Code: `Tcp::sendKeepaliveProbe`. |
| MAY-6 | MAY | Configurable to send one garbage octet | not implemented | no such option; not stated in docs |
| **IP Options** | | | | |
| MUST-50 | MUST | IP options TCP does not understand are ignored | tested | At the IP layer, with a UDP payload (no option reaches a transport): `test_ip_options.cpp :: testHarmlessOptionsAreIgnored` - built message: the case text + ": delivered", e.g. the case "Record Route (7) of one empty slot"; corpus case `ipv4-router-alert-is-no-reason-to-drop`. Code: `Ipv4Header::screenOptions`, `Ipv4.hpp`. No test with a TCP segment. |
| MAY-10 | MAY (table: SHOULD) | The IP Timestamp option may be supported | not implemented | ignored. Docs, `Readiness.md`: "**IPv4 options are screened, not processed.** ... every other option is ignored; no option reaches a transport, and a recorded route is never reversed for a reply". |
| MAY-11 | MAY (table: SHOULD) | The IP Record Route option may be supported | not implemented | as MAY-10 |
| MUST-51 | MUST | An application can specify a source route on an active open | not implemented | Docs, `Security.md`: "An IPv4 datagram with a Loose or Strict Source Route option is dropped". `connect()` has no such parameter. |
| MUST-52 | MUST | ... which takes precedence over one received in a datagram | not implemented | as MUST-51 |
| MUST-53 | MUST | On a passive open the return route of a received source route is saved and used | not implemented | Source-routed datagrams are dropped before TCP: `Ipv4.hpp`; `test_ip_options.cpp :: testSourceRoutedDatagramsAreDropped` pins the drop. Docs as MUST-51. |
| SHLD-24 | SHOULD | A later source route overrides the earlier one | not implemented | as MUST-53 |
| **Receiving ICMP messages** | | | | |
| MUST-54 | MUST | An ICMP error from IP is acted on and directed to the connection that caused it | tested (in part) | Path-MTU reports and hard errors reach TCP: `test_icmp_path_mtu.cpp :: testAWellFormedReportReducesTheSegmentSize` - "a frag-needed report of MTU 576 sets the segment size to 536"; the right connection: `testAReportNamingNoConnectionOfOursDoesNothing` - "a report quoting a datagram to another host is ignored"; IPv6: `test_icmpv6.cpp :: testAWellFormedReportReducesTheSegmentSize` - "a Packet Too Big of MTU 1400 gives an MSS of 1340 (1400 - 60)". Hard errors: `test_icmp_hard_error.cpp :: testWhatIsNotBelieved` - "another port", "and the right one after all of them". Every other error stops in `icmpOnReceive` (`Icmp.hpp`) or the `default:` of `icmpv6OnReceive` (`Icmpv6.hpp`). Docs, `Icmp.md` Known limitations: "and Port or Protocol Unreachable for an open of TCP's" |
| SHLD-25 | SHOULD (table: MUST) | Soft errors (Destination Unreachable 0, 1, 5; Time Exceeded; Parameter Problem) are made available to the application | not implemented | They are dropped in the ICMP layer (`Icmp.hpp`, `Icmpv6.hpp`). Docs as MUST-54. |
| MUST-56 (Dest. Unreachable 0, 1, 5) | MUST NOT | A soft error does not abort the connection | tested | `test_icmp_path_mtu.cpp :: testAnIcmpErrorThatIsNoPathMtuReportLeavesTheConnectionAlone` - ": the connection it names is as it was" (Destination Unreachable codes 0, 1 and 5, Time Exceeded codes 0 and 1, Parameter Problem, each quoting the connection's own segment: state, segment size and SND.NXT as before, nothing sent). An open is left by the soft codes of both families: `test_icmp_hard_error.cpp :: testASoftErrorDoesNot` - " leaves it". |
| SHLD-26 | SHOULD | Hard errors (Destination Unreachable 2-4) abort the connection | tested (in part) | An open in SYN-SENT whose SYN the error quotes ends at once, as `refused` (IPv4 codes 2 and 3, ICMPv6 1 and 4): `test_icmp_hard_error.cpp :: testAHardErrorEndsAnOpen` - " ends it, as refused". An established connection is not aborted, on purpose (RFC 5927 section 5.2): `test_icmp_hard_error.cpp :: testAnEstablishedConnectionIsNotTouched` - "is as it was". Code 4 lowers the MSS instead (RFC 1191). Stated in [Tcp](Tcp.md). |
| MUST-55 | MUST | Source Quench is silently discarded | tested | `test_icmp_path_mtu.cpp :: testAnIcmpErrorThatIsNoPathMtuReportLeavesTheConnectionAlone` - ": the connection it names is as it was" (Source Quench quoting the connection's own segment, also with the code of Fragmentation Needed). It is not read: `icmpOnReceive` takes echo requests and Fragmentation Needed only. |
| MUST-56 (Time Exceeded) | MUST NOT | ... does not abort the connection | tested | `test_icmp_path_mtu.cpp :: testAnIcmpErrorThatIsNoPathMtuReportLeavesTheConnectionAlone` - ": the connection it names is as it was" (Destination Unreachable codes 0, 1 and 5, Time Exceeded codes 0 and 1, Parameter Problem, each quoting the connection's own segment: state, segment size and SND.NXT as before, nothing sent). ICMPv6's soft errors have no such test. |
| MUST-56 (Parameter Problem) | MUST NOT | ... does not abort the connection | tested | `test_icmp_path_mtu.cpp :: testAnIcmpErrorThatIsNoPathMtuReportLeavesTheConnectionAlone` - ": the connection it names is as it was" (Destination Unreachable codes 0, 1 and 5, Time Exceeded codes 0 and 1, Parameter Problem, each quoting the connection's own segment: state, segment size and SND.NXT as before, nothing sent). ICMPv6's soft errors have no such test. |
| **Address Validation** | | | | |
| MUST-46 | MUST | A local OPEN to an invalid remote address is rejected | tested | `test_tcp_active_open.cpp :: testAnOpenToAnAddressThatIsNoHostIsRefused` - " is refused: no connection, no SYN" (the limited and the subnet's broadcast address, a group, the unspecified and a loopback address, this host's own, an IPv6 group, `::`), "control: an open to a host's address sends its SYN". Code: `L3::mayBePeer`, asked by `Tcp::connect` before it takes a connection. Four mutants. |
| MUST-63 | MUST | An incoming SYN with an invalid source address is ignored (by TCP or IP) | tested | By the IP layer: `test_net_security.cpp :: everyCheck` - "a packet sourced from 127.0.0.0/8 is dropped", "a packet with a multicast source address is dropped", "a packet sourced from our own address is dropped", "a packet sourced from the subnet's broadcast address is dropped, and counted" (RFC 1122 section 3.2.1.3; not on a 31-bit subnet: "on a 31-bit subnet the other address is a host: its packet is taken"). The unspecified address, taken by the IP layer only to the limited broadcast or a group, which TCP refuses: `test_ip_refusals.cpp :: testNothingComesFromTheUnspecifiedIpv4Address` - "a datagram from 0.0.0.0 to our address: a martian", `testNothingComesFromTheUnspecifiedIpv6Address` - "a datagram from :: to our address: a martian"; `test_tcp_discards.cpp :: testASynThatIsNotBetweenTwoHostsIsDiscarded` - ": no answer, no handshake", "and dropped by the IP layer as a martian, once" (a SYN from 0.0.0.0, from `::`). Code: `Ipv4Layer::plausibleSource`, `Ipv4Layer::fromNowhereAllowed`, `Ipv6Layer::receive`. |
| MUST-57 | MUST | A SYN to a broadcast or multicast address is silently discarded | tested | `test_tcp_discards.cpp :: testASynThatIsNotBetweenTwoHostsIsDiscarded` - ": no answer, no handshake" (a SYN to the limited broadcast address, to the subnet's, to a group of either family), "and counted as that, once". Code: `Tcp::onSegment`, `isOurUnicast`. A mutant that takes the check out is killed. |
| **TCP/ALP interface** | | | | |
| MUST-47 | MUST | There is a mechanism to report soft errors to the application (ICMP error, excessive retransmissions, urgent pointer advance) | not implemented | `TcpStream` reports the end of a connection only (`closed()`, `aborted()`, `reason()`, `Handles.hpp`). `sendDebug()` exposes `rto` and `recovery` for polling; none of the three conditions is reported. Stated in [Tcp](Tcp.md), Known limitations. |
| SHLD-20 | SHOULD | The application can disable the error report routine | not applicable | There is no error report routine (MUST-47). |
| MUST-48 | MUST | The application can specify the Diffserv field of a connection's segments | not implemented | Docs, `Ipv4.md` Known limitations: "No DSCP/ECN support — the field is written as zero"; `Ipv6.md`: "No flow label and no traffic class support — both are written as zero." Code: `Ipv4.hpp`, `Ipv6.hpp`. |
| SHLD-22 | SHOULD | The Diffserv value is passed unchanged to IP | not implemented | as MUST-48: there is no value to pass |
| SHLD-21 | SHOULD | The application can change the Diffserv field during the connection | not implemented | as MUST-48 |
| SHLD-23 | SHOULD NOT | An application should generally not change the Diffserv field during a connection | not applicable | A rule for applications; checked: no interface to change it. |
| MAY-9 | MAY | The most recently received Diffserv field may be passed up | not implemented | `L4In` carries no such field to TCP; not stated beyond the docs of MUST-48 |
| MAY-14 | MAY | A FLUSH call may be implemented | not implemented | no such call in `TcpConnection` / `TcpStream`; not stated in docs |
| MUST-43 | MUST | OPEN supports the optional local IP address parameter | not implemented | `Tcp::connect(ipAddr, port, now, which, timeout)` (`Tcp.hpp`) and `listen(port, which)` () have none; `connect` takes `host().sourceFor(ipAddr)` (). A passive open binds to the address the SYN came to (tested, MUST-45). Stated in [Tcp](Tcp.md), Known limitations. |
| **RFC 5961** | | | | |
| MAY-12 | MAY | The data injection protection of RFC 5961 section 5 may be included | tested | `test_tcp_discards.cpp :: testASegmentWithAnUnacceptableAckIsDroppedWithAllItCarries` - "data behind an acknowledgement of what was never sent is not taken", "nor is data behind an acknowledgement from long ago"; the range's lower edge is MAX.SND.WND: `test_tcp_discards.cpp :: testAnAcknowledgementWithinTheLargestWindowIsAcceptable` - "its data is taken: the acknowledgement lies within the largest window the peer offered"; and before it the segment's sequence number (RFC 9293 section 3.10.7.4, first step): `test_tcp_discards.cpp :: testASegmentOutsideTheWindowLeavesTheSendSideAlone` - "acknowledging all that was sent: SND.UNA and the send window stay"; a timestamp of such a segment is not kept: `test_tcp_options.cpp :: everyCheck` - "neither sets TS.Recent"; a segment without the ACK bit is dropped (the fifth step): `test_tcp_discards.cpp :: testFlagsNoStateAcceptsAreCounted` - "data and a FIN at RCV.NXT without the ACK bit: dropped, counted as such", and `test_tcp_options.cpp :: everyCheck` - "nor is its TSval TS.Recent"; RST and SYN: `test_net_security.cpp :: everyCheck` - "an in-window RST earns a challenge ACK", "a SYN on an established connection earns a challenge ACK"; a reset also at the right edge of the right-most SACK block, as Linux has it (see Unsure): `test_tcp_reset_at_sack_edge.cpp :: testTheRightEdgeOfAFullWindow` - "a reset at the right edge, the block's end, resets the connection", "a reset one octet short of the right edge is challenged", and only with SACK agreed: `test_tcp_reset_at_sack_edge.cpp :: testNoSackNoEdge` - "a reset at the parked data's end is challenged"; their throttle (RFC 5961 section 7), one answer a connection each `tcpOutOfWindowAckInterval`: `test_tcp_side_channel.cpp :: testOneAnswerAConnectionEachInterval` - "a reset in the window: challenged", "499 ms after the challenge: not yet", "500 ms on: a SYN is challenged", "a reset in the other connection's window in the same instant: challenged"; and a handshake's in the backlog, one time for its challenge and its answer to a segment outside its window: `test_tcp_discards.cpp :: testAHandshakeAnswersOnceAnIntervalOutsideItsWindow` - "the answer outside the window spent the challenge's time", "the challenge spent the answer's time"; never a budget the connections share (CVE-2016-5696), one attack for each kind: `test_tcp_side_channel.cpp :: testAResetInTheWindowTellsNothing` - "each of the attacker's connections is answered once whether its guess hit or not", likewise `testASynTellsNothingOfTheFourTuple`, `testABadAcknowledgementTellsNothingOfTheWindow`, `testATimestampBelowTsRecentTellsNothing`. See Unsure. |
| **ECN** | | | | |
| SHLD-8 | SHOULD | ECN (RFC 3168) is implemented | not implemented | No ECE/CWR in `Tcp*.hpp`. Docs, `Ipv4.md` Known limitations: "No DSCP/ECN support — the field is written as zero" `Tcp.md` does not list it. |
| **Alternative congestion control** | | | | |
| MAY-18 | MAY | Alternative, conformant congestion control algorithms may be implemented | not implemented | One algorithm: RFC 5681 with NewReno (`Tcp::onAckAdvanced`). RFC 6675 SACK recovery and the optional RFC 8985 loss probe change loss recovery, not the congestion controller. |

## The RFC body, section by section

Appendix B names a requirement only where the RFC says MUST, SHOULD or MAY; the event processing
of section 3.10.7.4 is pseudo-code in lowercase, and a deviation there passes the table above
unseen (zero-window probing was `tested` there when a probe behind RCV.NXT went unanswered). This
table walks the body: a row for each rule of a section, by an identifier of its own,
`9293-<section>-<name>`. Its level is the RFC's word, or `algorithm` for a step of the
pseudo-code. A `tested` row has, besides its test, a mutant in `test/net/mutants` whose name
begins with the row's identifier: the rule broken, the test fails (`tools/net_mutate.py` runs
it; `net_check_conformance.py` checks that one exists and applies). Section 3.10.7.4 first; the
other sections are to come.

| ReqID | level | requirement (RFC body) | status | evidence |
|---|---|---|---|---|
| **3.10.7.4, first: the sequence number** | | | | |
| 9293-3.10.7.4-acc | algorithm | First, check sequence number: the acceptability test of table 6 before anything of the segment is used | tested | `test_tcp_discards.cpp :: testADuplicateAndASegmentBeyondTheWindowAreCounted` - "a segment that begins beyond the window: out of window" |
| 9293-3.10.7.4-acc-0 | algorithm | Table 6, length 0, window 0: SEG.SEQ = RCV.NXT | tested | `test_tcp_discards.cpp :: testAZeroWindowStillTakesValidAcknowledgements` - "an acknowledgement at RCV.NXT is acceptable". A keepalive one behind RCV.NXT is refused and answered, as when the window is open (`acceptability`, `Tcp.hpp`). |
| 9293-3.10.7.4-acc-1 | algorithm | Table 6, length 0, window > 0: RCV.NXT =< SEG.SEQ < RCV.NXT+RCV.WND | tested | `test_tcp_discards.cpp :: testASegmentOutsideTheWindowLeavesTheSendSideAlone` - "an acknowledgement one past the right edge of the window". One more is taken than the table says: an empty segment AT RCV.NXT+RCV.WND, as BSD and Linux take it (`acceptability`, `Tcp.hpp`: the acknowledgements of a sender that filled the window come from there). |
| 9293-3.10.7.4-acc-2 | algorithm | Table 6, length > 0, window 0: not acceptable | tested | `test_tcp_discards.cpp :: testAZeroWindowStillTakesValidAcknowledgements` - "counted as data beyond the window" |
| 9293-3.10.7.4-acc-3 | algorithm | Table 6, length > 0, window > 0: the first or the last octet in the window | tested | `test_tcp_discards.cpp :: testASegmentOutsideTheWindowLeavesTheSendSideAlone` - "data at the right edge of the window" |
| 9293-3.10.7.4-straddle | algorithm | If a segment's contents straddle the boundary between old and new, only the new parts are processed | tested | `test_tcp_discards.cpp :: testADuplicateAndASegmentBeyondTheWindowAreCounted` - "a segment that begins in what was received" |
| 9293-3.10.7.4-zero-allowance | SHOULD | With RCV.WND zero, special allowance should be made to accept valid ACKs, URGs, and RSTs | tested (in part) | ACKs: `test_tcp_discards.cpp :: testAZeroWindowStillTakesValidAcknowledgements` - "a probe of one octet at RCV.NXT"; RSTs: `test_tcp_active_open.cpp :: testAResetIsObeyedWhenTheReceiveWindowIsShut` - "a reset at RCV.NXT is obeyed although the window is shut". URG is not honoured (MUST-30). |
| 9293-3.10.7.4-refuse-ack | SHOULD | If an incoming segment is not acceptable, an acknowledgment should be sent in reply (unless the RST bit is set) | tested | `test_tcp_discards.cpp :: testASegmentOutsideTheWindowLeavesTheSendSideAlone` - "data all received before, ending before RCV.NXT" (its check: answered with one ACK at RCV.NXT) |
| 9293-3.10.7.4-refuse-drop | algorithm | After sending the acknowledgment, drop the unacceptable segment and return | tested | `test_tcp_discards.cpp :: testASegmentOutsideTheWindowLeavesTheSendSideAlone` - "data all received before, ending before RCV.NXT" (its check: SND.UNA and the send window stay where they were) |
| **3.10.7.4, second: the RST bit (RFC 5961 section 3)** | | | | |
| 9293-3.10.7.4-rst-1 | algorithm | A RST outside the current receive window: silently drop the segment | tested | `test_tcp_reset_at_sack_edge.cpp :: testTheRightEdgeOfAFullWindow` - "a reset one octet past the right edge is ignored" |
| 9293-3.10.7.4-rst-2 | MUST | A RST exactly at RCV.NXT: reset the connection | tested | `test_tcp_reset_at_sack_edge.cpp :: testTheRightEdgeOfTheWindow` - "a reset at RCV.NXT resets the connection"; `test_tcp_active_open.cpp :: testAResetIsObeyedWhenTheReceiveWindowIsShut` - "a reset at RCV.NXT is obeyed although the window is shut" |
| 9293-3.10.7.4-rst-3 | MUST | A RST in the window, not at RCV.NXT: a challenge ACK, and the segment dropped | tested | `test_tcp_reset_at_sack_edge.cpp :: testTheEdgeOfTheOnlyBlock` - "a reset one octet short of the block's end is challenged". While SACK is on, a reset at the end of the highest block received is obeyed too (`Tcp.md`, Known limitations: the peer's RCV.NXT may be there). |
| **3.10.7.4, fourth: the SYN bit** | | | | |
| 9293-3.10.7.4-syn | MUST | A SYN in a synchronized state: a challenge ACK, the segment dropped (RFC 5961) | tested | `test_tcp_active_open.cpp :: testASynAloneInTheSynReceivedOfASimultaneousOpenIsChallenged` - "a SYN at another ISS: answered" |
| **3.10.7.4, fifth: the ACK field** | | | | |
| 9293-3.10.7.4-ack-off | algorithm | If the ACK bit is off, drop the segment and return | tested | `test_tcp_discards.cpp :: testFlagsNoStateAcceptsAreCounted` - "data and a FIN at RCV.NXT without the ACK bit: dropped" |
| 9293-3.10.7.4-ack-range | MUST | With RFC 5961: an ACK is acceptable only in (SND.UNA - MAX.SND.WND) =< SEG.ACK =< SND.NXT; others discarded and an ACK sent | tested | `test_tcp_discards.cpp :: testAnAcknowledgementWithinTheLargestWindowIsAcceptable` - "its data is taken: the acknowledgement lies within the largest" |
| 9293-3.10.7.4-ack-ahead | algorithm | If the ACK acks something not yet sent (SEG.ACK > SND.NXT), then send an ACK, drop the segment, and return | tested | `test_tcp_discards.cpp :: testASegmentWithAnUnacceptableAckIsDroppedWithAllItCarries` - "data behind an acknowledgement of what was never sent is not" |
| 9293-3.10.7.4-ack-wnd | SHOULD | If SND.UNA =< SEG.ACK =< SND.NXT, the send window should be updated - if SND.WL1 < SEG.SEQ, or SND.WL1 = SEG.SEQ and SND.WL2 =< SEG.ACK | tested | `test_tcp_requirements.cpp :: testOnlyANewerSegmentMovesTheWindow` - "the data behind it, arriving late, does not open it again"; `test_tcp_requirements.cpp :: testTheRightEdgeStaysWhereThePeerPutIt`. An acknowledgement that moves SND.UNA is taken for its window whatever SND.WL1 says, as Linux (tcp_input.c, tcp_may_update_window): SND.WND is an offset from SND.UNA. |
| 9293-3.10.7.4-ack-form | algorithm | The acknowledgement sent: <SEQ=SND.NXT><ACK=RCV.NXT><CTL=ACK> | tested | `test_tcp_requirements.cpp :: testAnAcknowledgementAloneIsNumberedWhereThePeerTakesIt` - "its acknowledgement is numbered past what was sent". After a retransmission timeout has moved SND.NXT back, an acknowledgement alone is numbered at the highest octet sent, not at SND.NXT: the peer, whose RCV.NXT may be past SND.NXT, takes it (table 6). Linux never moves snd_nxt back and numbers it there (tcp_output.c, tcp_acceptable_seq). |
| **3.10.7.4, fifth and eighth: LAST-ACK, TIME-WAIT and the FIN** | | | | |
| 9293-3.10.7.4-last-ack | algorithm | LAST-ACK: our FIN acknowledged - delete the TCB, enter the CLOSED state, and return | tested | `test_tcp_discards.cpp :: testTheAcknowledgementOfOurFinInLastAckEndsTheSegment` - "the connection is over", "nothing is sent for it any more" |
| 9293-3.10.7.4-time-wait | algorithm | TIME-WAIT: the only thing that can arrive is a retransmission of the remote FIN; acknowledge it, and restart the 2 MSL timeout | tested | `test_tcp_active_open.cpp :: testTimeWaitAnswersWhatIsNotAcceptable` - "a keepalive behind RCV.NXT is answered with an ACK", "TIME-WAIT stays, its timer as it was", "the peer's FIN again is acknowledged", "and restarts the 2 MSL timer". A segment refused there is answered like in any state (first step), and only the FIN restarts the timer. |
| 9293-3.10.7.4-fin-remain | algorithm | CLOSE-WAIT, CLOSING, LAST-ACK: a FIN again - remain in the state | tested | `test_tcp_discards.cpp :: testASecondFinIsNotTaken` - "a FIN at 1002 moves RCV.NXT no further, and the state stays" |

## Gaps

### MUST and MUST NOT that are not implemented

Each is said on the page of the component that leaves it out, with its identifier - the check
requires that:

- **MUST-30, MUST-62, MUST-31, MUST-32, MUST-33** (urgent data): nothing reads or writes an urgent pointer.
  [Tcp](Tcp.md), Known limitations.
- **MUST-13** (TIME-WAIT of 2 x MSL): 10 s, and a released connection gives its slot up earlier. [Tcp](Tcp.md).
- **MUST-37** (a window may stay zero for as long as the probes are acknowledged): `tcpUserTimeout` ends such a
  connection; `testAPeerThatNeverLetsUsDeliverIsGivenUpOn` asserts that it does. [Tcp](Tcp.md).
- **MUST-21** (R2 for one connection): the limits are the stack's traits. [Tcp](Tcp.md).
- **MUST-24, MUST-25, MUST-28** (keep-alive for one connection, off by default, two hours by default): one trait,
  on, 30 s. [Tcp](Tcp.md).
- **MUST-47, MUST-43** (reports of soft errors; a local address for an open): [Tcp](Tcp.md).
- **MUST-51, MUST-52, MUST-53** (source routes): source-routed datagrams are dropped. [Security](Security.md).
- **MUST-48** (Diffserv): the field is always 0. [Ipv4](Ipv4.md).

### MUST and MUST NOT implemented without a test that would fail (or tested in part)

- In part: **MUST-39** (a segment sent for another reason advertises the ring's free space as it is), **MUST-54** (path-MTU
  reports and the hard errors of an open only), **MUST-59** (see the judgement calls).

### SHOULD and SHOULD NOT that are not implemented

- **SHLD-8** (ECN): nothing of RFC 3168 is there.
- **SHLD-9** (tell the application at R1): only the neighbour cache is told.
- **SHLD-21, SHLD-22** (Diffserv changeable, passed unchanged): no Diffserv interface.
- **SHLD-24** (a later source route overrides): no source routes.
- **SHLD-25** (soft ICMP errors to the application): they are not read. **SHLD-26** (hard ICMP errors abort) holds for an
  open only.

## Judgement calls

- **MUST-38 (the sender's SWS avoidance).** Section 3.8.6.2.1 demands an algorithm and recommends its rules. Kept are
  rules (1) and (2) and rule (4), the override timeout, with 200 ms. The departure is in rule (3): a segment cut short
  by the window goes from half a segment on, whatever is in flight, instead of from half of Max(SND.WND) on and with
  nothing in flight. Max(SND.WND) stands for the peer's buffer, and the section itself says that the receiver may
  reduce that at any time: a peer that offers 65535 octets in its handshake and has 1000 is then sent one segment in
  every timeout, 4,950 octets a second in a simulation where it gets 500,000 here. And waiting for the flight leaves a
  part of a small window unused: with 4096 octets and an acknowledgement for every two full segments 1,460,000 octets a
  second instead of 1,754,000. What the section is for is kept: no segment of less than half a full one leaves before
  the timeout while the window is what cuts it. The largest window counts where the peer never offered a whole segment.

  Half a segment is not asked for where there cannot be one. In a window of one full segment and not two it is half of
  what fits behind the first: held there, a window of 2000 octets is one full segment in flight and a rest that waits,
  and a peer that delays the acknowledgement of one segment sets the pace, 34,821 octets a second instead of 1,000,000.
  (Linux cuts segments of half the largest window instead, tcp_bound_to_half_wnd. Halves of the present window shut the
  window of a slow Linux reader with a buffer of 4 KiB ten times as often and more, and it got 11 % less.)

  Its worst case is a peer that falls below half a segment for good after it offered more: with 500 octets it gets one
  segment in every override timeout, 2,250 octets a second (as section 3.8.6.2.1's own rules give it). Such a window
  looks the same as that of a slow reader with a large buffer, which opens it by crumbs, and only how long it stays
  there tells the two apart: that is what the timeout waits for, and it is not remembered. An estimate that remembers it
  served this peer and cost three more fields for each connection and a second rule for when it goes down. A peer that
  never offered more than such a window is not held. `test_tcp_window_sizing.cpp :: whatAPeerGets`, "the cost".
- **MUST-39 (the receiver's).** Section 3.8.6.2.2 speaks of the right edge itself: "keep RCV.NXT+RCV.WND fixed until" it
  can move by min(half the buffer, one MSS), "even if data is received from the network in small segments". Here an
  update of its own waits for a step, and a segment sent for another reason tells the ring's free space as it is
  (`Tcp::offeredWindow`): in part, and on purpose. The rule as written stands still for good where an application reads
  no more before a message is whole: of a full queue of 4096 octets it has read a header of 1000 and waits for a body of
  3500, the 1000 octets of room are no step, and every probe is answered with a shut window
  (`test_tcp_requirements.cpp :: testTheRestOfAMessageGetsItsRoom`). Simulated with the rule in, 239 of 3992 runs over
  pairs of header and body and queues of 2048 to 8192 octets never got the body, and requests of 3000 octets into 4096
  (`test_tcp_ring_peers`) moved nothing; without it none stood still, the slowest had its body after 0.4 s. The price
  is small steps of the edge on segments with data: a peer that sends into every one of them at once answers a slow
  reader with small segments. A sender's own avoidance (MUST-38) prevents that, this stack's included.
- **MUST-59 (process all queued segments before sending an ACK).** The engine has no queue of received segments:
  `onSegment` is called per frame and may send an ACK inside the driver's receive batch (every 2 x MSS). Only the
  out-of-order cache is "queued segments", and that is drained before the ACK. Whether the per-frame design
  satisfies the sentence is not decided by the text; there is no batch boundary in `Tcp.hpp`.
- **MAY-12 (RFC 5961 section 5).** The range is the RFC's, SND.UNA - MAX.SND.WND =< SEG.ACK =< SND.NXT
  (`Tcp::acknowledgesTheUnacceptable`, MAX.SND.WND kept as `sndWndMax`). Linux deviates from it, and this stack
  does not follow: its tcp_ack (net/ipv4/tcp_input.c, v6.12) takes min(max_window, bytes_acked) for MAX.SND.WND
  ("do not accept ACK for bytes we never sent"), so a connection that has had little or nothing acknowledged yet
  answers an acknowledgement below SND.UNA with a challenge ACK where this stack takes it as an old one. The range
  is asked after the first step of RFC 9293 section 3.10.7.4: a segment outside the receive window is answered
  and dropped before its acknowledgement is read. The left edge of that test is not quite table 6's: a segment
  that ends at RCV.WUP or after it (SEG.SEQ +
  SEG.LEN, its FIN counted; RCV.WUP is RCV.NXT as the last acknowledgement sent had it, `rcvWup`) is taken for its
  acknowledgement, its window and its FIN, what it repeats trimmed and acknowledged at once - Linux's form
  (tcp_sequence drops one that ends before its rcv_wup), and what BSD's tcp_do_segment does with a duplicate
  (TF_ACKNOW). Duplicate acknowledgements the peer sent before our acknowledgement of its newer data reached it end
  there, and are counted (`test_tcp_requirements.cpp :: testDuplicatesOvertakenByThePeersDataStillCount` - "with
  SACK: the three duplicates behind it start the fast retransmit"). Table 6 refuses such a segment whole: the acknowledgement on a retransmission that ends at RCV.NXT was
  lost with it, and the peer's FIN sent again in a simultaneous close, which acknowledges ours, left CLOSING to our
  FIN's retransmission timer (`test_tcp_active_open.cpp :: testAFinSentAgainThatAcknowledgesOursEndsClosing` - "the
  peer's FIN again, acknowledging ours: TIME_WAIT at once"). Its right edge is one further than the table's for a
  segment without data, as in BSD and Linux: such a segment at RCV.NXT + RCV.WND - a sender's acknowledgement after
  its data filled the window - is acceptable. And the answer to a segment that is not, without data or FIN (or with a
  SYN), is one a connection every 500 ms, as Linux's tcp_oow_rate_limited, and one a handshake in the backlog, as its
  tcp_check_req (`test_tcp_discards.cpp :: testAHandshakeAnswersOnceAnIntervalOutsideItsWindow` - "another in the
  same instant: not answered", "500 ms after it: answered"): the RFC's "should be sent" says nothing of a limit.
- **RFC 5961 section 3.2 (the reset at the right edge of the right-most SACK block).** The section resets at RCV.NXT
  alone and challenges every other number in the window. The stack resets also at the right edge of the right-most
  SACK block while SACK is agreed and the first step takes the reset there (RCV.NXT + RCV.WND at most), as Linux's
  tcp_validate_incoming ("RFC 5961 3.2 (extend to match against (RCV.NXT - 1) after a FIN and SACK too if
  available)"): a sender that gives up numbers its reset at the highest it sent, which behind a hole its peer has
  SACKed everything else of is that edge - out of room, the right edge of the window, where the reset was dropped and
  the receiving side stayed open until its own retransmission limit. Blocks counted: every one parked beyond RCV.NXT
  (Linux keeps four, the newest); a FIN kept with a block counts, as it does in Linux's end_seq, so a peer that
  closed and gave up resets one past its FIN (`test_tcp_reset_at_sack_edge.cpp ::
  testTheEdgeOfABlockThatEndsWithTheFin` - "a reset one past the FIN, the peer's SND.NXT, resets the connection",
  "a reset at the FIN's own number is challenged"). Linux's other extension, RCV.NXT - 1 after a FIN in CLOSE-WAIT, LAST-ACK and
  CLOSING (tcp_reset_check), is not taken: such a reset lies behind RCV.NXT and is dropped. Nor is Linux's answer to
  a reset at RCV.NXT + RCV.WND that is no SACK edge: its tcp_sequence lets a segment without octets through there
  and the reset draws a challenge ACK; here it lies outside the window of section 3.2 and is dropped. A blind sender
  has a second exact number to hit while out-of-order data is held ([Security](Security.md)).
- **RFC 5961 sections 3.2 and 4.2 in SYN-RECEIVED (a handshake in the backlog).** A reset is in a handshake's window
  up to RCV.NXT plus the window its SYN-ACK offered, that edge included for a reset that occupies no sequence number
  (no octet, FIN or SYN), as Linux's tcp_check_req asks tcp_in_window ("seq == e_win && seq == end_seq") before
  mainline challenges a reset not at rcv_nxt; section 3.2's RCV.NXT + RCV.WND bound leaves the edge out
  (`test_tcp_discards.cpp :: testAResetAtTheRightEdgeOfAHandshakesWindowIsChallenged` - "a reset at RCV.NXT + the
  window: challenged"). A SYN at another ISN, or one PAWS refuses against the first SYN's TSval (RFC 7323 section 5.3,
  as tcp_check_req's tcp_paws_reject), is answered with `<SEQ=ISS+1><ACK=RCV.NXT><CTL=ACK>` under the handshake's
  limit wherever it lies, section 4.2's challenge (`testASynAtAnotherIsnIsAcknowledged`,
  `testARepeatedSynWithAnOlderTimestampIsAcknowledged`). Section 4 speaks of synchronized states; RFC 9293 section
  3.10.7.4 returns a passive open's SYN-RECEIVED to LISTEN for a SYN in its window, and Linux resets the request there
  (embryonic_reset). Neither is taken: a blind SYN that hits the window ends no handshake here, and a peer that
  started over gets through by answering the ACK with a reset at RCV.NXT.
- **RFC 7323 section 5.3 in SYN-RECEIVED (a handshake in the backlog).** With `paws` on, every segment but a reset to a
  handshake is judged against its SYN's TSval, as Linux's tcp_check_req judges it (tcp_paws_reject on the request's
  ts_recent): one R1 refuses - the third step, octets, a FIN, a segment without the ACK bit - gets R1's ACK under the
  handshake's limit and establishes nothing (`test_tcp_discards.cpp :: testEverySegmentToAHandshakeIsJudgedByPaws` -
  "the third step: no connection, the handshake waits, its timer as it was"). A TS.Recent of 0 - a SYN or SYN-ACK with
  TSval 0 - judges nothing, which section 5.3 does not say; Linux's tcp_paws_check has it so for peers that stamp only
  what follows (`test_tcp_options.cpp :: everyCheck` - "and TS.Recent is its TSval, not the SYN's 0").
- **RFC 5961 sections 7 and 10 (the challenge ACK's throttle).** Section 7: "An implementation SHOULD include an ACK
  throttling mechanism", kept with "a timestamp and a counter", and "The values for both the time and number of ACKs
  SHOULD be tunable"; section 10 notes the reflector the challenges make - without amplification. The throttle is the
  connection's (and a handshake's in the backlog): one challenge ACK, or acknowledgement of an empty
  segment that is not acceptable, each `tcpOutOfWindowAckInterval`, its timestamp `outOfWindowAckAt` (a handshake's
  `answeredAt`), as Linux's tcp_send_challenge_ack asks __tcp_oow_rate_limited with the socket's last_oow_ack_time
  (tcp_reqsk_send_challenge_ack and tcp_check_req with the request's); the time is tunable, the
  number is one (Linux's). A budget for the whole
  stack - what the stack had, ten a second, PAWS rejects drawing on it too - is not added on top, though the section's
  wording suggests one: it is the side channel of CVE-2016-5696 (Cao et al., USENIX Security 2016), which an attacker
  with connections of its own reads by counting its own challenges after a forged segment; Linux's per-namespace
  tcp_challenge_ack_limit is INT_MAX by default since commit 79e3602caa6f for that reason. Section 10's bound is
  structural: one forged segment draws at most one frame, an acknowledgement without data, the stack at most
  (`tcpConnections` + `tcpBacklog`) of them an interval.
- **SND.WND and an acknowledgement that moves SND.UNA (RFC 9293 section 3.10.7.4).** The section sets SND.WND only
  from a segment newer than SND.WL1 and says "SND.WND is an offset from SND.UNA"; what an acknowledgement that moves
  SND.UNA but fails the SND.WL1/SND.WL2 test does to SND.WND it does not say. Left as it was, the right edge moved on by
  what was acknowledged. The stack takes the window from it, as Linux's tcp_may_update_window - it acknowledges more
  than the segment that set the window and was sent after it - where BSD's tcp_do_segment lowers SND.WND by what was
  acknowledged and keeps the older edge (`test_tcp_requirements.cpp :: testTheRightEdgeStaysWhereThePeerPutIt` -
  "SND.UNA + SND.WND is the edge the peer offered with it"). A duplicate acknowledgement behind it is counted, RFC 5681
  section 2 (e) (`test_tcp_requirements.cpp :: testDuplicatesBehindALateSegmentAreCounted` - "three duplicates with the
  window last advertised send the lost segment again"). The window is taken before what the acknowledgement sets off
  is sent - a repair went past the edge the peer offered with it - as Linux's tcp_ack takes it before
  tcp_fastretrans_alert (`test_tcp_requirements.cpp :: testARepairGoesIntoTheWindowOfItsAcknowledgement` - "and not
  past the edge it offers"); (e) is asked of the window as it was, so that a window update - the same acknowledgement
  with another window - stays no duplicate (`test_tcp_requirements.cpp :: testAWindowUpdateIsNoDuplicate` - "three
  window updates are no duplicates, and nothing is sent again").
- **The number of an acknowledgement sent alone (RFC 9293 section 3.10.7.4).** `<SEQ=SND.NXT><ACK=RCV.NXT><CTL=ACK>`,
  with SND.NXT the highest number sent: after a timeout the stack sends from SND.UNA and keeps that highest number
  apart (`sndMax`), and an acknowledgement alone carries it - BSD's snd_max - or SND.NXT while a shut window is probed,
  as BSD's tcp_output has it (`test_tcp_requirements.cpp :: testAnAcknowledgementAloneIsNumberedWhereThePeerTakesIt` -
  "its acknowledgement is numbered past what was sent, not at SND.NXT behind it", "while the shut window is probed,
  it is numbered at SND.NXT, not past the probe's octet"). The keepalive keeps SND.NXT - 1 (SHLD-12). The reset of
  an abort, `<SEQ=SND.NXT><CTL=RST>` (section 3.10.4), is numbered so too, as Linux's tcp_acceptable_seq numbers both
  (`test_tcp_requirements.cpp :: testAResetIsNumberedWhereThePeerTakesIt` - "its reset is numbered past what was
  sent, not at SND.NXT behind it").
- **An unacceptable ACK in SYN-SENT (RFC 9293 section 3.10.7.3).** "If SEG.ACK =< ISS or SEG.ACK > SND.NXT, send a
  reset (unless the RST bit is set ...) <SEQ=SEG.ACK><CTL=RST> and discard the segment": answered so, one reset a
  segment, drawn from the budget of the reset for no connection (`tcpResetRate`, as FreeBSD's tcp_dropwithreset
  takes each); the open goes on (`test_tcp_active_open.cpp :: testAnUnacceptableAckInSynSentIsAnsweredWithAReset` -
  "an unacceptable ACK in SYN-SENT draws one <SEQ=SEG.ACK><CTL=RST> (0)", "a flood of them draws the budget's
  resets, the rest counted as held back"). Dropped unanswered, a peer that still held an old connection on the
  four-tuple answered every SYN with it, and the open gave up (section 3.5.1, figure 9).
- **The initial window (RFC 5681 section 3.1).** `tcpInitialCwndSegments` is 4 whatever the SMSS; section 3.1 says
  3 segments for an SMSS above 1095 octets (MUST NOT be more) and 2 above 2190. Four segments are within RFC 6928's
  bound, min(10 * SMSS, max(2 * SMSS, 14600)) (section 2, equation (1)); Linux starts with ten (TCP_INIT_CWND,
  tcp_init_sock, net/ipv4/tcp.c, v6.12). The packetdrill script
  `test/net_live/packetdrill/shut-both-fin-after-queue.pkt` sees the four segments of 1200 octets.
- **MUST-13.** Counted as not implemented because the value and the early give-up both differ from the sentence;
  the mechanism itself (linger, re-ACK of a FIN, no RST in TIME-WAIT, reopen rules) is implemented and tested.
- **MUST-37 / SHLD-17.** With `tcpUserTimeout = 0` the code does what the RFC asks (probes never count against
  `tcpMaxRetries`); no test builds that configuration, so that claim is from reading `withinUserTimeout` only.
- **SHLD-3.** Conditional on MAY-1, which is not implemented for `close()`. It is applied to `release()` because
  that is where the application loses the ability to read.
- **MUST-3.** The corpus evidence rests on captured frames whose checksum does not verify because the capture host
  offloaded it; there is no hand-written "TCP segment with one bit flipped" case, and the corpus' corruption
  battery has a targeted mutation for the IPv4 header checksum but none for the TCP checksum
  (`test_frame_corpus.cpp`).
- **MUST-67 (IPv4)**: the check exists but is weak in the way stated in its row.

## See also

- [Tcp](Tcp.md) - the engine, and its own list of known limitations.
- [Testing](Testing.md) - the oracles and what each layer of tests proves.
- [Security](Security.md), [Readiness](Readiness.md) - the deliberate refusals (source routes, IP options).
