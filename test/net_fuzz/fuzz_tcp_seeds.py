#!/usr/bin/env python3
"""The hand-made seeds of fuzz_tcp and its shapes (board, dsack, frto, ring, ring_of_four, arena, service, staging,
queue): one script a shape the target's rules judge.

A merged corpus keeps what adds coverage, not what a rule needs: the replay in the test suite (ctest net_fuzz_tcp,
the seeds with -runs=0) only checks a rule on an input that reaches it. These scripts do, each in a few dozen
octets, so that a change which breaks one - "a probe behind RCV.NXT is not answered" - fails the replay in seconds
instead of waiting for a fuzz run to happen on it. The encoding is fuzz_tcp.cpp's (its head comment).

    test/net_fuzz/fuzz_tcp_seeds.py       # writes seeds/<target>/hand_* of the nine

make_seeds.sh merges into the seeds directory and keeps these files as they are. Python 3 standard library only.
"""
import pathlib

HERE = pathlib.Path(__file__).parent

# The start octet (fuzz_tcp.cpp, THE INPUT).
WE_OPEN, COMPLETE, SACK, TIMESTAMPS, WINDOW_SCALE = 0x01, 0x02, 0x04, 0x08, 0x10
# TCP flags.
FIN, SYN, RST, PSH, ACK = 0x01, 0x02, 0x04, 0x08, 0x10


def start(flags=COMPLETE, place=0, iss=0):
    """The connection the script begins with; `place`: where the peer's ISS lies (TcpPeerShift.hpp)."""
    return bytes([flags | place << 5, iss])


def offset(value):
    """A plain int8 offset from the anchor (the peer op's 0x40)."""
    assert -128 <= value <= 127
    return value & 0xFF


def peer(flags, seq=0, ack=0, window=0xFFFF, length=0, options=b"", kind=None, plain=True):
    """One peer segment: seq relative to RCV.NXT, ack to SND.NXT. `options` raw (selector = their length), or
    `kind` 0x80 + n with `options` the SACK blocks' octets; the timestamp the handshake agreed rides along."""
    assert flags < 0x40 and length < 0xE0
    if kind is None:
        kind = len(options)
    return bytes([flags | (0x40 if plain else 0), offset(seq) if plain else seq, offset(ack) if plain else ack,
                  window >> 8, window & 0xFF, length, kind]) + options + bytes(length)


# Raw options: a timestamp (RFC 7323 section 3.2) from before the handshake's.
OLDER = bytes([1, 1, 8, 10, 0xF0, 0, 0, 0, 0, 0, 0, 0])


def full_segment(flags=ACK | PSH, seq=0, ack=0, window=0xFFFF):
    """A segment of 1460 octets: the length code 0xFF."""
    return bytes([flags | 0x40, offset(seq), offset(ack), window >> 8, window & 0xFF, 0xFF, 0]) + bytes(1460)


def sized(octets, flags=ACK | PSH):
    """A segment of `octets` (a multiple of 46 from 0xE0 on) at RCV.NXT."""
    code = octets if octets < 0xE0 else 0xDF + octets // 46
    assert code < 0xE0 or (code - 0xDF) * 46 == octets
    return bytes([flags | 0x40, 0, 0, 0xFF, 0xFF, code, 0]) + bytes(min(octets, 1460))


def send(octets):
    return bytes([0xC0, octets >> 8, octets & 0xFF])


def receive(octets=0xFF):
    return bytes([0xC1, octets])


CLOSE, RELEASE, ACCEPT, REFUSE = bytes([0xC2]), bytes(
    [0xC3]), bytes([0xC5]), bytes([0xC7])


def second_peer(which, completes=True):
    """Another peer connects to the listener from its own port (0-7); `completes`: it acknowledges our SYN-ACK."""
    return bytes([0xC6, which | (8 if completes else 0)])


def wait(code):
    """Time passes: code < 200 milliseconds, < 240 (code - 190) * 100 ms, else (code - 230) * 2 s."""
    return bytes([0xC8, code])


# What a path-MTU report quotes (op 14, bits 0-1), and the MTUs it may name (bits 2-4: fuzz_tcp.cpp tooBigMtus).
UNA, LAST_SENT, NXT, BEFORE_UNA = 0, 1, 2, 3
MTUS = (0, 68, 296, 576, 1006, 1280, 1400, 9000)


def too_big(mtu, quoted=UNA):
    """A router reports a datagram of ours too big for `mtu` (RFC 1191 section 4), quoting `quoted`."""
    return bytes([0xCE, MTUS.index(mtu) << 2 | quoted])


def end(cooperative, peer_first=False):
    """The script ends (op 15): the peer cooperates in the ending, closing first or after us - or falls silent."""
    return bytes([0xCF, (1 if cooperative else 0) | (2 if peer_first else 0)])


# The other peers' actions of the shapes that share (fuzz_tcp.cpp, Crowd): the op's low four bits.
(MESSAGE, BULK, REPAIR, READ, ANSWER, WINDOW, FINISH, CLOSE_IT, RESET, PASSES, MILLISECONDS, ALL_READ, ALL_BULK,
 ALL_MESSAGE, TRAFFIC) = range(1, 16)
# How a peer connects (its first action of the first eight): its SYN's options, and what its third segment waits.
CROWD_TIMESTAMPS, CROWD_SACK, CROWD_SCALE, AFTER_1MS, AFTER_5MS, AFTER_30MS = 1, 2, 4, 8, 16, 24


def crowd(action, which=0, much=0):
    """One action of peer `which` (0-7); a peer that is not connected connects instead, `much` its options."""
    return bytes([0xD0 | action, which | much << 3])


def passes(count, milliseconds=10):
    """`count` service passes of the application (1-64), 10 ms or 1 ms apart."""
    return bytes([0xD0 | (PASSES if milliseconds == 10 else MILLISECONDS), count - 1])


def connected(*options):
    """Peers 0, 1, ... connect, each with its options."""
    return b"".join(crowd(MESSAGE, which, how) for which, how in enumerate(options))


def report(below, octets=16, window=0xFFFF):
    """A duplicate of an acknowledgement 100 octets short of SND.NXT, with one SACK block of `octets` that begins
    `below` octets below it: a report of what came twice (RFC 2883)."""
    return peer(ACK, ack=-100, window=window, kind=0xC0,
                options=bytes([below >> 8, below & 0xFF, octets // 8 - 1]))


def held(*blocks, ack):
    """An acknowledgement alone with SACK blocks: how far above SND.UNA each begins, and its octets."""
    return peer(ACK, ack=ack, kind=0x80 + len(blocks) - 1,
                options=b"".join(bytes([above >> 8, above & 0xFF, octets // 8 - 1]) for above, octets in blocks))


# A smoothed round trip of 24 ms, two segments, all but 120 octets acknowledged and two holes in those, sent again 6 ms
# on; and the second of them arrives.
TWO_HOLES = (send(100) + wait(190) + peer(ACK) + send(2920) + held((2824, 24), (2872, 24), ack=-120)
             + wait(6))
SECOND_ARRIVED = held((48, 24), ack=-120)


def window_of_1000(below):
    """Four reports towards an end that opened the connection and was never offered more than 1000 octets."""
    return start(WE_OPEN) + peer(SYN | ACK, seq=10, window=1000, options=bytes([4, 2, 1, 1])) + send(100) \
        + peer(ACK, window=1000) + send(100) + report(below, window=1000) * 4


# Duplicates that only answer what was sent twice are no loss (Tcp::answersACopy). A timeout that a delay caused sends a
# segment again; behind that repair its copies are answered by the acknowledgement of everything the timeout found.
REPAIRED = send(100) + wait(205) + peer(ACK) + send(100)
COPY_SEEDS = {
    "copies_answered_behind_a_repair": start() + REPAIRED + peer(ACK, ack=-100) * 5,
    "copies_answered_behind_a_repair_timestamps": start(COMPLETE | TIMESTAMPS) + REPAIRED + peer(ACK, ack=-100) * 5,
    "copies_answered_behind_a_repair_sack": start(COMPLETE | SACK) + REPAIRED + peer(ACK, ack=-100) * 5,
    # One segment further the acknowledgement covers more: duplicates of it are a loss (RFC 6582 section 3.2).
    "a_loss_two_segments_behind_a_repair": start() + REPAIRED + peer(ACK) + send(100) + peer(ACK, ack=-100) * 4,
    # Blocks below the acknowledgement: no loss. Further below than the largest window they are of nothing sent here,
    # and the duplicates count.
    "reports_of_copies": start(COMPLETE | SACK) + send(100) + peer(ACK) + send(100) + report(100, octets=96) * 5,
    "reports_within_the_window": window_of_1000(300),
    "reports_from_before_the_window": window_of_1000(60000),
}

# The driver's part in the shapes with a staging ring (fuzz_tcp.cpp, Staging).


def takes(frames, then_none=0):
    """The driver takes `frames` (0-7) from the ring, then none at the end of the next `then_none` steps."""
    return bytes([0xD0, frames | then_none << 3])


def refuses(frames=1):
    """The driver refuses the next `frames` (1-4) it is offered, though the ring has room."""
    return bytes([0xD8, frames - 1])


def chip_starts_again():
    """The driver starts its chip again: the frames in the ring are lost."""
    return bytes([0xD8, 0x80])


def we_connect(which=0):
    """The application opens one more connection, to a peer that never answers."""
    return bytes([0xDC, which])


def syns(first, last):
    """Peers `first` to `last` ask for a connection, a millisecond apart, and say no more."""
    return b"".join(second_peer(which, completes=False) + wait(1) for which in range(first, last + 1))


def taken(octets=100):
    """A segment the application reads at once, and the time after which its acknowledgement has to go."""
    return sized(octets) + receive() + wait(199)


# Six peers connect in one instant: a frame for each.
AT_ONCE = b"".join(second_peer(which) for which in range(6))

SEEDS = {
    # A zero-length segment one behind RCV.NXT: a keepalive. RFC 9293 section 3.10.7.4 has it acknowledged.
    "probe_behind_rcv_nxt": start() + peer(ACK, seq=-1),
    "probe_behind_rcv_nxt_timestamps": start(COMPLETE | TIMESTAMPS | SACK | WINDOW_SCALE, iss=7) + peer(ACK, seq=-1),
    "probe_behind_rcv_nxt_we_opened": start(WE_OPEN | COMPLETE, place=3) + peer(ACK, seq=-1),
    # Ten octets, then the same ten again: data wholly behind RCV.NXT, acknowledged at once.
    "data_again": start() + peer(ACK | PSH, length=10) + peer(ACK | PSH, seq=-10, length=10),
    # The window filled, then one octet into it: the zero-window probe, acknowledged with window 0.
    "zero_window_probe": start() + sized(200) * 5 + sized(24) + peer(ACK, length=1),
    # More than the window at RCV.NXT: what the queue takes is what RCV.NXT moves by.
    "more_than_the_window": start() + full_segment() + receive(),
    # 200 octets out and acknowledged with the window shut, then the peer's data from before that ACK, its own
    # acknowledgement 100 behind: within MAX.SND.WND, acceptable.
    "older_ack_after_the_window_shut": start() + send(200) + peer(ACK, window=0)
    + peer(ACK | PSH, ack=-100, length=10) + receive(),
    # An acknowledgement of data never sent: the data behind it is not taken.
    "ack_of_data_never_sent": start() + peer(ACK | PSH, ack=100, length=10) + receive(),
    # An octet parked one past RCV.NXT, then a FIN at RCV.NXT: the stream ends there, the octet is past it.
    "parked_octet_past_the_fin": start() + peer(ACK | PSH, seq=1, length=1) + peer(FIN | ACK) + receive(),
    # Five octets parked five past RCV.NXT, then the five before them with the FIN: the FIN in sequence, in the place
    # of the parked octets - the stream ends there, and what is parked lies behind it.
    "fin_on_the_segment_that_fills_the_hole": start() + peer(ACK | PSH, seq=5, length=5)
    + peer(FIN | ACK | PSH, length=5) + receive(),
    # A FIN, then a second one past it.
    "second_fin": start() + peer(ACK | PSH, length=5) + peer(FIN | ACK) + peer(FIN | ACK) + receive(),
    # Quiet for longer than the user timeout (the peer acknowledging the keepalives), then a send, and a SYN while
    # it waits for its acknowledgement: challenged, and nothing closes.
    "send_after_a_quiet_spell": start() + (wait(242) + peer(ACK)) * 6 + send(10) + peer(SYN),
    # A simultaneous open: the peer's SYN, then its SYN-ACK with five octets after its SYN.
    "data_on_a_simultaneous_synack": start(WE_OPEN) + peer(SYN, seq=10) + peer(SYN | ACK | PSH, seq=-1, length=5)
    + receive(),
    # RFC 5961: a reset exactly at RCV.NXT resets; one elsewhere in the window, and a SYN, are challenged.
    "reset_at_rcv_nxt": start() + peer(RST),
    "reset_in_the_window": start() + peer(RST, seq=5) + peer(ACK | PSH, length=3) + receive(),
    "syn_on_an_open_connection": start() + peer(SYN) + peer(SYN | ACK, seq=3),
    # Linux's addition to RFC 5961 (tcp_validate_incoming): a reset at the right edge of the right-most SACK block
    # resets as well. Five octets parked five past RCV.NXT: a reset one octet short of their end is challenged, one
    # at their end resets.
    "reset_at_the_right_edge_of_the_sack_block": start(COMPLETE | SACK) + peer(ACK | PSH, seq=5, length=5)
    + peer(RST, seq=9) + peer(RST, seq=10),
    # The same without SACK agreed: no block, no edge - challenged.
    "reset_at_the_end_of_parked_data_without_sack": start() + peer(ACK | PSH, seq=5, length=5) + peer(RST, seq=10)
    + peer(ACK | PSH, length=5) + receive(),
    # Two blocks, the nearer one newer: a reset at its end is challenged, one at the right-most block's end resets.
    "reset_at_the_end_of_the_further_block": start(COMPLETE | SACK) + peer(ACK | PSH, seq=40, length=5)
    + peer(ACK | PSH, seq=5, length=5) + peer(RST, seq=10) + peer(RST, seq=45),
    # Five octets parked five past RCV.NXT with the peer's FIN behind them (kept with the block): the FIN takes a
    # sequence number and Linux's block runs past it (end_seq). A reset at the FIN's own number is challenged, one
    # past it - the SND.NXT of a peer that closed and gave up - resets.
    "reset_one_past_a_parked_fin": start(COMPLETE | SACK) + peer(FIN | ACK | PSH, seq=5, length=5)
    + peer(RST, seq=10) + peer(RST, seq=11),
    # The window down to 24 octets, unread, and 14 parked up to its right edge: a reset there - the edge of the block
    # and of the window - resets.
    "reset_at_a_block_that_ends_at_the_window_edge": start(COMPLETE | SACK) + sized(200) * 5
    + peer(ACK | PSH, seq=10, length=14) + peer(RST, seq=24),
    # The same with 30 octets parked from 10 on, past the right edge at 24: a reset at their end lies outside the
    # window (Linux's tcp_sequence before the reset rule), and is dropped.
    "reset_at_a_block_past_the_window_edge": start(COMPLETE | SACK) + sized(200) * 5
    + peer(ACK | PSH, seq=10, length=30) + peer(RST, seq=40) + receive(),
    # Our stream: 3000 octets out, the peer acknowledging all but the last 104 and reporting those in a SACK block
    # (in fuzz_tcp's form: 2896 octets past SND.UNA, 13 eighths long).
    "send_and_sack": start(COMPLETE | SACK | TIMESTAMPS) + send(3000)
    + peer(ACK, ack=-104, kind=0x80,
           options=bytes([0x0B, 0x50, 12])) + wait(10) + receive(),
    # The link refuses frames, so the probe's answer cannot go - and is due once it takes them again.
    "probe_while_the_link_refuses": start() + REFUSE + peer(ACK, seq=-1) + REFUSE + peer(ACK, seq=-1),
    # We close, the peer's FIN comes: TIME-WAIT, then the timers run out.
    "close_into_time_wait": start() + send(20) + CLOSE + peer(ACK) + peer(FIN | ACK) + wait(250) + RELEASE,
    # RFC 9293 section 3.10.7.4, fifth: "if the ACK bit is off, drop the
    # segment and return" - ten octets at RCV.NXT with a timestamp and no ACK
    # bit, then a FIN alone without it: neither is taken.
    "data_without_ack": start(COMPLETE | TIMESTAMPS | SACK | WINDOW_SCALE, iss=7) + peer(PSH, length=10)
    + receive(),
    "fin_without_ack": start() + peer(FIN) + receive(),
    # The window filled, then one octet into it without the ACK bit: not
    # acceptable, answered with window 0.
    "zero_window_probe_without_ack": start() + sized(200) * 5 + sized(24) + peer(PSH, length=1),
    # The same with timestamps, once the acknowledgement of the window shut
    # is out (Last.ACK.sent at RCV.NXT) and the peer's clock has moved on:
    # the probe reaches Last.ACK.sent (RFC 7323 section 4.3) and is still
    # not acceptable - its TSval is not TS.Recent (section 5.3, R2 before R3).
    "zero_window_probe_without_ack_timestamps":
    start(COMPLETE | TIMESTAMPS | SACK | WINDOW_SCALE, iss=7) + sized(200) * 5
    + sized(24) + wait(50) + peer(PSH, length=1),
    # Ten octets, then a FIN alone on the last of them: it ends at RCV.NXT
    # and is acceptable (Linux's left edge), ends nothing - the stream has
    # data there - and is answered at once.
    "fin_on_the_last_octet_received": start() + peer(ACK | PSH, length=10)
    + peer(FIN | ACK, seq=-1),
    # Ten octets and the FIN, then the ten again from RCV.NXT - 10: the
    # repeat ends at RCV.NXT, is acceptable, takes nothing and is answered at
    # once.
    "repeat_up_to_rcv_nxt_after_the_fin": start()
    + peer(ACK | PSH | FIN, length=10) + peer(ACK | PSH, seq=-10, length=10),
    # Timestamps agreed; ten octets, their acknowledgement delayed, so
    # Last.ACK.sent stays ten behind RCV.NXT; 5 ms on, an empty segment
    # there: refused (it lies behind RCV.NXT), though it passes R1's test
    # against Last.ACK.sent - its TSval is not TS.Recent (RFC 7323 section
    # 5.3, R2 before R3).
    "refused_at_last_ack_sent_timestamps":
    start(COMPLETE | TIMESTAMPS | SACK | WINDOW_SCALE, iss=7)
    + peer(ACK | PSH, length=10) + wait(5) + peer(ACK, seq=-10),
    # The peer opens offering no window; the link refuses our FIN, which the
    # stack counts as sent, and the peer acknowledges it all the same; then
    # an acknowledgement past SND.NXT, in the receive window: dropped for it.
    # SND.UNA is past the wire's top - a range up to that top wraps round.
    "ack_past_snd_nxt_after_a_fin_the_link_refused": start(0)
    + peer(ACK, window=0) + REFUSE + CLOSE + peer(ACK, window=0)
    + peer(ACK, ack=14, window=0),
    # RFC 5961 section 7: a reset in the window challenged, one 499 ms later
    # held back, one 500 ms after the first challenged again (Limit).
    "challenge_once_an_interval": start() + peer(RST, seq=5) + wait(199)
    + wait(199) + wait(101) + peer(RST, seq=5) + wait(1) + peer(RST, seq=5),
    # The same of a handshake in the backlog (Linux's tcp_check_req): the
    # third step from behind its window, at the SYN's own number, answered;
    # again in the same instant, held back; 499 ms on, held back; 500 ms on,
    # answered - and a reset in the window then, not challenged: one time
    # for both answers.
    "handshake_answers_once_an_interval": start(0) + peer(ACK, seq=-1) * 2
    + wait(199) + wait(199) + wait(101) + peer(ACK, seq=-1) + wait(1)
    + peer(ACK, seq=-1) + peer(RST, seq=5),
    # Two acknowledgements alone from behind RCV.NXT, older than TS.Recent, in one instant and with none due: PAWS
    # drops both and neither is answered (Tcp::pawsReject).
    "old_acknowledgements_draw_none_timestamps":
    start(COMPLETE | TIMESTAMPS) + peer(ACK, seq=-1, options=OLDER) * 2,
    # RFC 9293 section 3.8.4: 20 s on, an acknowledgement alone that the
    # connection has to take; then silence - the keepalive gives up no
    # sooner than idle + probes x interval after it (KeptAlive), in the
    # drain after the script.
    "keepalive_after_an_acknowledgement": start() + wait(240) + peer(ACK),
    "keepalive_after_an_acknowledgement_timestamps":
    start(COMPLETE | TIMESTAMPS | SACK | WINDOW_SCALE, iss=7) + wait(240)
    + peer(ACK),
    # The connection accepted, so its handle holds the slot; ten octets
    # received and left unread, 500 queued to send, then a reset at RCV.NXT:
    # the connection ends with its send queue gone and the ten octets
    # readable; read, they leave nothing of the arena held (invariants()).
    "aborted_with_data_both_ways": start() + ACCEPT + peer(ACK | PSH, length=10)
    + send(500) + peer(RST) + receive(),
    # RFC 1191: 300 octets out in one segment (no MSS offered: 536), then a report of 296 quoting SND.UNA - the
    # connection goes down to 256 and sends 256 again from SND.UNA. The peer's acknowledgement of all 300, sent
    # before the report, lies 44 past the rewound SND.NXT and is acceptable (B001).
    "ack_of_data_sent_before_a_path_mtu_report": start() + send(300) + too_big(296)
    + peer(ACK, ack=44) + receive(),
    # A thousand octets queued, a report of 296: what goes from there - again and new - fits 296 octets.
    "segments_after_a_path_mtu_report_fit_it": start() + send(1000) + too_big(296) + wait(10)
    + peer(ACK) + wait(10) + end(True),
    # The endings. The peer cooperates: both sides close and the connection ends as RFC 9293 section 3.6 has it.
    "a_cooperative_ending_we_close_first": start() + send(100) + end(True),
    "a_cooperative_ending_the_peer_closes_first": start(COMPLETE | TIMESTAMPS | SACK | WINDOW_SCALE, iss=7)
    + peer(ACK | PSH, length=10) + end(True, peer_first=True),
    "a_cooperative_ending_we_opened": start(WE_OPEN | COMPLETE, place=3) + send(100) + end(True),
    # Our FIN out and acknowledged, the peer silent from there: FIN-WAIT-2 ends by its own limit (B035), with the
    # link up - the way out.
    "fin_wait_2_with_the_peer_silent": start() + CLOSE + peer(ACK) + end(False),
    # Let go of, our FIN acknowledged, and the peer sends on, an octet every forty seconds: its slot is free after
    # Traits::tcpFinWait2 all the same.
    "released_beside_a_peer_that_sends_on": start() + RELEASE + peer(ACK) + wait(250) + peer(ACK | PSH, length=1)
    + wait(250) + peer(ACK | PSH, length=1) + wait(250),
    # The same one where every other slot is taken (four at this sizing): the next connection gets its slot.
    "a_full_table_beside_a_released_one": start() + RELEASE + peer(ACK) + b"".join(second_peer(which)
                                                                                   for which in range(4)),
    # The FINs cross: ours out, the peer's acknowledging nothing of it (CLOSING), then its acknowledgement of ours -
    # TIME-WAIT, which ends by its own limit with the peer silent and the link up (the way out).
    "fins_crossed_then_time_wait": start() + CLOSE + peer(FIN | ACK, ack=-1) + peer(ACK) + end(False),
} | COPY_SEEDS

# At a device's sizing (fuzz_tcp_board): segments large enough to be kept in their packets, and a receive queue
# that borrows from an arena other connections share - the room it reports can fall with RCV.NXT unchanged, and the
# window's right edge has to hold where it was offered.
BOARD_SEEDS = {
    "kept_segments_hold_the_edge": start() + sized(552) * 5 + receive() + sized(552) * 2,
    # An octet in, so a window goes out; 16000 octets queued to send; then seven more connections, each with its
    # arena reservation: what the receive queue could still borrow falls by four blocks with RCV.NXT where it was.
    "other_connections_take_the_arena": start() + peer(ACK | PSH, length=1) + send(4000) * 4
    + b"".join(second_peer(which)
               for which in range(7)) + peer(ACK | PSH, length=1)
    + wait(250) + ACCEPT * 7,
    # Let go of with octets unread, one segment kept in its packet and one copied into blocks, and the peer sends on:
    # kept, copied, and behind a hole that is filled then. Nobody reads any of it, so none of it may be held.
    "released_with_octets_unread": start(COMPLETE | SACK) + sized(1012) + sized(100) + RELEASE + sized(552)
    + sized(100) + peer(ACK | PSH, seq=100, length=100) +
    peer(ACK | PSH, length=100) + wait(250),
    "released_beside_a_peer_that_sends_on": SEEDS["released_beside_a_peer_that_sends_on"],
    "probe_behind_rcv_nxt": start() + peer(ACK, seq=-1),
    "data_without_ack": SEEDS["data_without_ack"],
    "older_ack_after_the_window_shut": SEEDS["older_ack_after_the_window_shut"],
    "full_segments_with_timestamps": start(COMPLETE | TIMESTAMPS | SACK | WINDOW_SCALE, iss=7) + full_segment() * 2
    + receive(),
    "send_and_sack": SEEDS["send_and_sack"],
    "reset_at_the_right_edge_of_the_sack_block": SEEDS["reset_at_the_right_edge_of_the_sack_block"],
    "reset_at_the_end_of_parked_data_without_sack": SEEDS["reset_at_the_end_of_parked_data_without_sack"],
    "reset_at_the_end_of_the_further_block": SEEDS["reset_at_the_end_of_the_further_block"],
    "reset_one_past_a_parked_fin": SEEDS["reset_one_past_a_parked_fin"],
    "aborted_with_data_both_ways": SEEDS["aborted_with_data_both_ways"],
    # A retransmission lost in its turn (RFC 8985 figure 1; the loss probe is on at this sizing): 2920 octets out, the
    # peer holding all but two holes of 24 octets in the last 104 (fuzz_tcp's form: blocks 2840 and 2888 past
    # SND.UNA, 3 and 4 eighths long). Both are sent again; two milliseconds on the second one's retransmission is
    # reported held (24 past SND.UNA, 10 eighths) and the first one's is not: the first goes a third time.
    "lost_retransmission_found_by_a_later_hole": start(COMPLETE | SACK) + send(3000)
    + peer(ACK, ack=-104, kind=0x81,
           options=bytes([0x0B, 0x18, 2, 0x0B, 0x48, 3])) + wait(2)
    + peer(ACK, ack=-104, kind=0x80,
           options=bytes([0x00, 0x18, 9])) + wait(5) + peer(ACK) + wait(250),
    # Reneging (RFC 2018 section 8): eight segments of two octets parked behind a hole of two - the table full, every
    # block reported - then one nearer: refused, as no reported block is given up for it. The hole then, and the
    # acknowledgement stops at 1, short of the reported data.
    "a_reported_block_is_kept_for_a_nearer_one": start(COMPLETE | SACK)
    + b"".join(peer(ACK | PSH, seq=2 + 2 * block, length=2)
               for block in range(8))
    + peer(ACK | PSH, seq=1, length=1) + peer(ACK | PSH, length=1) +
    peer(ACK | PSH, length=1) + receive(),
} | COPY_SEEDS

# At a device's sizing with D-SACK (fuzz_tcp_dsack): what a receiver reports of a segment that arrived twice.
DSACK_SEEDS = dict(BOARD_SEEDS)
DSACK_SEEDS.update({
    # Octets 4 to 6 parked, then 4 to 8 again: 4 to 6 came twice and is the D-SACK block (RFC 2883 section 4), 6 to 8
    # is new and parked behind it. The hole then: every octet of the repeat is acknowledged, none reneged on.
    "a_repeat_longer_than_what_is_parked": start(COMPLETE | SACK) + peer(ACK | PSH, seq=4, length=2)
    + peer(ACK | PSH, seq=4, length=4) + peer(ACK | PSH, length=4) + receive(),
})

# At a device's sizing with F-RTO (fuzz_tcp_frto, RFC 5682 section 3): the acknowledgements after a timeout.
FRTO_SEEDS = dict(BOARD_SEEDS)
FRTO_SEEDS.update({
    # Each a flight out and its timer run out (1.5 s: the first RTO is 1 s, RFC 6298 section 2.1), then one branch of
    # Tcp::forwardRtoAcked per seed. An ACK number is relative to SND.NXT as it is then: -100 leaves the last 100
    # octets sent unacknowledged.
    # Step 2, everything acknowledged: it says nothing, the conventional repair goes on.
    "frto_everything_acknowledged_after_a_timeout": start(COMPLETE | SACK) + send(3000) + wait(205) + peer(ACK),
    # Step 2, a duplicate (one segment out, the ACK at SND.UNA): it stays in step 2 for the next new acknowledgement.
    "frto_a_duplicate_in_step_2": start(COMPLETE | SACK) + send(100) + wait(205) + peer(ACK, ack=-100) + peer(ACK),
    # Step 2, an acknowledgement inside the segment the timeout sent again: the repair goes on (section 2.1, 2a).
    "frto_part_of_the_repair_acknowledged": start(COMPLETE | SACK) + send(200) + wait(205) + peer(ACK, ack=-100)
    + peer(ACK),
    # Step 2b with the peer's window no wider than the flight: no new data can go, so no step 3.
    "frto_no_room_for_new_data": start(COMPLETE | SACK) + send(3000) + wait(205)
    + peer(ACK, ack=-100, window=100),
    # Step 2b's new data, refused by the link: back to the conventional repair at once (Linux's tcp_xmit_recovery).
    "frto_new_data_refused_by_the_link": start(COMPLETE | SACK) + send(3000) + wait(205) + REFUSE
    + peer(ACK, ack=-100) + REFUSE + peer(ACK),
    # Step 2b's new data out, then an ACK of everything, the new data too: step 3a, the conventional recovery.
    "frto_new_data_then_everything_acknowledged": start(COMPLETE | SACK) + send(3000) + wait(205)
    + peer(ACK, ack=-100) + peer(ACK),
    # Step 2b's new data out, then an ACK that stops short of it - of data sent before the timeout and not since:
    # step 3b, spurious.
    "frto_new_data_then_the_old_flight_acknowledged": start(COMPLETE | SACK) + send(3000) + wait(205)
    + peer(ACK, ack=-100) + peer(ACK, ack=-100),
})

# What several connections share (fuzz_tcp_ring, fuzz_tcp_ring_of_four: the link's receive ring of two or of four
# frames; fuzz_tcp_arena, fuzz_tcp_service: a contended arena): the other peers' scripts, one a rule of fuzz_tcp.cpp's
# Crowd. The traffic of everybody: `crowd(TRAFFIC, how, rounds - 1)`, how bit 0 small messages from every other one,
# bit 1 the applications answer, bit 2 they do not read.
ALIKE = (CROWD_TIMESTAMPS | CROWD_SACK | AFTER_1MS, ) * 8
SHARED_SEEDS = {
    # Uploads alone, two and more than the ring has segments: parts, then turns.
    "crowd_two_uploads": start() + connected(*ALIKE[:2]) + crowd(TRAFFIC, 0, 15),
    "crowd_eight_uploads": start() + connected(*ALIKE) + crowd(TRAFFIC, 0, 31),
    # One peer with timestamps, 1448 octets a segment, beside others without, 1460: turns for all or for none.
    "crowd_segments_of_two_sizes": start() + connected(CROWD_SCALE | AFTER_30MS,
                                                       CROWD_TIMESTAMPS | CROWD_SCALE | AFTER_30MS, 0),
    # Small messages beside bulk, answered and not.
    "crowd_messages_beside_bulk": start() + connected(*ALIKE[:4]) + crowd(TRAFFIC, 1, 31) + crowd(TRAFFIC, 3, 31),
    # Three take turns; two fall silent, and the last segment of the third waits for a turn that does not come.
    "crowd_a_turn_that_does_not_come": start() + connected(*ALIKE[:3]) + crowd(TRAFFIC, 0, 7)
    + b"".join(passes(3) + crowd(BULK, 0) for _ in range(12)),
    # Two hold what they were offered, a third asks beside them.
    "crowd_offers_not_used": start() + connected(*ALIKE[:3]) + crowd(BULK, 0) + crowd(BULK, 1) + crowd(BULK, 2, 1)
    + passes(2) + crowd(BULK, 2, 1) + passes(4),
    # A segment that uses the part up on a connection that answers: acknowledged with the answer or two passes later.
    "crowd_an_answer_that_does_not_come": start() + connected(*ALIKE[:3]) + b"".join(
        crowd(ANSWER, which, 1) + crowd(WINDOW, which) for which in range(3))
    + (crowd(ALL_BULK, 0, 1) + passes(4, milliseconds=1) + crowd(ALL_READ)) * 6,
    # One octet and 50 ms from the first, the others connect beside what it has left of its offer, all but one of
    # two segments: it goes on so in the ending.
    "crowd_messages_from_the_first": start() + connected(ALIKE[0]) + crowd(MESSAGE, 0) + passes(5)
    + b"".join(crowd(MESSAGE, which, ALIKE[which])
               for which in range(1, 4)) + passes(2),
    # The first segment of three lost, sent again a while later; the same with an application that reads late.
    "crowd_a_segment_lost": start() + connected(*ALIKE[:2]) + crowd(BULK, 0, 2 | 1 << 3) + crowd(BULK, 1, 2 | 2 << 3)
    + passes(5) + crowd(REPAIR, 0) + crowd(REPAIR, 1) +
    passes(5) + crowd(TRAFFIC, 0, 7),
    "crowd_a_reader_that_is_late": start() + connected(*ALIKE[:4]) + crowd(TRAFFIC, 4, 31) + passes(30)
    + crowd(ALL_READ) + crowd(TRAFFIC, 0, 7),
    # One whose application reads nothing until its queue is full, and one beside it: that one is offered everything.
    "crowd_beside_a_full_queue": start() + connected(ALIKE[0])
    + (crowd(TRAFFIC, 4, 31) + passes(30)) * 2 +
    crowd(MESSAGE, 1, ALIKE[1]) + passes(2),
    # Applications that answer and read nothing: what they send tells the little room their queues still have.
    "crowd_full_queues_that_send": start(COMPLETE | TIMESTAMPS) + crowd(MESSAGE, 1, CROWD_TIMESTAMPS)
    + crowd(TRAFFIC, 5, 26) + crowd(MESSAGE, 5, CROWD_SACK | AFTER_30MS)
    + crowd(MESSAGE, 7, CROWD_TIMESTAMPS | CROWD_SACK |
            CROWD_SCALE | AFTER_30MS) + crowd(TRAFFIC, 7, 31) * 2
    + crowd(MESSAGE, 2, CROWD_TIMESTAMPS |
            CROWD_SCALE | AFTER_30MS) + passes(14),
    # Those take turns, and the arena is so short that the room of a turn is gone before it is told.
    "crowd_turns_on_a_short_arena": start() + passes(16)
    + crowd(MESSAGE, 2, CROWD_TIMESTAMPS | CROWD_SCALE | AFTER_30MS)
    + crowd(MESSAGE, 7, CROWD_TIMESTAMPS | CROWD_SACK |
            CROWD_SCALE | AFTER_30MS) + crowd(TRAFFIC, 7, 31)
    + crowd(TRAFFIC, 7, 30) + crowd(MESSAGE, 5, CROWD_TIMESTAMPS | AFTER_30MS)
    + crowd(MESSAGE, 6, CROWD_SCALE | AFTER_30MS) +
    crowd(TRAFFIC, 6, 28) + crowd(TRAFFIC, 7, 31) * 2
    + crowd(TRAFFIC, 7, 30) + crowd(WINDOW, 5, 25),
    # One closed by its application, its peer silent with less than a segment left of its offer, and one beside it.
    "crowd_a_rest_of_an_offer": start(TIMESTAMPS) + connected(*ALIKE[:2]) + crowd(TRAFFIC, 7, 31)
    + crowd(CLOSE_IT, 0),
    # Every application fills its send queue behind a window that is shut, and the peers send: what the arena still
    # lends is little.
    "crowd_send_queues_hold_the_arena": start() + connected(*ALIKE[:6]) + b"".join(
        crowd(WINDOW, which, 1) + crowd(ANSWER, which) + crowd(ANSWER, which) for which in range(6))
    + passes(2) + crowd(TRAFFIC, 4, 7) + crowd(TRAFFIC, 1, 15),
    # The link refuses frames in the middle of it, window updates among them.
    "crowd_frames_refused": start() + connected(*ALIKE[:4]) + crowd(TRAFFIC, 0, 7) + REFUSE + crowd(TRAFFIC, 0, 3)
    + passes(3) + REFUSE + crowd(TRAFFIC, 0, 7),
    # They come and go: each that closes leaves its part to the others.
    "crowd_closes_one_by_one": start() + connected(*ALIKE[:5]) + crowd(TRAFFIC, 0, 7) + crowd(FINISH, 0)
    + crowd(CLOSE_IT, 0) + crowd(TRAFFIC, 0, 7) + crowd(RESET, 1) +
    crowd(TRAFFIC, 0, 7) + crowd(CLOSE_IT, 2)
    + crowd(FINISH, 2) + crowd(TRAFFIC, 1, 15) +
    crowd(MESSAGE, 0, CROWD_SCALE) + crowd(TRAFFIC, 0, 15),
}
RING_SEEDS = dict(BOARD_SEEDS) | SHARED_SEEDS
# Two that receive and answer: a pair of segments uses the part up, its acknowledgement goes along with the answer.
# Nobody else counts as receiving: the script's own connection stays in its handshake.
RING_OF_FOUR_SEEDS = RING_SEEDS | {
    "crowd_two_that_answer": start(0) + connected(*ALIKE[:2]) + crowd(TRAFFIC, 2, 15),
}
ARENA_SEEDS = dict(BOARD_SEEDS) | SHARED_SEEDS

# A staging ring of six frames between the stack and the wire, and a driver that takes some of them now and then.
STAGED_SEEDS = dict(BOARD_SEEDS) | {
    # Eight peers ask at once: six answers fill the ring, two are owed, and each goes with the first room.
    "staged_more_syns_than_places": start() + takes(0, 31) + syns(0, 7) + takes(1, 31) + wait(1) + takes(1, 31)
    + wait(1) + takes(7) + wait(1),
    # The same, and the ring is full until the timer of the first has long run out.
    "staged_full_for_seconds": start() + takes(0, 31) + syns(0, 7) + wait(230) + wait(235) + takes(2, 31) + wait(1)
    + takes(7) + wait(1),
    # Our own SYN, and our FIN, into a full ring.
    "staged_our_syn_waits": start() + takes(0, 31) + syns(0, 5) + we_connect() + wait(1) + takes(1, 31) + wait(1)
    + takes(7) + wait(1),
    "staged_our_fin_waits": start() + takes(0, 31) + syns(0, 5) + CLOSE + wait(1) + takes(1, 31) + wait(1)
    + takes(7) + wait(1) + end(True),
    "staged_our_fin_behind_data": start() + send(100) + takes(0, 31) + syns(0, 5) + CLOSE + wait(1) + takes(1, 31)
    + wait(1) + takes(7) + wait(1) + end(True),
    # Twice in one instant: a FIN older than TS.Recent, always answered, and the driver refuses the answer, so that it
    # is due; then a segment of the kind whose answer is limited. The first is answered, the second held back, with
    # another due beside each.
    "staged_limited_answers_beside_a_due_one": start(COMPLETE | TIMESTAMPS)
    + (refuses(2) + peer(FIN | ACK, seq=-1, options=OLDER) +
       peer(0, options=OLDER)) * 2,
    # Two holes are sent again, and the second one's arrival says that the first one's copy was lost - in a moment. A
    # path-MTU report takes SND.NXT back, so that no hole is left; the ring is full, and an old segment's answer owed.
    # The pass with room finds nothing to send for that verdict, and sends the answer.
    "staged_a_verdict_before_a_due_one": start(COMPLETE | SACK) + TWO_HOLES + wait(20) + SECOND_ARRIVED
    + takes(0, 31) + AT_ONCE + too_big(1400, LAST_SENT) + peer(0, seq=-56),
    # The same report 4 ms before the retransmission timer runs out, which ends the recovery and that verdict with it,
    # and new data just sent: what the timeout found is taken for lost later. The answer goes in that pass too.
    "staged_a_timeout_before_a_due_one": start(COMPLETE | SACK) + TWO_HOLES + wait(199) + wait(18) + SECOND_ARRIVED
    + send(1460) + wait(4) + takes(0, 31) + AT_ONCE + peer(0, seq=-56),
    # An upload acknowledged behind another connection's frame: the newer ones take the older one's place.
    "staged_acknowledgements_of_an_upload": start(COMPLETE | TIMESTAMPS) + takes(0, 31) + syns(0, 0)
    + taken() * 4 + takes(7) + wait(1),
    # One of them the first of the ring, which the driver has begun.
    "staged_the_first_is_begun": start() + takes(0, 31) + taken() * 3
    + takes(1, 31) + taken() * 2 + takes(7) + wait(1),
    # A segment ahead of its turn, the hole closed, and plain ones around both.
    "staged_what_tells_of_a_loss": start() + takes(0, 31) + syns(0, 0) + taken()
    + peer(ACK | PSH, seq=100, length=50) + peer(ACK |
                                                 PSH, seq=0, length=100) + taken() + receive()
    + taken() + takes(7) + wait(1),
    "staged_what_tells_of_a_loss_sack": start(COMPLETE | SACK) + takes(0, 31) + syns(0, 0) + taken()
    + peer(ACK | PSH, seq=100, length=50) + peer(ACK |
                                                 PSH, seq=0, length=100) + taken() + receive()
    + taken() + takes(7) + wait(1),
    # The same octets again, before their acknowledgement was the last one sent and after it.
    "staged_octets_again": start() + takes(0, 31) + syns(0, 0) + taken() + peer(ACK | PSH, seq=-100, length=100)
    + peer(ACK | PSH, seq=-50, length=50) + taken() +
    peer(ACK | PSH, seq=-120, length=20) + taken() + takes(7)
    + wait(1),
    # Data of ours between two acknowledgements: the second stays behind it.
    "staged_data_between": start() + takes(0, 31) + syns(0, 0) + taken() + send(10) + taken()
    + receive() + takes(7) + wait(1),
    # Acknowledgements owed to a full ring, then room.
    "staged_acknowledgement_owed": start() + takes(0, 31) + syns(0, 5) + taken() + wait(1)
    + taken() + takes(1, 31) + wait(1) + takes(7) + wait(1),
    # The peer's FIN into the full ring, in the states nothing is received in any more: TIME-WAIT, CLOSING.
    "staged_fin_into_time_wait": start() + CLOSE + wait(1) + peer(ACK) + takes(0, 31) + syns(0, 5) + peer(FIN | ACK)
    + wait(1) + takes(1, 31) + wait(1) + takes(7) + wait(1),
    "staged_fin_into_closing": start() + CLOSE + wait(1) + takes(0, 31) + syns(0, 5) + peer(FIN | ACK, ack=-1)
    + wait(1) + takes(1, 31) + wait(1) + takes(7) + wait(1),
    # Two segments at once, which are answered at once (RFC 5681 section 4.2), into the full ring.
    "staged_two_segments_and_no_place": start() + takes(0, 31) + syns(0, 5) + sized(552) * 2 + wait(1) + takes(7)
    + wait(1) + receive(),
    # A segment ahead of its turn into the full ring: the peer counts the answer, which is owed.
    "staged_what_is_counted_is_owed": start() + takes(0, 31) + syns(0, 5) + peer(ACK | PSH, seq=100, length=50)
    + wait(1) + takes(1, 31) + wait(1) + takes(7) + wait(1),
    # A hole open, the application reads, and the peer probes: an acknowledgement of the window's and the answer to the
    # probe behind that of the hole, SACK blocks on all three.
    "staged_windows_beside_a_hole": start(COMPLETE | SACK) + takes(0, 31) + sized(1150) * 3
    + peer(ACK | PSH, seq=100, length=50) + receive() *
    13 + peer(ACK, seq=-1) + takes(7) + wait(1),
    # Four of the six places taken, and new data: it waits until there are three free.
    "staged_new_data_leaves_the_reserve": start() + takes(0, 31) + syns(0, 3) + send(100) + wait(1) + takes(1, 31)
    + wait(1) + takes(7) + wait(1),
    # The frames of three are lost with the chip's state, one of them an acknowledgement; the next one takes no place.
    "staged_the_chip_starts_again": start() + takes(0, 31) + syns(0, 0) + taken() + chip_starts_again()
    + syns(1, 2) + taken() + takes(7) + wait(1),
    # A SYN nobody completes, and one of ours nobody answers: a second, two, four between their copies.
    "staged_the_timers_double": start() + syns(0, 0) + we_connect() + wait(200) * 8 + wait(1),
    # A SYN-ACK that waited nearly a second for its place: the time to send it again starts as it leaves.
    "staged_its_time_starts_as_it_leaves": start() + takes(0, 31) + syns(0, 6) + wait(190) * 5 + takes(7) + wait(1)
    + wait(150),
    # Our own SYN likewise.
    "staged_our_syns_time_starts_as_it_leaves": start() + takes(0, 31) + syns(0, 5) + we_connect() + wait(190) * 5
    + takes(7) + wait(1) + wait(150),
    # Two owed, and the later one has the place in the backlog that a handshake completed since has left.
    "staged_a_later_syn_in_an_earlier_place": start() + takes(0, 31) + syns(0, 6) + second_peer(0) + wait(1)
    + syns(7, 7) + takes(1, 31) + wait(1) +
    takes(1, 31) + wait(1) + takes(7) + wait(1),
    # A keepalive behind an acknowledgement that still waits: both leave.
    "staged_a_keepalive_behind": start() + takes(0, 31) + syns(0, 0) + taken() + wait(246) + wait(1) + takes(7)
    + wait(1),
    # The driver refuses though there is room: an answer to a SYN, our SYN, an acknowledgement.
    "staged_refused_with_room": start() + refuses() + syns(0, 0) + refuses() + we_connect() + refuses()
    + taken() + wait(1) + takes(7) + wait(235),
}


def main():
    targets = (("fuzz_tcp", SEEDS), ("fuzz_tcp_board", BOARD_SEEDS), ("fuzz_tcp_dsack", DSACK_SEEDS),
               ("fuzz_tcp_frto", FRTO_SEEDS), ("fuzz_tcp_ring", RING_SEEDS),
               ("fuzz_tcp_ring_of_four",
                RING_OF_FOUR_SEEDS), ("fuzz_tcp_arena", ARENA_SEEDS),
               ("fuzz_tcp_service", ARENA_SEEDS),
               ("fuzz_tcp_staging", STAGED_SEEDS), ("fuzz_tcp_queue", STAGED_SEEDS))
    for target, seeds in targets:
        # libFuzzer reads no more than 4096 octets of an input unless told otherwise.
        assert all(len(script) <= 4096 for script in seeds.values())
        directory = HERE / "seeds" / target
        directory.mkdir(parents=True, exist_ok=True)
        for name, script in seeds.items():
            (directory / f"hand_{name}").write_bytes(script)
        print(f"{target}: {len(seeds)} hand-made seeds")


if __name__ == "__main__":
    main()
