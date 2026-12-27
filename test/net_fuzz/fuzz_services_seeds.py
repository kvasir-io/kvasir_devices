#!/usr/bin/env python3
"""The hand-made seeds of fuzz_services' mDNS case: one message a rule of its judge (MdnsJudge) needs.

A merged corpus keeps what adds coverage, not what a rule needs: the replay in the test suite (ctest
net_fuzz_services, the seeds with -runs=0) checks a rule only on an input that reaches it. Each seed here is one
message that does - an NSEC answer, an RRSet of two, a legacy question with a compressed name - so that a change
which breaks one fails the replay in seconds. The encoding is fuzz_services.cpp's: the first octet picks the case
(3 % 7: mDNS), the rest is the UDP payload, whose first octet also picks the host's addresses (its mDNS comment).

    test/net_fuzz/fuzz_services_seeds.py   # writes seeds/fuzz_services/hand_mdns_*

make_seeds.sh merges into the seeds directory and keeps these files as they are. Python 3 standard library only.
"""
import pathlib
import struct

HERE = pathlib.Path(__file__).parent

MDNS = 3  # fuzz_services.cpp: data[0] % 7
# The first octet of the message (the high octet of its ID).
GLOBAL_V6, LEGACY, NO_V6, WHILE_PROBING, OVER_V6, NO_V4 = 0x01, 0x02, 0x04, 0x08, 0x10, 0x20
# With QUERIER the message is an answer to the querier's lookup of printer.local (fuzzMdnsQuerier), and the bits mean:
# an AAAA lookup, the answer from port 40123, from off the link, over IPv6, the query's ID spliced in.
QUERIER, WANT_V6, OTHER_PORT, OFF_LINK, SPLICE_ID = 0x40, 0x01, 0x02, 0x04, 0x80
ASKED = "printer.local"
# RFC 1035 section 3.2.2, RFC 3596 (AAAA), RFC 4034 (NSEC), RFC 1035 section 3.2.3 (ANY).
A, TXT, AAAA, NSEC, ANY = 1, 16, 28, 47, 255
# RFC 6762 section 5.4: the top bit of the class asks for a unicast answer
IN, QU = 1, 0x8001
RESPONSE = 0x8400  # QR and AA (RFC 1035 section 4.1.1)

OURS = "pico.local"
OUR_V4 = bytes([192, 0, 2, 50])  # HostEnvironment.hpp's FuzzConfig
# The link-local address of 02:00:00:00:00:01 (RFC 4291 appendix A: the U/L bit flipped, ff:fe in the middle).
OUR_LINK_LOCAL = bytes.fromhex("fe80000000000000000000fffe000001")


def name(text):
    return b"".join(bytes([len(label)]) + label.encode() for label in text.split(".")) + b"\0"


def question(text, rtype, rclass=IN):
    return name(text) + struct.pack(">HH", rtype, rclass)


def record(text, rtype, ttl, data, rclass=IN):
    return name(text) + struct.pack(">HHIH", rtype, rclass, ttl, len(data)) + data


def message(pick=0, flags=0, questions=(), answers=(), authority=(), additional=()):
    """The seed: the case octet, then the message - ID `pick` 0x2a, then RFC 1035 section 4.1.1's header."""
    header = struct.pack(">BBHHHHH", pick, 0x2A, flags, len(
        questions), len(answers), len(authority), len(additional))
    return (bytes([MDNS]) + header + b"".join(questions) + b"".join(answers) + b"".join(authority)
            + b"".join(additional))


def legacy_answer(pick, rtype, data, ttl=10, rclass=IN, owner=ASKED, additional=()):
    """RFC 6762 section 6.7's answer to the querier: its question repeated, one record, TTL ten, no cache-flush bit."""
    asked = AAAA if pick & WANT_V6 else A
    return message(QUERIER | SPLICE_ID | pick, flags=RESPONSE, questions=[question(ASKED, asked)],
                   answers=[record(owner, rtype, ttl, data, rclass)], additional=additional)


PRINTER_V4 = bytes([192, 0, 2, 77])
PRINTER_V6 = bytes.fromhex("20010db8" + "00" * 11 + "77")


SEEDS = {
    # Section 6.2: the A record, the link-local AAAA in the Additional Section.
    "mdns_a_question": message(questions=[question(OURS, A)]),
    # With a global address beside it: the AAAA RRSet of two, whole (section 10.2).
    "mdns_a_question_two_v6": message(GLOBAL_V6, questions=[question(OURS, A)]),
    # No IPv6 at all: the A record and the NSEC that names A alone.
    "mdns_a_question_no_v6": message(NO_V6, questions=[question(OURS, A)]),
    # The RRSet in the Answer Section, the A record beside it.
    "mdns_aaaa_question": message(GLOBAL_V6, questions=[question(OURS, AAAA)]),
    # Section 6.1's example: no IPv6, an AAAA question, an NSEC answer.
    "mdns_aaaa_question_no_v6": message(NO_V6, questions=[question(OURS, AAAA)]),
    # Section 6.5: every record.
    "mdns_any_question": message(GLOBAL_V6, questions=[question(OURS, ANY)]),
    # Section 6.1: a type the name has none of - the NSEC with A and AAAA.
    "mdns_txt_question": message(questions=[question(OURS, TXT)]),
    # Section 6.3: two questions, one answer.
    "mdns_a_and_aaaa_question": message(GLOBAL_V6, questions=[question(OURS, A), question(OURS, AAAA)]),
    # Section 5.4: a QU question, answered by unicast.
    "mdns_qu_question": message(questions=[question(OURS, A, QU)]),
    # Section 6.7: a legacy querier gets its ID, RD and question back, TTL ten seconds, no cache-flush bit.
    "mdns_legacy_a_question": message(LEGACY, flags=0x0100, questions=[question(OURS, A)]),
    # A legacy NSEC: its Next Domain Name uncompressed (RFC 4034 section 4.1.1).
    "mdns_legacy_txt_question": message(LEGACY, questions=[question(OURS, TXT)]),
    # A legacy question whose second name is a pointer to the first: copied at the same offset, it still points.
    "mdns_legacy_compressed_question": bytes([MDNS]) + struct.pack(">BBHHHHH", LEGACY, 0x2A, 0, 2, 0, 0, 0)
    + question(OURS, A) + b"\xc0\x0c" + struct.pack(">HH", AAAA, IN),
    # Section 7.1: our A record known with its full TTL - no answer; the AAAA one known for half of it.
    "mdns_known_answers": message(questions=[question(OURS, A), question(OURS, AAAA)],
                                  answers=[record(OURS, A, 120, OUR_V4), record(OURS, AAAA, 60, OUR_LINK_LOCAL)]),
    # Known with less than half: answered.
    "mdns_known_answer_short_ttl": message(questions=[question(OURS, A)], answers=[record(OURS, A, 30, OUR_V4)]),
    # Section 6.6: another host's copy of our A record with a short TTL - announced once more.
    "mdns_our_record_short_ttl": message(flags=RESPONSE, answers=[record(OURS, A, 30, OUR_V4, 0x8001)]),
    # And our link-local AAAA record, TTL 10.
    "mdns_our_aaaa_short_ttl": message(flags=RESPONSE, answers=[record(OURS, AAAA, 10, OUR_LINK_LOCAL, 0x8001)]),
    # Section 9: our name with another address - a conflict, the probes again.
    "mdns_conflict": message(flags=RESPONSE, answers=[record(OURS, A, 120, bytes([192, 0, 2, 99]), 0x8001)]),
    # Section 6: a probe for our name from another host, answered within 250 ms of the last multicast.
    "mdns_probe_for_our_name": message(questions=[question(OURS, ANY, QU)],
                                       authority=[record(OURS, A, 120, bytes([192, 0, 2, 99]))]),
    # Section 8.2: the same while we probe - a tie; theirs is the larger address, ours waits a second.
    "mdns_tie_while_probing": message(WHILE_PROBING, questions=[question(OURS, ANY, QU)],
                                      authority=[record(OURS, A, 120, bytes([192, 0, 2, 99]))]),
    # Section 8.1: an answer for our name while we probe - the name is lost, the next one ("-2" added) probed.
    "mdns_answer_while_probing": message(WHILE_PROBING, flags=RESPONSE,
                                         answers=[record(OURS, A, 120, bytes([192, 0, 2, 99]), 0x8001)]),
    # Section 20's IPv6 zone: a question to ff02::fb, answered to ff02::fb from our link-local address.
    "mdns_v6_a_question": message(OVER_V6, questions=[question(OURS, A)]),
    # The RRSet of two in the Answer Section, over IPv6.
    "mdns_v6_aaaa_question_two_v6": message(OVER_V6 | GLOBAL_V6, questions=[question(OURS, AAAA)]),
    # Section 5.4 over IPv6: a QU question from a link-local querier, answered to it.
    "mdns_v6_qu_question": message(OVER_V6, questions=[question(OURS, A, QU)]),
    # Section 6.7 over IPv6: to the querier's address and port, its ID and question back.
    "mdns_v6_legacy_a_question": message(OVER_V6 | LEGACY, flags=0x0100, questions=[question(OURS, A)]),
    # No IPv4 address: the IPv6 zone alone - an A question is answered with the NSEC that names AAAA alone.
    "mdns_no_v4_a_question": message(OVER_V6 | NO_V4, questions=[question(OURS, A)]),
    # And an AAAA question there, the NSEC beside the RRSet (section 6.2).
    "mdns_no_v4_aaaa_question": message(OVER_V6 | NO_V4 | GLOBAL_V6, questions=[question(OURS, AAAA)]),
    # No IPv4 address, a question to 224.0.0.251: nothing leaves, not from 0.0.0.0.
    "mdns_no_v4_question_over_v4": message(NO_V4, questions=[question(OURS, A)]),
    # Section 8.2 in the IPv6 zone: a tie broken by every record of ours (the A record, the AAAA RRSet).
    "mdns_v6_tie_while_probing": message(OVER_V6 | WHILE_PROBING, questions=[question(OURS, ANY, QU)],
                                         authority=[record(OURS, A, 120, OUR_V4),
                                                    record(OURS, AAAA, 120, bytes.fromhex("fe80" + "00" * 13 + "ff"))]),
    # Section 8.1 over IPv6: an answer for our name while we probe - the next name.
    "mdns_v6_answer_while_probing": message(OVER_V6 | WHILE_PROBING, flags=RESPONSE,
                                            answers=[record(OURS, AAAA, 120, bytes.fromhex("fe80" + "00" * 13 + "99"),
                                                            0x8001)]),
    # Section 9 over IPv6: our name with another AAAA record once it is ours.
    "mdns_v6_conflict": message(OVER_V6, flags=RESPONSE,
                                answers=[record(OURS, AAAA, 120, bytes.fromhex("fe80" + "00" * 13 + "99"), 0x8001)]),
    # Section 6: another host's probe to ff02::fb, answered there within 250 ms of the last multicast in the zone -
    # a QM probe (section 8.1 has probes QU only as a SHOULD), so that the answer is multicast: the step after the
    # announcements is within section 6's second, and only a probe's answer leaves then.
    "mdns_v6_probe_for_our_name": message(OVER_V6, questions=[question(OURS, ANY)],
                                          authority=[record(OURS, A, 120, bytes([192, 0, 2, 99]))]),
    # Section 6.6 over IPv6: our record with a short TTL from another host - announced, in both zones.
    "mdns_v6_our_record_short_ttl": message(OVER_V6, flags=RESPONSE,
                                            answers=[record(OURS, AAAA, 10, OUR_LINK_LOCAL, 0x8001)]),
    # The querier (RFC 6762 section 5.1): a legacy answer (6.7) with its ID - resolved.
    "mdns_querier_answer": legacy_answer(0, A, PRINTER_V4),
    # An AAAA lookup answered over IPv6, link-local to link-local.
    "mdns_querier_answer_v6": legacy_answer(WANT_V6 | OVER_V6, AAAA, PRINTER_V6),
    # Section 6.1: an NSEC record that names A alone answers an AAAA lookup - noData. RFC 4034 section 4.1.2:
    # the Next Domain Name, block 0, one octet, A's bit (0x40).
    "mdns_querier_nsec": legacy_answer(WANT_V6, NSEC, name(ASKED) + bytes([0, 1, 0x40])),
    # The same NSEC record for an A lookup: A is named (bit 1 of octet 0 counted from the most significant), so the
    # record denies nothing and the lookup runs on to its end.
    "mdns_querier_nsec_names_it": legacy_answer(0, NSEC, name(ASKED) + bytes([0, 1, 0x40])),
    # Section 6.2: the A record answers, the AAAA one beside it in the Additional Section; an AAAA lookup takes it.
    "mdns_querier_additional": legacy_answer(WANT_V6, A, PRINTER_V4, additional=[record(ASKED, AAAA, 10, PRINTER_V6)]),
    # Section 10.2's cache-flush bit and a TTL of 120 (a responder that answers as to a full querier): taken.
    "mdns_querier_cache_flush": legacy_answer(0, A, PRINTER_V4, ttl=120, rclass=0x8001),
    # Section 10.1: TTL 0, a goodbye - not taken.
    "mdns_querier_goodbye": legacy_answer(0, A, PRINTER_V4, ttl=0),
    # Section 6: from port 40123 - not taken.
    "mdns_querier_other_port": legacy_answer(OTHER_PORT, A, PRINTER_V4),
    # Section 11: from 198.51.100.7 to our address - not taken.
    "mdns_querier_off_link": legacy_answer(OFF_LINK, A, PRINTER_V4),
    # Section 18.1: another ID (none spliced in) - not taken.
    "mdns_querier_other_id": message(QUERIER, flags=RESPONSE, questions=[question(ASKED, A)],
                                     answers=[record(ASKED, A, 10, PRINTER_V4)]),
}


def main():
    # libFuzzer reads no more than 4096 octets of an input unless told otherwise.
    assert all(len(seed) <= 4096 for seed in SEEDS.values())
    directory = HERE / "seeds" / "fuzz_services"
    directory.mkdir(parents=True, exist_ok=True)
    for seed_name, seed in SEEDS.items():
        (directory / f"hand_{seed_name}").write_bytes(seed)
    print(f"fuzz_services: {len(SEEDS)} hand-made seeds")


if __name__ == "__main__":
    main()
