#!/usr/bin/env python3
"""The hand-made seeds of fuzz_cyw43_join: one event ordering each that the target's rule judges.

The encoding is fuzz_cyw43_join.cpp's (its head comment): one octet per event, the low four bits the event (its
table), the high four bits the time before it in steps of 10 ms. Each ordering below is one a driver bug once got
wrong, or a failure the driver has to recover from.

    test/net_fuzz/fuzz_cyw43_join_seeds.py       # writes seeds/fuzz_cyw43_join/hand_*

make_seeds.sh merges into the seeds directory and keeps these files as they are. Python 3 standard library only.
"""
import pathlib

HERE = pathlib.Path(__file__).parent

# The target's table.
AUTH, AUTH_TIMEOUT, AUTH_NO_ACK, AUTH_REFUSED, LINK_UP, LINK_DOWN, KEYED, KEYS_TIMED_OUT = range(
    8)
SUPPLICANT_REFUSED, SSID_SET, NO_NETWORK, SSID_FAILED, DISASSOC, DEAUTH_IND, ICV_ERROR, AUTH_UNSOLICITED = range(
    8, 16)


def ev(event, gap=0):
    """One event, `gap` steps of 10 ms after the one before."""
    assert 0 <= event < 16 and 0 <= gap < 16
    return bytes([gap << 4 | event])


SEEDS = {
    'hand_clean_join': ev(AUTH, 1) + ev(LINK_UP) + ev(KEYED, 5) + ev(SSID_SET),
    # An authentication that timed out, and the chip's own retry 7 ms later: one join, no back-off.
    'hand_auth_timeout_then_the_chips_retry': ev(AUTH_TIMEOUT, 1) + ev(AUTH) + ev(LINK_UP, 1) + ev(KEYED, 6)
    + ev(SSID_SET),
    # An integrity error is no reason to join again.
    'hand_integrity_error_during_the_join': ev(AUTH, 1) + ev(ICV_ERROR) + ev(LINK_UP) + ev(ICV_ERROR, 2)
    + ev(KEYED, 5) + ev(SSID_SET),
    # The previous association's end, reported after the join began: the new link-up ends it.
    'hand_old_loss_after_the_join_began': ev(DISASSOC, 1) + ev(AUTH) + ev(LINK_UP) + ev(KEYED, 5) + ev(SSID_SET),
    'hand_link_down_before_link_up': ev(AUTH) + ev(LINK_DOWN, 1) + ev(LINK_UP, 1) + ev(KEYED, 5) + ev(SSID_SET),
    # Failures and losses: the driver recovers by itself.
    'hand_auth_refused': ev(AUTH_REFUSED, 1),
    'hand_keys_timed_out': ev(AUTH) + ev(LINK_UP) + ev(KEYS_TIMED_OUT, 5),
    'hand_no_network': ev(NO_NETWORK, 1),
    'hand_loss_after_the_join': ev(AUTH) + ev(LINK_UP) + ev(KEYED, 5) + ev(SSID_SET) + ev(DEAUTH_IND, 10),
    'hand_link_down_after_the_join': ev(AUTH) + ev(LINK_UP) + ev(KEYED, 5) + ev(LINK_DOWN, 15),
}

if __name__ == '__main__':
    out = HERE / 'seeds' / 'fuzz_cyw43_join'
    out.mkdir(parents=True, exist_ok=True)
    for name, data in SEEDS.items():
        (out / name).write_bytes(data)
    print(f'{len(SEEDS)} seeds in {out}')
