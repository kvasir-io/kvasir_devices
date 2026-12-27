# FragmentReassembly.hpp

## Purpose

IP fragment reassembly, with several datagrams in flight at once and fragments accepted in
any order. Shared by IPv4 and IPv6 — the two differ only in the address type and the width of
the identification field, so both instantiate this one template.

It is worth reading the two decisions it encodes, because both were made twice: the first
answer was wrong and the second was forced by measurement.

**Why more than one context.** Both layers used to keep exactly one: a single buffer plus a
single (source, id, protocol) triple. A fragment belonging to any other datagram counted as
fresh and *reset* that buffer, so two peers fragmenting at the same time destroyed each
other's traffic. Measured with `net_robustness.py frag-interleave`: 100% on the wired link,
where a switch delivers each datagram's fragments back-to-back so they rarely interleave, and
50% on WiFi, which genuinely interleaves them — exactly what a single-context reassembler
predicts for two concurrent senders.

**Why out-of-order is supported.** This used to require fragments in order from offset 0 and
drop anything else, defended in a comment as a considered trade. The CYW43439 radio link
refuted it: *every* two-fragment IPv6 datagram sent back-to-back arrived with the second
fragment first, so not one ever reassembled — `net_ipv6.py udp-frag` scored 0/5 and
injected pairs 0/10. Spacing the same two fragments 50 ms apart made it 10/10, which is what
identified reordering rather than loss. The in-order rule was never a trade against rare
traffic; on a wireless path it dropped all of it, and RFC 8200 §4.5 requires reassembly to
work regardless of arrival order.

The cost was smaller than the old comment feared: an 8-byte-granule bitmap of what has landed
(40 bytes per context at a 2560-byte buffer), not a per-context hole list. Fragment offsets
are 8-byte multiples in both IP versions by construction, so a granule is the natural unit.

## Key types / API

`FragmentReassembler` is parameterised on the address type, the identification width, the
number of contexts, the buffer size and the timeout. The IP layers hold an `IpReassemblerFor`,
which sizes it from the traits (`Traits::ipReassemblyContexts`, `ipReassemblyBytes`,
`ipReassembly`) and adds the step both receive paths share.

| Member | Meaning |
|---|---|
| `offer(src, id, proto, off, more, payload, now, tally)` | offer one fragment (`off` in bytes); returns the completed datagram when this fragment finished it, else an empty span. What became of the fragment is counted in the caller's `tally`, in exactly one of `fragmentsDropped` (refused) and `fragmentsHeld` (taken into a datagram still being put together, a repeat of a held piece included); the one that completes a datagram counts in neither. `reassemblyEvictions` is apart from that: a half-built datagram given up for this fragment's. A context past its deadline is reused, not swept - and is no eviction. |
| `IpReassemblerFor::reassemble(src, dst, id, proto, off, more, payload, now, stats)` | `offer` as both IP layers call it: the completed datagram as the `L4In` their `receive` returns, counting `stats.fragmentsDropped`, `stats.fragmentsHeld`, `stats.reassemblyEvictions` and `stats.fragmentsReassembled`, so the two layers share one copy instead of a line-for-line `reassemble` each. IPv4 converts its 8-byte offset units first; IPv6 sets `hopLimit` on the result. |

## Invariants & gotchas

Fragment reassembly is a classic source of remote memory-corruption bugs, so the bounds are
worth stating explicitly:

- Every fragment must end inside the buffer and start on a granule boundary.
- The total length is only ever taken from the fragment that clears the more-fragments flag,
  and a second, disagreeing final fragment abandons the datagram.
- A fragment reaching past an already known total is refused.
- **Completion is decided by checking the bitmap for full coverage**, never by a byte count —
  a crafted set of overlapping fragments can inflate a count but cannot fill a bitmap it has
  not covered.
- A reassembled datagram does not live in a frame packet, so paths that normally turn a
  received packet around (ICMP echo) must copy instead. See the containment test in
  `Icmp.hpp`.

## Known limitations

- Contexts and buffer size are fixed at compile time; a datagram larger than
  `ipReassemblyBytes` is refused rather than truncated.
- Delivering a reassembled datagram needs a large packet slot — `validateTraits` refuses a
  configuration with reassembly enabled and `packets.largeSlots == 0`, because every
  multi-fragment datagram would otherwise be silently dropped.

## See also

- [Ipv4](Ipv4.md), [Ipv6](Ipv6.md) — the two instantiations
- [Buffers](Buffers.md), [Packet](Packet.md)
- `test/net/test_fragment_reassembly.cpp`, `scripts/net_robustness.py`, `scripts/net_ipv6.py`
