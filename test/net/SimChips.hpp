#pragma once
// The wired link chips as the simulation and host_node run them: a stack sized as the boards that carry them size it,
// and the bus in front of the chip (DeviceTime.hpp) - for the tests of a shared receive ring (SimSharedRing.hpp), and
// for host_node_w5500 / host_node_ch390, which put the same device in front of a TAP and the Linux kernel.

#include "DeviceTime.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650Registers.hpp"

#include <chrono>
#include <cstddef>

namespace NetSim {

using namespace std::chrono_literals;

// A device as the wired boards build one: a link chip with a receive ring of `RingBytes`, each frame `Record` octets
// more there, over a bus (DeviceSpec); the stack sized as theirs - a window of the ring's full frames, a shared
// arena, a backlog for every connection. `Shared`: the window shared among the receivers (linkRxBytes); on a CH390 as
// many receivers as it has frames take no turns (linkRxTurnsWhenFull).
template<std::size_t RingBytes, std::size_t Record, bool Shared>
struct ChipSizing : Kvasir::Net::BaseNetTraits {
    static constexpr std::size_t segmentPayload
      = 1448;   // an Ethernet MSS less the timestamp option
    static constexpr std::size_t                rx = RingBytes / (1514 + Record) * segmentPayload;
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections                = 20,
                                                    .listeners                  = 5,
                                                    .backlog                    = 20,
                                                    .rxBytes                    = rx,
                                                    .txBytes                    = 16384,
                                                    .rxKeepPacketBytes          = 512,
                                                    .rxChunks                   = 5,
                                                    .oooBlocks                  = 16,
                                                    .arenaBlocks                = 32,
                                                    .arenaBlockBytes            = 2048,
                                                    .arenaReservedBlocksPerConn = 1,
                                                    .arenaReservingConnections  = 8,
                                                    .arenaFloorBlocks           = 4,
                                                    .linkRxBytes                = Shared ? rx : 0,
                                                    .linkRxTurnsWhenFull        = Record != 8};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 32, .largeSlots = 2};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 6, .rxDatagrams = 16};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 24};
    // RFC 8985's tail loss probe and loss by time, on in the boards' traits.
    static constexpr Kvasir::Net::TcpFeatures features{.lossProbe = true};
};

// The two chips: a W5500 (16 KiB of ring in MACRAW mode, a 2-octet length before each frame) over a 62.5 MHz bus, a
// CH390 (13 KiB, 4 octets of header and 4 of check sequence) over a PIO master's 50 MHz (clk_sys / 5, a transfer's
// octets without a gap: chip_rp_common PioSpiProgram.hpp). What a segment and a pass cost outside the chip chain is
// MEASURED on the boards, not fitted: the processor's cycle counter over each pass of the main loop and over the
// drivers' processCommandQ in it, "outside" = the pass less the chain, its mean over seconds of steady upload/1,
// upload/8, echo/8 and idle, least squares over those windows of outside = perPass + segments received x
// perSegmentReceived + segments sent x perSegmentSent: W5500 26.3 / 23.8 / 46.7 us (no window further off than 7.7 us),
// CH390 37.7 / 20.2 / 56.0 us (2.4 us). Its caveats: "outside" holds whatever driver work lies outside processCommandQ
// and the counter's own few loads and stores; the segments sent are those with octets, so the uploads' acknowledgements
// are in perPass and perSegmentReceived; in the echoes received and sent move together, so perSegmentSent rests on
// uploads against echoes, and no download was measured. A pass that finds nothing asks the chip all the same: 17 us
// (W5500) and 7 us (CH390) of chain in the idle windows, which no cost here has. What the chain costs beside the octets
// - perRead, perWrite, perSegmentDelivered (the stack's onFrame, called from both drivers' receive chain) - is a fit,
// the measured ones fixed, to how often the boards' command queues cut a chain (`drv.chain_cuts`, theBoardsChainCuts in
// test_sim_ring_chips) and to what they move, against a client that sends as the boards' PC does (LinuxSender there)
// and acknowledges each segment of a download (AckEachPeerSizing). The uploads fix perRead + perSegmentDelivered, not
// how it splits: only the downloads' acknowledgements tell a frame's part from a segment's. The W5500's downloads hold
// its perRead at 52 us (6 % fast with 34). The CH390's three lie in a flat valley: 40 to 42, 5 to 11 and 24 to 28 us
// all meet every cell of the fit within 5 %. So perSegmentDelivered is no measure of onFrame, the same work on both.
// perTxPoll is not fitted either: one read of the transmit status, less than an idle pass's reads together, and no
// board cell tells 7 us from 25. Nor is the W5500's perWrite: a frame sent costs its driver 225 us of chain for 1514
// octets and 41 us for 66 (W5500_raw.hpp txCheckSent's `tx done`, SEND to its end seen, under load: the next frame's
// write), 32 us beside the octets, so 4 full frames end inside the queue's 1 ms - a board's downloads and 8 echoes are
// cut almost never. The deltas between versions of the stack are what is judged. Both send at 100 Mbit/s, and both hold
// two frames to send: the CH390's transmit memory has room for two packets, written one while the other is sent (CH390
// datasheet 8.4); the W5500's SEND sends its buffer up to Sn_TX_WR and SEND_OK says the SEND is complete (W5500
// datasheet Sn_CR SEND, Sn_IR SEND_OK), and its driver keeps one SEND in flight and writes one frame behind it
// (W5500_raw.hpp, the two-deep transmit pipeline). A wait for room is one read of the chip's status (Sn_TX_RD,
// TCR) a pass.
//
// The loop around the chip, as the drivers' poll() runs it: frames staged before the pass go first, then receive
// batches, while the pass's chip work is under the drivers' chipBudget of 2 ms (W5500_raw.hpp poll(),
// Ch390Raw.hpp Timings::chipBudget); the rest waits for the next pass, behind the application's turn. The W5500
// driver sends a frame (SEND) only once the one before is out (W5500 datasheet Sn_CR SEND, Sn_TX_RD), reading
// Sn_TX_RD on the bus until it is (W5500_raw.hpp txCheckSent), and gives the ring's room back once a batch
// (Sn_RX_RD written, then RECV: datasheet Sn_CR RECV, Sn_RX_RD). The CH390 moves its read pointer with every octet
// read (CH390 datasheet 5.44, MRCMD); its driver writes a frame, then reads TCR, and while TXREQ is still set (the
// frame before still going out, datasheet 5.3 TCR) leaves the frame's chain for the next pass instead of waiting on
// the bus (Ch390Raw.hpp txCheckRequest): the chain holds the loop up until then.
//
// Sending goes first whenever a frame is staged, but a receive turn is due 20 ms after the last one began (both
// drivers' rxTurnInterval): beside a source that is never done nothing would be read. It reads what the ring held when
// it began, not one batch; one that finds nothing costs the 17 us and 7 us of a look above.
//
// The CH390 reads its status every 500 ms besides, whatever is staged (Ch390Raw.hpp, Timings::statusPoll), and one
// batch with it: with no other turn due that is all a source that never lets the ring of staged frames run empty leaves
// of reception. Whether it does is a matter of the pass's 2 ms: the frames a source may have staged
// (PacketPool::sourceFrames, 10 here) of 1024 octets outlast them on the CH390 and leave the W5500 time for a batch.
// Hence its perWrite, 29.5 us where the fit alone would take 24 to 28: below that the ring runs empty in every pass,
// which it does not do. The stack's work for an octet of a datagram (perDatagramOctet) is what a source alone sends
// besides, one value for both chips, the same processor. By the octet and not by the datagram: an upload beside a flood
// of small ones keeps what it does only so.
//
// The 2 ms are asked only before a chain starts - a receive batch, or a transmit chain of at most 4 frames
// (W5500_raw.hpp txBatchMaxSends, Ch390Raw.hpp transmitBatchFrames) - and each call of the command queue works on a
// chain for 1 ms at most (processCommandQ in both): a batch of 8 full frames, about 2 ms of bus on the W5500, is cut
// and goes on in the next pass, after the application's turn.
struct Chip {
    char const* name;
    DeviceSpec  bus;
    bool        segment{
      false};   // its line a half-duplex segment shared with the peer (test_sim_ring_segment)
    // From a reset of the chip to the first frame after it, the link's negotiation the most of it: how long a source
    // on a board pauses for one.
    std::chrono::milliseconds bringUp{1600};
};

// A 10BASE-T1S device: a stack sized as one is (windows of 16 KiB, an arena of 1 KiB blocks, a staging ring of 12
// frames - a deeper one in front of a 10 Mbit/s line is only latency) and the LAN8650's receive buffer shared,
// `LinkRxBytes` of it (0: none, each connection offered its whole window).
template<std::size_t LinkRxBytes>
struct T1sSizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections                = 20,
                                                    .listeners                  = 5,
                                                    .backlog                    = 20,
                                                    .rxBytes                    = 16384,
                                                    .txBytes                    = 16384,
                                                    .rxKeepPacketBytes          = 512,
                                                    .rxChunks                   = 5,
                                                    .oooBlocks                  = 16,
                                                    .arenaBlocks                = 32,
                                                    .arenaBlockBytes            = 1024,
                                                    .arenaReservedBlocksPerConn = 1,
                                                    .arenaReservingConnections  = 8,
                                                    .arenaFloorBlocks           = 4,
                                                    .linkRxBytes                = LinkRxBytes,
                                                    .linkRxFills
                                                    = Kvasir::Tc6::Lan8650::receiveBufferFills};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 32, .largeSlots = 2};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 16};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 12};
    static constexpr Kvasir::Net::TcpFeatures   features{.lossProbe = true};
};

// Its chip, the LAN8650/1 over a TC6 SPI bus of 15.625 MHz: a 68-octet chunk carries 64 octets in 35 us, an exchange of
// up to 16 chunks costs ~70 us of the driver's own (docs/Net/Tc6.md) - a full frame two exchanges, the second folded
// into the octet's time: ~1 ms a full frame, against 1.2 ms on the line. Receive buffer: 48 buffers of 64 octets, a
// frame with its check sequence in whole buffers (two full frames, Lan8650Registers.hpp receiveBufferBytes); transmit
// memory two full frames (OA_BUFSTS TXC's reset value, 48 buffers: DS60001734F 11.1.8); the line is the segment, 10
// Mbit/s and half duplex (DS60001734F 2.1), its medium shared with the peer (`segment`). The loop exchanges chunks
// while either direction has work, for at most a chunk budget of 6 ms (Tc6Raw.hpp poll(), Timing::chunkBudget), and
// looks at the transmit credits every 50 us while a frame waits (Timing::backpressurePoll). The stack's own work per
// segment as first fitted on the CH390 (29 and 94 us; the CH390's own since measured).
constexpr Chip tc6{
  "tc6",
  {.byteTime           = 590ns,
    .perRead            = 70us,
    .perWrite           = 70us,
    .perPass            = 15us,
    .perSegmentReceived = 29us,
    .perSegmentSent     = 94us,
    .ringBytes          = 48 * 64,
    .recordBytes        = 4,
    .ringUnit           = 64,
    .readBatch          = 2,
    .txFrames           = 2,
    .lineByteTime       = 800ns,
    .perTxPoll          = 50us,
    .passBudget         = 6ms},
  true
};

constexpr Chip w5500{
  "w5500",
  {.byteTime            = 128ns,
    .perRead             = 52us,
    .perWrite            = 32us,
    .perPass             = 26300ns,
    .perSegmentReceived  = 23800ns,
    .perSegmentSent      = 46700ns,
    .perSegmentDelivered = 32us,
    .perDatagramOctet    = 24ns,
    .ringBytes           = 16384,
    .recordBytes         = 2,
    .readBatch           = 8,
    .txFrames            = 2,
    .lineByteTime        = 80ns,
    .perTxPoll           = 7us,
    .sendWait            = SendWait::spin,
    .passBudget          = 2ms,
    .sendFirst           = true,
    .freeAtBatchEnd      = true,
    .chainCut            = 1ms,
    .txChain             = 4,
    .batchOfItsStart     = true,
    .receiveEvery        = 20ms,
    .perEmptyTurn        = 17us}
};
constexpr Chip ch390{
  "ch390",
  {.byteTime            = 160ns,
    .perRead             = 42us,
    .perWrite            = 29500ns,
    .perPass             = 37700ns,
    .perSegmentReceived  = 20200ns,
    .perSegmentSent      = 56us,
    .perSegmentDelivered = 6us,
    .perDatagramOctet    = 24ns,
    .ringBytes           = 13312,
    .recordBytes         = 8,
    .readBatch           = 8,
    .txFrames            = 2,
    .lineByteTime        = 80ns,
    .perTxPoll           = 7us,
    .sendWait            = SendWait::nextPass,
    .passBudget          = 2ms,
    .sendFirst           = true,
    .chainCut            = 1ms,
    .txChain             = 4,
    .receiveEvery        = 20ms,
    .perEmptyTurn        = 7us,
    .statusEvery         = 500ms}
};

// A radio device: a stack sized as one on a CYW43439 is - sixteen connections with windows of 32 KiB out of an arena
// of 64 blocks of 2 KiB, 36 packets - and a staging ring of `Staged` frames in front of the chip, `Reserve` of them
// kept from TCP's new data (ServiceSizing::txStagingReserve).
template<std::size_t Staged, std::size_t Reserve = 0>
struct RadioSizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections                = 16,
                                                    .listeners                  = 6,
                                                    .backlog                    = 16,
                                                    .rxBytes                    = 32768,
                                                    .txBytes                    = 32768,
                                                    .rxKeepPacketBytes          = 512,
                                                    .rxChunks                   = 5,
                                                    .oooBlocks                  = 16,
                                                    .arenaBlocks                = 64,
                                                    .arenaBlockBytes            = 2048,
                                                    .arenaReservedBlocksPerConn = 1,
                                                    .arenaReservingConnections  = 8,
                                                    .arenaFloorBlocks           = 4};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 36, .largeSlots = 2};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 5, .rxDatagrams = 16};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames  = Staged,
                                                         .txStagingReserve = Reserve};
    static constexpr Kvasir::Net::TcpFeatures   features{.lossProbe = true};
};

// Its chip, the CYW43439 over a gSPI bus of 41.67 MHz (192 ns an octet; the chip's own limit is 50 MHz, CYW43439
// datasheet 4.2), and the air in front of it: one medium the device and its access point take turns on, at ~34.5
// Mbit/s, what the radio moves one way and both ways together. The chip's transmit buffers are its bus credit
// (DeviceSpec::creditFrames), learned from the frames the host reads: how many the firmware grants is in no datasheet,
// eight is a guess (the table also runs four and sixteen; Cyw43Ll.hpp takes a step of up to twenty).
// Its receive side holds what the host has not read yet - no ring the host's pace overflows (ringBytes 0). The loop
// reads for at most 2 ms a pass (Cyw43Raw.hpp pumpRx), then hands the staged frames over while the credit lasts
// (drainTx). The fixed costs of a frame are the bus's commands and status reads, a fit to the mixed load's numbers
// with the stack's work per segment as the CH390's was fitted then (23 and 84 us, the same processor; the CH390's
// measured ones split it into the chain's and the pass's, which this loop without chains does not).
constexpr Chip radio{
  "radio",
  {.byteTime           = 192ns,
    .perRead            = 40us,
    .perWrite           = 30us,
    .perPass            = 50us,
    .perSegmentReceived = 23us,
    .perSegmentSent     = 84us,
    .readBatch          = 16,
    .lineByteTime       = 232ns,
    .passBudget         = 2ms,
    .creditFrames       = 8},
  true
};

}   // namespace NetSim
