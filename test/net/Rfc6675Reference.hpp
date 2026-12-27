#pragma once
// RFC 6675 (SACK-based loss recovery), as its text has it, for a sender that knows nothing else: a reference the
// engine's recovery is held against (test_tcp_loss_grid.cpp). Written from the RFC alone - nothing of the stack is
// included or borrowed - and kept per octet (section 3: "keeping account of (marking) individual octets"), so that
// every rule reads as the RFC's sentence. Sequence numbers are octets of the stream from the start of the flight,
// one past the last octet where the RFC names an octet itself ("HighData" is the highest octet sent: here
// `sent - 1`); a test's flights are a few segments long.
//
// What it does not model: the retransmission timeout (section 5.1 - "NextSeg () is inappropriate during loss
// recovery after an RTO"), and the congestion window outside a recovery (RFC 5681; nothing is sent then unless data
// waits, and a test that compares rounds gives the flight at once). cwnd at the entry is RFC 5681's equation (4),
// which step (4.2) refers to: half the FlightSize, at least two segments.
//
// One departure, chosen by the caller (`Room`): step (C) as the RFC has it, a segment only "If cwnd - pipe >= 1 SMSS",
// or as the engine does it (Tcp::sackRecovery), a segment while `pipe` is below cwnd - the window's last fraction
// rounded up to a segment, the allowance a window counted in packets gives.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace KvasirTcpTest {

class Rfc6675Reference {
public:
    struct Range {
        std::uint32_t start{};
        std::uint32_t length{};
        bool          operator==(Range const&) const = default;
    };

    // Step (C)'s room: a whole segment (the RFC's text), or any, rounded up to a segment (the engine's).
    enum class Room { wholeSegment, roundedUp };

    // `smss`: SMSS (RFC 5681 section 2, options taken off); `sent`: the flight, all sent at once; `queued`: what
    // the application has handed over in all (new data for rule (2) beyond the flight).
    Rfc6675Reference(std::uint32_t smss,
                     std::uint32_t sent,
                     std::uint32_t queued,
                     Room          room)
      : smss_{smss}
      , sent_{sent}
      , queued_{queued}
      , room_{room}
      , sacked_(queued,
                false) {}

    // Section 5: one acknowledgement - cumulative up to `ack` (one past its last octet), with SACK `blocks` as
    // [left, right). Returns the segments the RFC sends in answer, in order.
    std::vector<Range> onAck(std::uint32_t                                ack,
                             std::vector<std::pair<std::uint32_t,
                                                   std::uint32_t>> const& blocks) {
        out_.clear();
        // Section 2: a duplicate acknowledgement is "a segment that arrives carrying a SACK block that identifies
        // previously unacknowledged and un-SACKed octets between HighACK and HighData" - asked before Update().
        bool duplicate = false;
        for(auto const& [left, right] : blocks) {
            for(std::uint32_t octet = std::max(left, highAck_); octet < std::min(right, sent_);
                ++octet)
            {
                if(!sacked_[octet]) { duplicate = true; }
            }
        }
        bool const cumulative = ack > highAck_;
        update(ack, blocks);   // "Upon the receipt of any ACK containing SACK information"
        if(cumulative) { dupAcks_ = 0; }   // "the TCP MUST reset DupAcks to zero"

        if(inRecovery_) {
            // (A) "An incoming cumulative ACK for a sequence number greater than RecoveryPoint signals the end of
            // loss recovery". RecoveryPoint is an octet; the acknowledgement names the next one expected.
            if(highAck_ > recoveryPoint_) {
                inRecovery_ = false;
                ++recoveries_;
                return out_;
            }
            // (B) Update () is done, SetPipe () is in step (C).
            stepC();
            return out_;
        }
        if(!duplicate) { return out_; }
        ++dupAcks_;
        // (1) "If DupAcks >= DupThresh, go to step (4)." (2) "If DupAcks < DupThresh but IsLost (HighACK + 1)
        // returns true".
        if(dupAcks_ >= dupThresh || isLost(highAck_)) {
            enterRecovery();
            return out_;
        }
        // (3) Limited transmit: new data only, governed by pipe.
        highRxt_
          = highAck_ == 0 ? std::nullopt : std::optional<std::uint32_t>{highAck_ - 1U};   // (3.1)
        for(;;) {
            std::uint32_t const pipe = setPipe();                           // (3.2)
            if(cwndBefore_ < pipe + smss_ || sent_ >= queued_) { break; }   // (3.3)
            std::uint32_t const length = std::min(smss_, queued_ - sent_);
            out_.push_back(Range{sent_, length});
            sent_ += length;
        }
        return out_;
    }

    // The window outside a recovery, for step (3)'s limited transmit; the entry takes RFC 5681's equation (4).
    void setWindowBefore(std::uint32_t cwnd) { cwndBefore_ = cwnd; }

    [[nodiscard]] bool inRecovery() const { return inRecovery_; }

    [[nodiscard]] unsigned recoveries() const { return recoveries_; }

    [[nodiscard]] std::uint32_t cwnd() const { return cwnd_; }

    [[nodiscard]] std::uint32_t highAck() const { return highAck_; }

    [[nodiscard]] std::uint32_t sent() const { return sent_; }

    // DupThresh: "Per [RFC5681], this threshold is defined to be 3 duplicate acknowledgments."
    static constexpr unsigned dupThresh = 3;

private:
    // Update (): "each octet that is cumulatively ACKed or SACKed should be marked accordingly".
    void update(std::uint32_t                                ack,
                std::vector<std::pair<std::uint32_t,
                                      std::uint32_t>> const& blocks) {
        highAck_ = std::max(highAck_, std::min(ack, sent_));
        for(auto const& [left, right] : blocks) {
            for(std::uint32_t octet = left; octet < std::min(right, sent_); ++octet) {
                sacked_[octet] = true;
            }
        }
    }

    [[nodiscard]] bool acked(std::uint32_t octet) const {
        return octet < highAck_ || sacked_[octet];
    }

    // IsLost (SeqNum): "true when either DupThresh discontiguous SACKed sequences have arrived above 'SeqNum' or
    // more than (DupThresh - 1) * SMSS bytes with sequence numbers greater than 'SeqNum' have been SACKed".
    [[nodiscard]] bool isLost(std::uint32_t seqNum) const {
        unsigned      runs  = 0;
        std::uint32_t bytes = 0;
        bool          in    = false;
        for(std::uint32_t octet = seqNum + 1U; octet < sent_; ++octet) {
            bool const s = octet >= highAck_ && sacked_[octet];
            if(s) {
                ++bytes;
                if(!in) { ++runs; }
            }
            in = s;
        }
        return runs >= dupThresh || bytes > (dupThresh - 1U) * smss_;
    }

    // SetPipe (): for each octet between HighACK and HighData not SACKed, "(a) If IsLost (S1) returns false: Pipe
    // is incremented by 1 octet. (b) If S1 <= HighRxt: Pipe is incremented by 1 octet."
    [[nodiscard]] std::uint32_t setPipe() const {
        std::uint32_t pipe = 0;
        for(std::uint32_t octet = highAck_; octet < sent_; ++octet) {
            if(acked(octet)) { continue; }
            if(!isLost(octet)) { ++pipe; }
            if(highRxt_ && octet <= *highRxt_) { ++pipe; }
        }
        return pipe;
    }

    // The highest octet covered by any received SACK.
    [[nodiscard]] std::optional<std::uint32_t> highestSacked() const {
        for(std::uint32_t octet = sent_; octet > highAck_; --octet) {
            if(sacked_[octet - 1U]) { return octet - 1U; }
        }
        return std::nullopt;
    }

    // A segment of up to SMSS octets from `start`. Section 3 keeps no segment edges; a segment that ran into
    // octets the peer holds would send them again, so it ends before them, and at what was sent.
    [[nodiscard]] Range segmentFrom(std::uint32_t start) const {
        std::uint32_t end = start;
        while(end < sent_ && end - start < smss_ && !acked(end)) { ++end; }
        return Range{start, end - start};
    }

    // NextSeg (), rules (1) to (5). `rule` says which one returned the range.
    [[nodiscard]] std::optional<Range> nextSeg(int& rule) const {
        auto const top = highestSacked();
        // (1) "a smallest unSACKed sequence number 'S2'" with (1.a) S2 > HighRxt, (1.b) S2 < the highest octet
        // covered by any received SACK, (1.c) IsLost (S2).
        if(top) {
            for(std::uint32_t s2 = highAck_; s2 < *top; ++s2) {
                if(acked(s2) || (highRxt_ && s2 <= *highRxt_)) { continue; }
                if(isLost(s2)) {
                    rule = 1;
                    return segmentFrom(s2);
                }
            }
        }
        // (2) "available unsent data and the receiver's advertised window allows" (the window here always does).
        if(sent_ < queued_) {
            rule = 2;
            return Range{sent_, std::min(smss_, queued_ - sent_)};
        }
        // (3) "an unSACKed sequence number 'S3' that meets the criteria ... (1.a) and (1.b)".
        if(top) {
            for(std::uint32_t s3 = highAck_; s3 < *top; ++s3) {
                if(acked(s3) || (highRxt_ && s3 <= *highRxt_)) { continue; }
                rule = 3;
                return segmentFrom(s3);
            }
        }
        // (4) "If HighACK is greater than RescueRxt (or RescueRxt is undefined), then one segment of up to SMSS
        // octets that MUST include the highest outstanding unSACKed sequence number". HighACK is the highest octet
        // cumulatively acknowledged: one below `highAck_`.
        if(!rescueRxt_ || (highAck_ != 0 && highAck_ - 1U > *rescueRxt_)) {
            for(std::uint32_t octet = sent_; octet > highAck_; --octet) {
                if(acked(octet - 1U)) { continue; }
                std::uint32_t start = octet - 1U;
                while(start > highAck_ && octet - start < smss_ && !acked(start - 1U)) { --start; }
                rule = 4;
                return Range{start, octet - start};
            }
        }
        return std::nullopt;   // (5)
    }

    // Step (4): fast retransmit, and the entry.
    void enterRecovery() {
        inRecovery_    = true;
        recoveryPoint_ = sent_ - 1U;   // (4.1) RecoveryPoint = HighData
        // (4.2) "ssthresh = cwnd = (FlightSize / 2)" - "per [RFC5681]": its equation (4), max (FlightSize / 2,
        // 2*SMSS).
        std::uint32_t const flightSize = sent_ - highAck_;
        cwnd_                          = std::max(flightSize / 2U, 2U * smss_);
        // (4.3) "Retransmit the first data segment presumed dropped -- the segment starting with sequence number
        // HighACK + 1" (the first octet not acknowledged), and "set both HighRxt and RescueRxt to the highest
        // sequence number in the retransmitted segment".
        Range const first = segmentFrom(highAck_);
        out_.push_back(first);
        highRxt_   = first.start + first.length - 1U;
        rescueRxt_ = highRxt_;
        stepC();   // (4.4), (4.5)
    }

    // (C) "If cwnd - pipe >= 1 SMSS, the sender SHOULD transmit one or more segments" - or, rounded up, while
    // `pipe` is below cwnd.
    [[nodiscard]] bool roomFor(std::uint32_t pipe) const {
        return room_ == Room::wholeSegment ? cwnd_ >= pipe + smss_ : cwnd_ > pipe;
    }

    void stepC() {
        std::uint32_t pipe = setPipe();
        while(roomFor(pipe)) {
            int        rule = 0;
            auto const next = nextSeg(rule);   // (C.1)
            if(!next || next->length == 0) { return; }
            out_.push_back(*next);
            std::uint32_t const last = next->start + next->length - 1U;
            if(next->start < sent_ && rule != 4) {   // (C.2)
                highRxt_ = std::max(highRxt_.value_or(0U), last);
            }
            if(rule == 4) { rescueRxt_ = recoveryPoint_; }   // "and RescueRxt set to RecoveryPoint"
            if(last >= sent_) { sent_ = last + 1U; }         // (C.3)
            pipe += next->length;                            // (C.4)
        }
    }

    std::uint32_t                smss_;
    std::uint32_t                sent_;   // HighData + 1
    std::uint32_t                queued_;
    Room                         room_;
    std::vector<bool>            sacked_;
    std::uint32_t                highAck_{0};   // one past the octets cumulatively acknowledged
    std::optional<std::uint32_t> highRxt_{};
    std::optional<std::uint32_t> rescueRxt_{};
    std::uint32_t                recoveryPoint_{0};
    std::uint32_t                cwnd_{0};
    std::uint32_t                cwndBefore_{0};
    unsigned                     dupAcks_{0};
    unsigned                     recoveries_{0};
    bool                         inRecovery_{false};
    std::vector<Range>           out_;   // what the acknowledgement being taken in sends
};

}   // namespace KvasirTcpTest
