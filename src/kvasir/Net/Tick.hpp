#pragma once

// Tick<Clock> - what one pass of the main loop learned, and the ONE argument
// every pumped component takes:
//
//   void service(Tick<Clock> const& tick);
//
// `now` is read once per pass, by Node::poll(), and handed down - not read
// again by every component (a clock read is an SPI-era habit that costs
// nothing here, but three components each reading their own `now` produced
// three different answers inside one pass, and one of them cached it).
//
// This used to live in Node.hpp, and the library components kept a bare
// `time_point now` parameter beside it "because that is how the host tests
// inject time". They do not: the tests' FuzzClock IS the stack's Clock - a
// static `current` that advance() moves - which is why the handles have read
// Clock::now() themselves all along and tested fine. A test builds a Tick
// from that clock (NetFuzz::tick()) exactly as Node builds one from the
// real one. Two conventions for one thing was the whole cost, so the second
// one is gone.

namespace Kvasir::Net {

template<typename Clock>
struct Tick {
    typename Clock::time_point now{};
    // The link is up and addressed: services may run.
    bool ready{false};
    // The link went away since the last pass (NetStack::link_generation moved).
    // Components watch this themselves through LinkEpoch; it is here for the
    // application's own "log it once" line.
    bool linkChanged{false};
    // This pass made progress: the driver's poll came back, and the stack does not hold the link silent (a
    // silent-link verdict stands until a frame arrives - LinkSilence.hpp, NetStack::linkSilenced). The stack's
    // liveness, per pass and never per clock: a Kvasir::Health check beats on it -
    //     if(tick.live) { Kvasir::Health::checkIn<NetCheck>(); }
    // A pass that never comes back (a wait with no bound) and a link the stack's own restarts did not bring back
    // both starve it; a link that is merely down (no cable, no access point) does not - the driver is retrying.
    bool live{false};
};

}   // namespace Kvasir::Net
