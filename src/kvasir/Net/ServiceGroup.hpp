#pragma once
// ServiceGroup - the one list a main loop needs.
//
//   Kvasir::Net::ServiceGroup group{node, echo, sink, admin_reboot, led};
//   while(true) {
//       auto const tick = group.poll();
//       if(tick.ready) { group.serveAdmin(admin, tick.now); }
//   }
//
// What this replaces, and why it is a tuple of REFERENCES rather than a
// framework: `main.cpp` is deliberately a wiring diagram, and construction -
// with its explicit ports, classes and dependencies - stays exactly where it
// was. What was NOT worth keeping was that every service then appeared in up
// to three more places (the pump loop, the ready-gating decision, the admin
// handler list), and all three fail silently when forgotten: the wired DHCP
// servers "reported running and never bound" because their pump call was
// missing, and a `command()` left off the admin list answers `unknown
// command` on one build and works on another. Here those three lists are
// DERIVED from the one list, in declaration order, so they cannot disagree
// with it or with each other.
//
// What a member may look like (all checked at compile time, in this order):
//
//   void service(Tick const&)     the one shape - one argument carrying
//                                 now/ready/linkChanged, usually taken as a
//                                 template so the service names no clock
//
// and optionally:
//
//   static constexpr auto pump = Pump::always;
//       Run even while the link is down. This moves the "pumped OUTSIDE the
//       ready() branch, see comment" rule from the main loop's comments into
//       the type that needs it - reboot, provision fallback, the PLCA apply:
//       things whose reply already went out, or whose whole job is to run
//       precisely when the link is broken.
//
//   static constexpr bool reset_on_link_loss = true;   // plus void reset()
//       The group calls reset() when the link generation moved. The same
//       can't-be-forgotten property the per-service LinkEpoch gave, without
//       fifteen copies of the epoch preamble - and unlike the old central
//       reset list in main(), a service cannot be on the pump list and off
//       this one, because they are the same list.
//
//   bool command(CommandLine const&, Writer&)
//       Picked up by serveAdmin() and handed to the LineCommandServer, in
//       group order. Adding a service to the group is what registers its
//       command.

#include "kvasir/Net/Config.hpp"
#include "kvasir/Net/LineCommandServer.hpp"
#include "kvasir/Net/Node.hpp"

#include <tuple>
#include <utility>

namespace Kvasir::Net {

namespace Detail {

    template<typename S>
    consteval Pump pumpOf() {
        if constexpr(requires { S::pump; }) {
            return S::pump;
        } else {
            return Pump::whenReady;
        }
    }

    template<typename S>
    consteval bool resetsOnLinkLoss() {
        if constexpr(requires { S::resetOnLinkLoss; }) {
            return S::resetOnLinkLoss;
        } else {
            return false;
        }
    }

}   // namespace Detail

// The one accepted service shape, `service(Tick const&)`: no `service(now)`
// or `service()` beside it, so every service gets its time the same way.
template<typename S, typename TickT>
concept GroupService = requires(S& s, TickT const& tick) { s.service(tick); };

template<typename NodeT, typename... Services>
class ServiceGroup {
public:
    using Clock      = typename NodeT::Clock;
    using TickT      = Tick<Clock>;
    using time_point = typename Clock::time_point;

    // One named assert per property, so the diagnostic says which member and
    // what is missing rather than dumping the whole concept.
    static_assert((GroupService<Services,
                                TickT>
                   && ...),
                  "ServiceGroup: every member needs service(Tick const&) - a typo here used "
                  "to be a service that existed and never ran");
    static_assert(((!Detail::resetsOnLinkLoss<Services>() || requires(Services& s) { s.reset(); })
                   && ...),
                  "ServiceGroup: a member declares reset_on_link_loss but has no reset()");

    ServiceGroup(NodeT& node,
                 Services&... services)
      : node_{node}
      , services_{services...} {}

    ServiceGroup(ServiceGroup const&)            = delete;
    ServiceGroup& operator=(ServiceGroup const&) = delete;

    // One pass: the node (driver, stack, host services), then every member
    // in DECLARATION ORDER - the tuple order is the pump order, visible at
    // the construction site.
    //
    // always_inline is LOAD-BEARING, not decoration. This is the hottest
    // path in the image, and at -Os the outlined tuple walk cost the T1S
    // board 1 Mbit/s of measured download (7.8 -> 6.8, three runs each,
    // padding-swept; the hand-written loop it replaced got it back). Same
    // finding as the Tcp.hpp refactor: splitting the hot path costs real
    // throughput, and the attribute is what un-splits it.
    [[NET_ALWAYS_INLINE]] TickT poll() {
        auto const tick = node_.poll();
        dispatchAll(tick, std::index_sequence_for<Services...>{});
        return tick;
    }

    // The admin server's handler list, derived from the same list: every
    // member whose command() the server can call, in group order. `extra` is
    // for command-ONLY components (metrics, status, fault - things with no
    // per-pass work): they appear exactly once, here, so this is a second
    // parameter, not a second bookkeeping list.
    template<typename Admin,
             typename... Extra>
    void serveAdmin(Admin&       admin,
                    TickT const& tick,
                    Extra&... extra) {
        auto handlers = std::apply(
          [](auto&... services) { return std::tuple_cat(pickHandler<Admin>(services)...); },
          services_);
        std::apply([&](auto&... picked) { admin.service(tick, picked..., extra...); }, handlers);
    }

private:
    // A plain fold over std::get rather than std::apply: the apply/invoke
    // plumbing is exactly the indirection -Os declines to flatten, and this
    // is the hot path the always_inline note above is about.
    template<std::size_t... I>
    [[NET_ALWAYS_INLINE]] void dispatchAll(TickT const& tick,
                                           std::index_sequence<I...>) {
        (dispatch(std::get<I>(services_), tick), ...);
    }

    template<typename S>
    [[NET_ALWAYS_INLINE]] void dispatch(S&           service,
                                        TickT const& tick) {
        // Reset BEFORE the gate: the pass that notices the loss usually has
        // ready == false, and a reset that waited for ready would run against
        // the NEXT network's first pass instead of closing out the old one.
        if constexpr(Detail::resetsOnLinkLoss<S>()) {
            if(tick.linkChanged) { service.reset(); }
        }
        if(!tick.ready && Detail::pumpOf<S>() != Pump::always) { return; }
        service.service(tick);
    }

    template<typename Admin,
             typename S>
    static auto pickHandler(S& service) {
        if constexpr(CommandHandler<S, typename Admin::Writer>) {
            return std::tie(service);
        } else {
            return std::tuple<>{};
        }
    }

    NodeT&                   node_;
    std::tuple<Services&...> services_;
};

template<typename NodeT,
         typename... Services>
ServiceGroup(NodeT&,
             Services&...) -> ServiceGroup<NodeT,
                                           Services...>;

}   // namespace Kvasir::Net
