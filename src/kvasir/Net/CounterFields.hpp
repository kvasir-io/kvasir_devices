#pragma once
// Named counters without macros.
//
// A driver's health block is a plain struct of counters that something else -
// a log line, an admin reply, a diff against the last sample - has to walk by
// name. Writing those walks by hand is what makes them fall behind the struct;
// generating them from a preprocessor list works but costs the reader a macro
// expansion to understand what the type even contains.
//
// So the struct stays an ordinary struct, and states its own field table:
//
//   struct Health {
//       std::uint32_t send_timeouts{};
//       std::uint32_t spi_errors{};
//
//       static constexpr auto fields() {
//           return std::array{
//             CounterField<Health>{"send_timeouts", &Health::send_timeouts, "SEND_OK never came"},
//             CounterField<Health>{"spi_errors",    &Health::spi_errors,    "RX FIFO overruns"},
//           };
//       }
//   };
//
// `fields()` is a member function, so its body is a complete-class context and
// may take pointers to members declared above it; it is constexpr, so the walk
// below unrolls into exactly the code the hand-written version would have been.
// Adding a counter is two lines next to each other, and a field with no row in
// the table simply never appears in a report - which is visible right there in
// the struct, unlike a name that fell out of a macro list somewhere else.

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace Kvasir::Net {

// One named counter inside `Owner`. `Value` is the member's type: an ordinary
// counter is a `std::uint32_t`, but a record whose counters are compiled out
// holds no-op sinks instead, and the table describes those the same way.
template<typename Owner, typename Value = std::uint32_t>
struct CounterField {
    std::string_view name;
    Value Owner::*   value;
    std::string_view doc{};
    // Accounting counters MEASURE (chunk exchanges, frames moved); the rest
    // REPORT (a bounded wait fired, a word failed a check). The distinction
    // exists for the change reporter: an accounting counter moves on every
    // healthy pass, so logging its movement as a fault turns "a healthy
    // device is silent" into three critical lines per report interval -
    // which is how this flag was earned, on the first battery after
    // drv.chunks landed.
    bool accounting{false};
};

template<typename Record>
concept CounterRecord = requires {
    { Record::fields().size() } -> std::convertible_to<std::size_t>;
};

// The most text one counter takes in a dump, `<prefix><name> <value>\n` (TextWriter::putMetric): a value is 32
// bits, ten digits at most.
[[nodiscard]] constexpr std::size_t metricLineBytes(std::string_view prefix,
                                                    std::string_view name) {
    return prefix.size() + name.size() + 1 + 10 + 1;
}

// And every counter of a record: what a buffer has to hold for the whole table, whatever has been counted.
template<CounterRecord Record>
[[nodiscard]] constexpr std::size_t metricTextBytes(std::string_view prefix) {
    std::size_t bytes = 0;
    for(auto const& field : Record::fields()) { bytes += metricLineBytes(prefix, field.name); }
    return bytes;
}

// `f(name, value)`, `f(name, doc, value)`, or - when the callable takes the
// field itself - `f(field, value)`, for a visitor that needs the flags too.
// The field form is checked FIRST and the name forms use typed parameters at
// every call site, so a generic lambda cannot fall into the wrong overload
// unnoticed: it would take the field form, and `field.name` not compiling on
// a string_view is a loud error.
template<CounterRecord Record,
         typename Visitor>
constexpr void forEachCounter(Record const& record,
                              Visitor&&     visit) {
    for(auto const& field : Record::fields()) {
        if constexpr(std::invocable<Visitor&, decltype(field), std::uint32_t>) {
            visit(field, record.*field.value);
        } else if constexpr(std::invocable<Visitor&,
                                           std::string_view,
                                           std::string_view,
                                           std::uint32_t>)
        {
            visit(field.name, field.doc, record.*field.value);
        } else {
            visit(field.name, record.*field.value);
        }
    }
}

// Only what moved since `previous`. A healthy device is then silent, and
// anything that appears is worth reading.
template<CounterRecord Record,
         typename Visitor>
constexpr void forEachChangedCounter(Record const& record,
                                     Record const& previous,
                                     Visitor&&     visit) {
    for(auto const& field : Record::fields()) {
        if(record.*field.value == previous.*field.value) { continue; }
        if constexpr(std::invocable<Visitor&, decltype(field), std::uint32_t>) {
            visit(field, record.*field.value);
        } else if constexpr(std::invocable<Visitor&,
                                           std::string_view,
                                           std::string_view,
                                           std::uint32_t>)
        {
            visit(field.name, field.doc, record.*field.value);
        } else {
            visit(field.name, record.*field.value);
        }
    }
}

template<CounterRecord Record>
[[nodiscard]] constexpr bool countersDiffer(Record const& record,
                                            Record const& previous) {
    for(auto const& field : Record::fields()) {
        if(record.*field.value != previous.*field.value) { return true; }
    }
    return false;
}

}   // namespace Kvasir::Net
