#pragma once
// LineReader<N> - accumulate bytes from a stream until a newline arrives.
//
// TCP is a byte stream: "met" and "rics\n" in two segments is entirely legal,
// and a reader that parses the first fragment on its own answers "usage" and
// closes. Every line-oriented thing on this stack - the admin server, a client
// reading a reply - has to hold partial input across service() passes, and
// this is that buffer, once.
//
//   LineReader<128> in;
//   if(auto const line = in.readLine(conn)) { parse(*line); }
//
// A line is returned without its terminator (LF, CR or CRLF). A buffer that
// fills without a newline is returned as a line too: it is the only other way
// a peer can be answered rather than waited on, and the alternative - a client
// that sends 200 bytes and no newline holding the slot until the idle deadline
// - is the worse failure. The returned view is valid until the next
// readLine().
//
// What follows the terminator is kept for the next readLine(): the admin
// server's token line and the command behind it arrive in one segment from
// `printf 'token\ncmd\n' | nc`. It is moved down at the start of that call, not
// when the line is handed out, which is what keeps the view valid until then.
// A CR that ends the buffer with its LF still in flight leaves that LF as an
// empty line, which every reader here skips.

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <string_view>

namespace Kvasir::Net {

template<std::size_t N>
class LineReader {
public:
    static constexpr std::size_t capacity = N;

    // Pull what the stream has, up to the room left; hand back a line if one
    // is complete. `stream` needs `receive(std::span<std::byte>) -> span`.
    template<typename Stream>
    [[nodiscard]] std::optional<std::string_view> readLine(Stream& stream) {
        if(consumed_ != 0) {
            std::copy(buf_.begin() + static_cast<std::ptrdiff_t>(consumed_),
                      buf_.begin() + static_cast<std::ptrdiff_t>(used_),
                      buf_.begin());
            used_ -= consumed_;
            consumed_ = 0;
        }
        auto const room = std::span{buf_}.subspan(used_);
        if(!room.empty()) { used_ += stream.receive(std::as_writable_bytes(room)).size(); }

        std::string_view const pending{buf_.data(), used_};
        auto const             eol = pending.find_first_of("\r\n");
        if(eol == std::string_view::npos) {
            if(used_ < buf_.size()) { return std::nullopt; }
            consumed_ = used_;
            return pending;
        }
        std::size_t end = eol + 1;
        if(pending[eol] == '\r' && end < used_ && pending[end] == '\n') { ++end; }
        consumed_ = end;
        return pending.substr(0, eol);
    }

    void clear() {
        used_     = 0;
        consumed_ = 0;
    }

    // Bytes held that no line returned so far has covered.
    [[nodiscard]] std::size_t pending() const { return used_ - consumed_; }

private:
    std::array<char, N> buf_{};
    std::size_t         used_{0};
    std::size_t         consumed_{0};
};

}   // namespace Kvasir::Net
