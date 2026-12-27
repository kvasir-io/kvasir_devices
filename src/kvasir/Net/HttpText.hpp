#pragma once
// The text handling an HTTP server needs and nothing else: split a request
// line, find Content-Length, find where the headers end, pull one field out of
// a form body, and escape text on its way into a page.
//
// These are pure functions over string_views. There is no server here, no
// socket and no buffer ownership - that lives in the application, because what
// a device serves is its own business. What is NOT the application's business
// is percent-decoding and HTML escaping: those are the two places where bytes
// that arrived from outside decide what the parser does next, and they belong
// somewhere a host test can hammer them.
//
// This is a deliberately small subset of RFC 9112. There is no chunked
// transfer coding, no header continuation, no multipart, no keep-alive
// bookkeeping: a provisioning page is one request and one response on a
// connection that then closes. Anything more would be parsing surface added
// for no caller.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace Kvasir::Net { namespace http {

    // A conservative cap. The request line of anything this serves is a few
    // dozen bytes; a longer one is either an attack or a client that has
    // confused this for a real web server, and both deserve the same answer.
    inline constexpr std::size_t maxRequestLine = 256;

    struct RequestLine {
        std::string_view method{};
        std::string_view target{};
        std::string_view version{};
    };

    // The bytes of `line` up to the first CR or LF, whichever comes first.
    // The most header lines a request may carry before it is refused.
    inline constexpr std::size_t maxHeaderLines = 64;

    [[nodiscard]] constexpr std::string_view firstLine(std::string_view buffer) {
        return buffer.substr(0, buffer.find_first_of("\r\n"));
    }

    // "GET /status HTTP/1.1" -> the three words.
    //
    // Rejects anything whose target does not start with '/'. An absolute-form
    // target ("GET http://host/path") is legal in RFC 9112 for proxies; this
    // is not a proxy, and accepting one would mean the redirect below could be
    // pointed at somebody else's host.
    [[nodiscard]] constexpr std::optional<RequestLine> parseRequestLine(std::string_view buffer) {
        auto const line = firstLine(buffer);
        if(line.empty() || line.size() > maxRequestLine) { return std::nullopt; }

        auto const first = line.find(' ');
        if(first == std::string_view::npos || first == 0) { return std::nullopt; }
        auto const second = line.find(' ', first + 1);
        if(second == std::string_view::npos || second == first + 1) { return std::nullopt; }

        RequestLine out{.method  = line.substr(0, first),
                        .target  = line.substr(first + 1, second - first - 1),
                        .version = line.substr(second + 1)};
        if(!out.target.starts_with('/')) { return std::nullopt; }
        // RFC 9112 section 2.3: "HTTP/1.0" or "HTTP/1.1" - anything else is
        // not a request this serves. And a method is a token (section 3.1):
        // upper-case letters, nothing else in practice. Both used to be
        // accepted unexamined, so "GET / BANANA" parsed.
        if(out.version != "HTTP/1.1" && out.version != "HTTP/1.0") { return std::nullopt; }
        if(out.method.size() > 8) { return std::nullopt; }
        for(char const c : out.method) {
            if(c < 'A' || c > 'Z') { return std::nullopt; }
        }
        return out;
    }

    // The path part of a target, with any query string removed.
    [[nodiscard]] constexpr std::string_view pathOf(std::string_view target) {
        return target.substr(0, target.find_first_of("?#"));
    }

    // Where the header block ends, as an index just past the blank line.
    //
    // Both CRLFCRLF and the bare LFLF that hand-typed requests and some tools
    // produce. Being strict here would mean a request that every other server
    // accepts hanging until the idle deadline, which reads as "the device is
    // broken" rather than "the request was malformed".
    [[nodiscard]] constexpr std::optional<std::size_t> headersEnd(std::string_view buffer) {
        auto const crlf = buffer.find("\r\n\r\n");
        auto const lf   = buffer.find("\n\n");
        if(crlf != std::string_view::npos && (lf == std::string_view::npos || crlf + 2 <= lf)) {
            return crlf + 4;
        }
        if(lf != std::string_view::npos) { return lf + 2; }
        return std::nullopt;
    }

    [[nodiscard]] constexpr bool equalIgnoringCase(std::string_view a,
                                                   std::string_view b) {
        if(a.size() != b.size()) { return false; }
        for(std::size_t i = 0; i < a.size(); ++i) {
            char const ca = (a[i] >= 'A' && a[i] <= 'Z') ? static_cast<char>(a[i] + 32) : a[i];
            char const cb = (b[i] >= 'A' && b[i] <= 'Z') ? static_cast<char>(b[i] + 32) : b[i];
            if(ca != cb) { return false; }
        }
        return true;
    }

    // Content-Length, if the header block carries one.
    //
    // Returns nothing both for "absent" and for "present but not a number this
    // can represent". The caller treats them the same - it will not read a body
    // - which is the safe direction: a length that overflowed would otherwise
    // become a small number and the rest of the body would be parsed as the
    // next request.
    //
    // RFC 9112 section 6.3: a message with a Transfer-Encoding is not framed
    // by Content-Length at all, and two differing Content-Length fields are
    // an error - both are the shapes of request smuggling, and both used to
    // be invisible through this helper (first value won). Either returns
    // nothing, which the caller treats as "no body to read". The header block
    // is also capped at MaxHeaderLines, because nothing bounded it.
    [[nodiscard]] constexpr std::optional<std::size_t> contentLength(std::string_view headers) {
        constexpr std::string_view name{"content-length"};
        constexpr std::string_view chunked{"transfer-encoding"};
        std::optional<std::size_t> found;
        std::string_view           rest  = headers;
        std::size_t                lines = 0;
        while(!rest.empty()) {
            if(++lines > maxHeaderLines) { return std::nullopt; }
            auto const eol  = rest.find('\n');
            auto const line = rest.substr(0, eol == std::string_view::npos ? rest.size() : eol);
            rest = eol == std::string_view::npos ? std::string_view{} : rest.substr(eol + 1);

            auto const colon = line.find(':');
            if(colon == std::string_view::npos) { continue; }
            if(equalIgnoringCase(line.substr(0, colon), chunked)) { return std::nullopt; }
            if(!equalIgnoringCase(line.substr(0, colon), name)) { continue; }

            auto value = line.substr(colon + 1);
            while(!value.empty() && (value.front() == ' ' || value.front() == '\t')) {
                value.remove_prefix(1);
            }
            while(!value.empty() && (value.back() == ' ' || value.back() == '\r')) {
                value.remove_suffix(1);
            }
            if(value.empty()) { return std::nullopt; }

            std::size_t parsed = 0;
            for(char const c : value) {
                if(c < '0' || c > '9') { return std::nullopt; }
                // Bounded well below SIZE_MAX: nothing this serves has a body
                // anywhere near it, and stopping here means the multiply
                // cannot wrap.
                if(parsed > (1U << 20)) { return std::nullopt; }
                parsed = parsed * 10 + static_cast<std::size_t>(c - '0');
            }
            if(found && *found != parsed) { return std::nullopt; }   // conflicting duplicates
            found = parsed;
        }
        return found;
    }

    // One field out of an application/x-www-form-urlencoded body.
    //
    // Why this reports WHY it failed rather than just returning nothing: the
    // two ways it can fail need different words in front of a person. "That
    // passphrase is too long for this device" is actionable; "could not read
    // the form" is not, and silently truncating instead - which is the obvious
    // shortcut - is how a 96-byte command buffer once accepted a passphrase,
    // reported success, and joined nothing.
    struct Field {
        enum class Status : std::uint8_t { ok, absent, tooLong, badEscape };

        std::string_view value{};
        Status           status{Status::absent};

        [[nodiscard]] constexpr explicit operator bool() const { return status == Status::ok; }
    };

    [[nodiscard]] constexpr std::optional<std::uint8_t> hexNibble(char c) {
        if(c >= '0' && c <= '9') { return static_cast<std::uint8_t>(c - '0'); }
        if(c >= 'a' && c <= 'f') { return static_cast<std::uint8_t>(c - 'a' + 10); }
        if(c >= 'A' && c <= 'F') { return static_cast<std::uint8_t>(c - 'A' + 10); }
        return std::nullopt;
    }

    // The decoded value is written into `out` and the returned view points at
    // it, so `out` must outlive the result.
    [[nodiscard]] constexpr Field formField(std::string_view body,
                                            std::string_view key,
                                            std::span<char>  out) {
        // Find `key=` at a field boundary. Searching for the bare substring
        // would match "pass" inside "bypass=", which is the kind of thing that
        // works on every form anyone tries and then does not.
        std::size_t at = 0;
        while(true) {
            if(body.substr(at).starts_with(key) && body.size() > at + key.size()
               && body[at + key.size()] == '=')
            {
                break;
            }
            // Only ever resumes just past an '&', so every position tried is a
            // field start - there is no separate boundary test to get wrong.
            auto const next = body.find('&', at);
            if(next == std::string_view::npos) { return {.status = Field::Status::absent}; }
            at = next + 1;
        }

        auto encoded = body.substr(at + key.size() + 1);
        encoded      = encoded.substr(0, encoded.find('&'));

        std::size_t written = 0;
        for(std::size_t i = 0; i < encoded.size(); ++i) {
            char c = encoded[i];
            if(c == '+') {
                c = ' ';
            } else if(c == '%') {
                if(i + 2 >= encoded.size()) { return {.status = Field::Status::badEscape}; }
                auto const hi = hexNibble(encoded[i + 1]);
                auto const lo = hexNibble(encoded[i + 2]);
                if(!hi || !lo) { return {.status = Field::Status::badEscape}; }
                c = static_cast<char>((*hi << 4) | *lo);
                i += 2;
            }
            if(written >= out.size()) { return {.status = Field::Status::tooLong}; }
            out[written++] = c;
        }
        return {
          .value  = std::string_view{out.data(), written},
          .status = Field::Status::ok
        };
    }

    // Anything that reaches a `put(std::string_view)`.
    template<typename S>
    concept TextSink = requires(S& sink, std::string_view text) { sink.put(text); };

    // Write `text` into a page.
    //
    // Five characters, and all five matter: & first (so the escapes this very
    // function writes are not re-escaped), then < and > which end an element,
    // then the two quote forms which end an attribute. An SSID is 32 bytes
    // chosen by whoever put the access point there and this is the only thing
    // between those bytes and the document.
    template<TextSink S>
    constexpr void putEscaped(S&               sink,
                              std::string_view text) {
        std::size_t plain = 0;
        auto const  flush = [&](std::size_t upto) {
            if(upto > plain) { sink.put(text.substr(plain, upto - plain)); }
        };
        for(std::size_t i = 0; i < text.size(); ++i) {
            std::string_view replacement{};
            switch(text[i]) {
            case '&':  replacement = "&amp;"; break;
            case '<':  replacement = "&lt;"; break;
            case '>':  replacement = "&gt;"; break;
            case '"':  replacement = "&quot;"; break;
            case '\'': replacement = "&#39;"; break;
            default:   continue;
            }
            flush(i);
            sink.put(replacement);
            plain = i + 1;
        }
        flush(text.size());
    }

}}   // namespace Kvasir::Net::http
