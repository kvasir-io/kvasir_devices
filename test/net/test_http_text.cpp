// Tests for HttpText.hpp - the request-line split, Content-Length, the form
// decoder and the HTML escaper.
//
// Two of these carry weight beyond "does it parse". `form_field` is where a
// passphrase typed into a browser becomes bytes handed to the radio, and
// truncating it silently is a failure mode this project has already shipped
// once (a 96-byte command buffer that accepted a long passphrase, reported
// success and joined nothing). `put_escaped` is the only thing between a
// 32-byte SSID chosen by a stranger and the document a person is looking at.

#include "kvasir/Net/HttpText.hpp"

#include <array>
#include <cstdio>
#include <string>
#include <string_view>

using namespace Kvasir::Net::http;
using Status = Field::Status;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-68s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// The shape TextWriter presents, which is what the portal actually escapes
// into. Nothing else about TextWriter is needed here.
struct Sink {
    std::string text;

    void put(std::string_view s) { text += s; }
};

std::string escaped(std::string_view in) {
    Sink sink{};
    putEscaped(sink, in);
    return sink.text;
}

template<std::size_t N = 64>
Field fieldOf(std::string_view body,
              std::string_view key) {
    static std::array<char, N> out{};
    return formField(body, key, out);
}

}   // namespace

// Everything here is constant-expression material, so the happy paths are also
// proved at compile time - which is what shows no branch relies on undefined
// behaviour to reach its answer.
constexpr bool requestLineParsesAtCompileTime() {
    auto const line = parseRequestLine("GET /status?x=1 HTTP/1.1\r\nHost: a\r\n\r\n");
    return line && line->method == "GET" && line->target == "/status?x=1"
        && line->version == "HTTP/1.1" && pathOf(line->target) == "/status";
}

static_assert(requestLineParsesAtCompileTime());
static_assert(contentLength("Content-Length: 42\r\n\r\n") == 42U);
static_assert(!contentLength("Host: a\r\n\r\n").has_value());
// RFC 9112 section 6.3: conflicting duplicates are an error, agreeing ones are
// fine, and a Transfer-Encoding means the length is not the framing at all.
static_assert(!contentLength("Content-Length: 4\r\nContent-Length: 9\r\n\r\n").has_value());
static_assert(contentLength("Content-Length: 4\r\nContent-Length: 4\r\n\r\n") == 4U);
static_assert(
  !contentLength("Transfer-Encoding: chunked\r\nContent-Length: 4\r\n\r\n").has_value());
// Method and version are validated: "GET / BANANA" used to parse.
static_assert(!parseRequestLine("GET / BANANA").has_value());
static_assert(!parseRequestLine("GET / HTTP/2.0").has_value());
static_assert(!parseRequestLine("get / HTTP/1.1").has_value());
static_assert(parseRequestLine("GET / HTTP/1.0").has_value());
static_assert(parseRequestLine("POST /save HTTP/1.1").has_value());

int main() {
    std::printf("http text helpers\n");

    // ---- the request line ------------------------------------------------
    {
        // Run-time buffers, as a request arrives: g++ 16.2 (-std=gnu++26) folds `auto const x =
        // parseRequestLine("literal")` at compile time into a value without the result (the same
        // call in a constexpr variable, or on a run-time view, is right; clang is right in all three).
        std::string const getText{"GET / HTTP/1.1\r\n"};
        auto const        get = parseRequestLine(getText);
        check(get && get->method == "GET" && get->target == "/", "a bare GET parses");

        std::string const postText{"POST /connect HTTP/1.1\r\nHost: x\r\n\r\nssid=a"};
        auto const        post = parseRequestLine(postText);
        check(post && post->method == "POST" && post->target == "/connect",
              "the request line stops at the first CRLF");

        std::string const lfText{"GET / HTTP/1.1\n"};
        check(parseRequestLine(lfText).has_value(), "a bare LF terminates the request line too");
        check(!parseRequestLine("").has_value(), "an empty buffer is refused");
        check(!parseRequestLine("GET\r\n").has_value(), "a one-word line is refused");
        check(!parseRequestLine("GET /\r\n").has_value(), "a missing version is refused");
        check(!parseRequestLine(" / HTTP/1.1\r\n").has_value(), "an empty method is refused");
        check(!parseRequestLine("GET  HTTP/1.1\r\n").has_value(), "an empty target is refused");
        check(!parseRequestLine("GET status HTTP/1.1\r\n").has_value(),
              "a target that is not a path is refused");
        // A proxy would accept this; this is not a proxy, and honouring it
        // would let a request name somebody else's host.
        check(!parseRequestLine("GET http://elsewhere/ HTTP/1.1\r\n").has_value(),
              "absolute-form targets are refused");

        std::string const huge = "GET /" + std::string(maxRequestLine, 'a') + " HTTP/1.1\r\n";
        check(!parseRequestLine(huge).has_value(), "an over-long request line is refused");
    }

    // ---- paths -----------------------------------------------------------
    {
        check(pathOf("/status") == "/status", "a path with no query is unchanged");
        check(pathOf("/status?x=1&y=2") == "/status", "a query string is cut off");
        check(pathOf("/status#frag") == "/status", "a fragment is cut off");
        check(pathOf("/") == "/", "the root path survives");
    }

    // ---- header block end ------------------------------------------------
    {
        check(headersEnd("GET / HTTP/1.1\r\n\r\n") == 18U, "CRLFCRLF ends the headers");
        check(headersEnd("GET / HTTP/1.1\n\n") == 16U, "LFLF ends the headers");
        check(!headersEnd("GET / HTTP/1.1\r\nHost: x\r\n").has_value(),
              "an incomplete header block is not complete");
        check(headersEnd("a\n\nb\r\n\r\n") == 3U, "the FIRST blank line wins, whichever form");
        check(headersEnd("a\r\n\r\n\n\n") == 5U, "and again with the forms the other way round");
    }

    // ---- Content-Length --------------------------------------------------
    {
        check(contentLength("Host: x\r\nContent-Length: 7\r\n\r\n") == 7U,
              "content-length is found among other headers");
        check(contentLength("content-length:12\r\n\r\n") == 12U,
              "the header name is case insensitive and the space optional");
        check(contentLength("Content-Length:  \t 5 \r\n\r\n") == 5U,
              "surrounding whitespace is stripped");
        check(!contentLength("Content-Length: abc\r\n\r\n").has_value(),
              "a non-numeric length is refused");
        check(!contentLength("Content-Length: \r\n\r\n").has_value(), "an empty length is refused");
        check(!contentLength("Content-Length: 99999999999999999999\r\n\r\n").has_value(),
              "a length too large to represent is refused rather than wrapped");
        check(!contentLength("X-Content-Length: 5\r\n\r\n").has_value(),
              "a header that merely ends in the name does not match");
    }

    // ---- form fields -----------------------------------------------------
    {
        auto const a = fieldOf("ssid=home&pass=secret", "ssid");
        check(a && a.value == "home", "the first field is found");
        auto const b = fieldOf("ssid=home&pass=secret", "pass");
        check(b && b.value == "secret", "a later field is found");

        auto const only = fieldOf("pass=x", "pass");
        check(only && only.value == "x", "a lone field is found");

        auto const empty = fieldOf("ssid=&pass=x", "ssid");
        check(empty && empty.value.empty(), "an empty value is a value, not an absence");

        check(fieldOf("ssid=a", "pass").status == Status::absent, "a missing field says absent");
        check(fieldOf("", "pass").status == Status::absent, "an empty body says absent");
        check(fieldOf("pass", "pass").status == Status::absent,
              "a field name with no '=' is not a field");

        // The reason the search walks '&' boundaries instead of substring
        // matching: this would otherwise return "wrong".
        check(fieldOf("bypass=wrong&pass=right", "pass").value == "right",
              "a field name inside another name does not match");
        check(fieldOf("passphrase=wrong&pass=right", "pass").value == "right",
              "a field name that PREFIXES another name does not match");
    }

    // ---- percent decoding ------------------------------------------------
    {
        check(fieldOf("pass=a%20b", "pass").value == "a b", "%20 decodes to a space");
        check(fieldOf("pass=a+b", "pass").value == "a b", "'+' decodes to a space");
        check(fieldOf("pass=%26%3D%25", "pass").value == "&=%",
              "the separators themselves survive encoding");
        check(fieldOf("pass=%2f%2F", "pass").value == "//", "hex digits in either case");
        check(fieldOf("pass=%c3%a4", "pass").value == "\xc3\xa4", "bytes above 0x7f decode");

        check(fieldOf("pass=a%", "pass").status == Status::badEscape,
              "a '%' at the very end is refused");
        check(fieldOf("pass=a%4", "pass").status == Status::badEscape,
              "a truncated escape is refused");
        check(fieldOf("pass=a%zz", "pass").status == Status::badEscape,
              "a non-hex escape is refused");
        // The escape must not be allowed to reach past its own field either.
        check(fieldOf("pass=%4&ssid=1", "pass").status == Status::badEscape,
              "an escape cut off by the next field is refused, not continued into it");
    }

    // ---- too long --------------------------------------------------------
    {
        // Refused, NOT truncated: a passphrase that is quietly cut short joins
        // nothing and says it succeeded.
        std::array<char, 4> small{};
        check(formField("pass=12345", "pass", small).status == Status::tooLong,
              "a value that does not fit is refused rather than truncated");
        check(formField("pass=1234", "pass", small).value == "1234",
              "a value that exactly fits is accepted");
        std::array<char, 0> none{};
        check(formField("pass=1", "pass", none).status == Status::tooLong,
              "a zero-length buffer refuses any value");
        check(formField("pass=", "pass", none).status == Status::ok,
              "a zero-length buffer still accepts an empty value");
    }

    // ---- escaping --------------------------------------------------------
    {
        check(escaped("plain") == "plain", "text with nothing to escape is copied through");
        check(escaped("<script>") == "&lt;script&gt;", "angle brackets are escaped");
        check(escaped("a&b") == "a&amp;b", "ampersands are escaped");
        check(escaped("\"x\"") == "&quot;x&quot;", "double quotes are escaped");
        check(escaped("it's") == "it&#39;s", "single quotes are escaped");
        check(escaped("").empty(), "empty text escapes to nothing");
        // The ampersand has to go first, or the escapes this writes get
        // escaped again on the way out.
        check(escaped("&lt;") == "&amp;lt;", "an already-escaped sequence is escaped once more");
        check(escaped("a<b>c&d") == "a&lt;b&gt;c&amp;d", "runs between escapes are preserved");
        check(escaped("<<>>") == "&lt;&lt;&gt;&gt;", "adjacent escapes do not swallow each other");
        // The case this exists for.
        check(escaped("\" onerror=alert(1) x=\"") == "&quot; onerror=alert(1) x=&quot;",
              "an SSID that tries to break out of an attribute cannot");
    }

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}
