# HttpText.hpp

## Purpose

`HttpText.hpp` is the text handling an HTTP server needs, and nothing else: split a
request line, find `Content-Length`, find where the header block ends, pull one field out
of a form body, and escape text on its way into a page. There is no server here — no
socket, no buffer ownership, no connection state. That belongs to whichever application
decides to serve something; what does **not** belong there is percent-decoding and HTML
escaping, because those are the two places where bytes that arrived from outside decide
what the parser does next, and they are worth having somewhere a host test can hammer
them under a sanitizer.

The caller it was written for is a WiFi provisioning portal, which serves one page listing
the access points a scan found and takes an SSID and a passphrase back.
Both halves of that are untrusted input: the SSID came off the air, and the form body came
from a browser.

This is a deliberately small subset of RFC 9112. No chunked transfer coding, no header
continuation lines, no multipart bodies, no keep-alive bookkeeping — a provisioning page is
one request and one response on a connection that then closes. Anything more would be
parsing surface added for no caller.

Everything is `constexpr` and allocation-free. The decoded form value is written into a
caller-supplied `std::span<char>`, so the caller owns the storage and its size is the
policy.

## Key types / API

### Request line

| Name | Signature |
|---|---|
| `RequestLine` | `std::string_view method, target, version` |
| `firstLine` | `constexpr std::string_view firstLine(std::string_view buffer)` |
| `parseRequestLine` | `constexpr std::optional<RequestLine> parseRequestLine(std::string_view buffer)` |
| `pathOf` | `constexpr std::string_view pathOf(std::string_view target)` |
| `maxRequestLine` | `256` |

`parseRequestLine` reads only up to the first CR or LF, so it can be handed the whole
receive buffer. It refuses an empty method or target, a missing version, a line longer than
`maxRequestLine`, and any target that does not begin with `/`. That last rule matters:
absolute-form targets (`GET http://elsewhere/ HTTP/1.1`) are legal in RFC 9112 for proxies,
this is not a proxy, and accepting one would let a request name somebody else's host in a
redirect built from it.

`pathOf` cuts a target at the first `?` or `#`.

### Header block

| Name | Signature |
|---|---|
| `headersEnd` | `constexpr std::optional<std::size_t> headersEnd(std::string_view buffer)` |
| `contentLength` | `constexpr std::optional<std::size_t> contentLength(std::string_view headers)` |
| `equalIgnoringCase` | `constexpr bool equalIgnoringCase(std::string_view a, std::string_view b)` |

`headersEnd` returns the index just past the blank line, accepting both `CRLFCRLF` and the
bare `LFLF` that hand-typed requests produce, and reporting whichever comes first. Being
strict there would mean a request every other server accepts hanging until the caller's idle
deadline, which reads as a broken device rather than a malformed request.

`contentLength` returns nothing both for "absent" and for "present but not a number this
can represent". The caller treats those the same — it does not read a body — which is the
safe direction: a length that wrapped would become a small number and the rest of the body
would then be parsed as the next request. Values above about a megabyte are refused for the
same reason.

### Form fields

| Name | Signature |
|---|---|
| `Field` | `std::string_view value`, `Field::Status status`, `explicit operator bool` |
| `Field::Status` | `ok`, `absent`, `tooLong`, `badEscape` |
| `formField` | `constexpr Field formField(std::string_view body, std::string_view key, std::span<char> out)` |
| `hexNibble` | `constexpr std::optional<std::uint8_t> hexNibble(char c)` |

Decodes one `application/x-www-form-urlencoded` field: `+` becomes a space, `%XX` becomes
that byte, and the value ends at the next `&`. The decoded bytes go into `out`, and the
returned `value` points into it, so `out` must outlive the result.

Two details are load-bearing.

The key is matched only at a field boundary — the search resumes just past an `&` and never
anywhere else — so `pass` does not match inside `bypass=` and does not match the *prefix* of
`passphrase=`. Substring matching works on every form anyone tries by hand and then quietly
returns the wrong field.

A value that does not fit in `out` is **refused**, not truncated: `Status::tooLong`. The
obvious shortcut is to clamp, and this project has already shipped that failure once — a
96-byte command buffer accepted a long passphrase, reported success, and joined nothing.
`Status` exists at all so the caller can say *why* to a person: "that passphrase is too long
for this device" is actionable and "could not read the form" is not.

### Escaping

| Name | Signature |
|---|---|
| `TextSink` | `concept TextSink = requires(S& sink, std::string_view text) { sink.put(text); }` |
| `putEscaped` | `template<TextSink S> constexpr void putEscaped(S& sink, std::string_view text)` |

Writes `text` into any sink with a `put(std::string_view)` — `TextWriter` in the application,
a string in the tests — escaping `&`, `<`, `>`, `"` and `'`. All five matter: `&` first so
the escapes this writes are not re-escaped, `<` and `>` because they end an element, and both
quote forms because they end an attribute. An SSID is 32 arbitrary bytes chosen by whoever
put the access point there, and this is the only thing between those bytes and the document.

Note what it does *not* do: it is HTML text and attribute escaping only. It is not safe for
interpolating into a `<script>` block or a URL, and nothing here does that.

## Tests

`test/net/test_http_text.cpp` — the request-line refusals, both header-block terminators,
`Content-Length` overflow, the field-boundary rules, every percent-decoding failure, the
too-long refusal, and the escaper including an SSID shaped to break out of an attribute.
Happy paths are additionally proved with `static_assert`, which is what shows no branch
depends on undefined behaviour to reach its answer. The suite builds with ASan and UBSan and
`-fno-sanitize-recover`, so an out-of-bounds read in any of these is a failed test.
