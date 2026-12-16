"""Access control for the field console.

Every request, HTTP or WebSocket, passes four checks before it reaches a
route. The first failure answers the request and nothing else runs:

1. Host. The Host header must name this machine: an IP literal, localhost,
   the machine's own host name, or a name the operator allowed. A page on a
   foreign domain that re-binds its DNS name to the companion's address
   (DNS rebinding) sends its own name and is refused with HTTP 400.
2. Origin. When the browser sends an Origin header, its scheme, host and
   port must be the request's own: the scheme the server saw (http, or
   https with --tls-cert; a ws or wss handshake comes from an http or https
   page) and the host and port of the Host header. A cross-site page,
   including a cross-site WebSocket, and a page of the same host on the
   other scheme, are refused with HTTP 403. The scheme is never read from a
   client header: X-Forwarded-Proto counts only when the operator names the
   reverse proxy with --forwarded-allow-ips, and then the server applies it
   to the request scheme before this check.
3. Token. A shared console token is required on every route except the
   static shell (CSS, JS, icons, manifest, service worker). It is accepted
   as "Authorization: Bearer <token>", as an "X-X500-Token" header, as a
   "token" query parameter, or as the console cookie. A missing or wrong
   token is HTTP 401 (a WebSocket is closed with code 1008 before it is
   accepted). Opening "/?token=<token>" once sets the cookie (HttpOnly,
   SameSite=Strict) and redirects to "/", so the bundled console and the
   iPad home-screen app need no further setup.
4. CSRF. A request that can change state (POST, PUT, PATCH, DELETE) must
   carry the "X-X500-CSRF: 1" header and a JSON content type. A cross-site
   form or a bodyless cross-site POST cannot set a custom header without a
   CORS preflight, and the console answers no preflight.

The token comes from the operator (--token, --token-file or the
X500_CONSOLE_TOKEN variable). Without one, a random token is generated at
start and printed with the console URL.
"""

from __future__ import annotations

import hmac
import ipaddress
import json
import os
import secrets
import socket
from dataclasses import dataclass, field
from http.cookies import SimpleCookie
from pathlib import Path
from typing import Any, Awaitable, Callable, Iterable
from urllib.parse import parse_qs, urlsplit

TOKEN_ENV = "X500_CONSOLE_TOKEN"
TOKEN_FILE_ENV = "X500_CONSOLE_TOKEN_FILE"
ALLOWED_HOSTS_ENV = "X500_ALLOWED_HOSTS"
COOKIE_NAME = "x500_console"
TOKEN_HEADER = "x-x500-token"
TOKEN_QUERY = "token"
CSRF_HEADER = "x-x500-csrf"
CSRF_VALUE = "1"
COOKIE_MAX_AGE_S = 365 * 24 * 3600
MIN_TOKEN_LENGTH = 16
SAFE_METHODS = frozenset({"GET", "HEAD", "OPTIONS"})
# The static shell: no telemetry, no control. Everything else needs the token.
PUBLIC_PATHS = frozenset({"/manifest.webmanifest", "/sw.js", "/apple-touch-icon.png"})
PUBLIC_PREFIXES = ("/static/",)
LOCAL_NAMES = frozenset({"localhost", "localhost.localdomain", "ip6-localhost", "ip6-loopback"})
WS_POLICY_VIOLATION = 1008
# The page scheme behind each request scheme: a ws:// handshake comes from an
# http page, a wss:// handshake from an https page.
PAGE_SCHEMES = {"http": "http", "https": "https", "ws": "http", "wss": "https"}
DEFAULT_PORTS = {"http": 80, "https": 443}

Scope = dict[str, Any]
Receive = Callable[[], Awaitable[dict[str, Any]]]
Send = Callable[[dict[str, Any]], Awaitable[None]]
ASGIApp = Callable[[Scope, Receive, Send], Awaitable[None]]


class TokenError(ValueError):
    """The console token is missing, unreadable or too short."""


def generate_token() -> str:
    return secrets.token_urlsafe(24)


def check_token(token: str) -> str:
    token = (token or "").strip()
    if len(token) < MIN_TOKEN_LENGTH:
        raise TokenError("the console token must be at least %d characters" % MIN_TOKEN_LENGTH)
    if any(c.isspace() or not c.isprintable() or c in ';,"\\' for c in token):
        raise TokenError("the console token must be printable, without spaces, quotes, commas or semicolons")
    return token


def load_or_create_token_file(path: Path | str) -> str:
    """Read the token stored in a file, or create the file with a new token (mode 0600)."""
    target = Path(path)
    try:
        return check_token(target.read_text(encoding="ascii"))
    except FileNotFoundError:
        pass
    except (OSError, UnicodeDecodeError) as exc:
        raise TokenError("cannot read the console token file %s: %s" % (target, exc)) from exc
    token = generate_token()
    target.parent.mkdir(parents=True, exist_ok=True)
    try:
        fd = os.open(str(target), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except FileExistsError:
        return check_token(target.read_text(encoding="ascii"))
    with os.fdopen(fd, "w", encoding="ascii") as handle:
        handle.write(token + "\n")
    return token


def machine_host_names() -> set[str]:
    """Names under which this machine is reached on a field network."""
    names: set[str] = set()
    for getter in (socket.gethostname, socket.getfqdn):
        try:
            name = getter().strip().lower().rstrip(".")
        except OSError:
            continue
        if name:
            names.add(name)
            short = name.split(".", 1)[0]
            names.add(short)
            names.add(short + ".local")
    return names


def _split_host(value: str) -> tuple[str, int | None] | None:
    """Host header or URL netloc to (lowercase host, port). None when malformed."""
    value = (value or "").strip()
    if not value or any(c.isspace() for c in value) or "@" in value or "/" in value:
        return None
    try:
        parts = urlsplit("//" + value)
        host = parts.hostname
        port = parts.port
    except ValueError:
        return None
    if not host:
        return None
    return host.lower().rstrip("."), port


def _is_ip_literal(host: str) -> bool:
    try:
        ipaddress.ip_address(host)
    except ValueError:
        return False
    return True


@dataclass
class ConsoleSecurity:
    """Token and host policy of one console application."""

    token: str
    allowed_hosts: set[str] = field(default_factory=set)
    allow_any_host: bool = False

    @classmethod
    def build(cls, token: str | None, extra_hosts: Iterable[str] = ()) -> "ConsoleSecurity":
        resolved = check_token(token) if token else check_token(os.environ.get(TOKEN_ENV) or generate_token())
        hosts = set(LOCAL_NAMES) | machine_host_names()
        env_hosts = [h for h in (os.environ.get(ALLOWED_HOSTS_ENV) or "").split(",") if h.strip()]
        allow_any = False
        for name in list(extra_hosts) + env_hosts:
            name = name.strip().lower().rstrip(".")
            if name == "*":
                allow_any = True
            elif name:
                hosts.add(name)
        return cls(resolved, hosts, allow_any)

    # Checks -------------------------------------------------------------

    def host_allowed(self, host_header: str) -> bool:
        parsed = _split_host(host_header)
        if parsed is None:
            return False
        host = parsed[0]
        if self.allow_any_host or _is_ip_literal(host):
            # A browser only sends an IP literal as Host when the page itself
            # was loaded from that address, so it cannot be DNS rebinding.
            return True
        return host in self.allowed_hosts

    @staticmethod
    def origin_allowed(origin: str, host_header: str, scheme: str) -> bool:
        """True when the Origin is this console: the same scheme, host and port as the request.

        scheme is the ASGI scope scheme, the transport the server itself
        terminated. It is compared exactly: an https page may not drive the
        console over http (or the reverse) even on the same host and port.
        """
        if origin.strip().lower() == "null":
            return False
        try:
            parts = urlsplit(origin.strip())
        except ValueError:
            return False
        if parts.scheme not in ("http", "https") or not parts.netloc or parts.path not in ("", "/"):
            return False
        request_scheme = PAGE_SCHEMES.get((scheme or "").strip().lower())
        if request_scheme is None or parts.scheme != request_scheme:
            return False
        origin_host = _split_host(parts.netloc)
        request_host = _split_host(host_header)
        if origin_host is None or request_host is None:
            return False
        origin_port = origin_host[1] or DEFAULT_PORTS[parts.scheme]
        request_port = request_host[1] or DEFAULT_PORTS[request_scheme]
        return origin_host[0] == request_host[0] and origin_port == request_port

    def token_matches(self, candidate: str | None) -> bool:
        if not candidate:
            return False
        return hmac.compare_digest(candidate.encode("utf-8", "replace"), self.token.encode("utf-8"))

    def request_token(self, headers: dict[str, str], query: dict[str, list[str]]) -> tuple[str | None, str]:
        """The first token the request carries and where it came from."""
        auth = headers.get("authorization", "")
        if auth[:7].lower() == "bearer ":
            return auth[7:].strip(), "bearer"
        if headers.get(TOKEN_HEADER):
            return headers[TOKEN_HEADER].strip(), "header"
        if query.get(TOKEN_QUERY):
            return query[TOKEN_QUERY][0], "query"
        cookie_header = headers.get("cookie", "")
        if cookie_header:
            jar: SimpleCookie = SimpleCookie()
            try:
                jar.load(cookie_header)
            except Exception:  # a malformed cookie header is just no token
                return None, "none"
            if COOKIE_NAME in jar:
                return jar[COOKIE_NAME].value, "cookie"
        return None, "none"


def is_public_path(path: str) -> bool:
    return path in PUBLIC_PATHS or any(path.startswith(prefix) for prefix in PUBLIC_PREFIXES)


def _headers(scope: Scope) -> dict[str, str]:
    out: dict[str, str] = {}
    for raw_name, raw_value in scope.get("headers") or ():
        name = raw_name.decode("latin-1").lower()
        value = raw_value.decode("latin-1")
        # A repeated header is joined, so a second Origin or Host cannot hide
        # (and fails the checks). Split cookie headers join with "; ".
        joiner = "; " if name == "cookie" else ", "
        out[name] = out[name] + joiner + value if name in out else value
    return out


LOGIN_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<title>X500 Field Console: sign in</title>
<style>
body { margin: 0; min-height: 100vh; display: flex; align-items: center; justify-content: center;
       background: #0b0f14; color: #d8e1ea; font: 16px -apple-system, system-ui, sans-serif; }
form { width: min(92vw, 380px); padding: 24px; border: 1px solid #263240; border-radius: 12px; background: #111821; }
h1 { margin: 0 0 8px; font-size: 18px; letter-spacing: 0.08em; }
p { margin: 0 0 16px; color: #8ea0b2; font-size: 14px; line-height: 1.4; }
input { box-sizing: border-box; width: 100%; padding: 12px; border-radius: 8px; border: 1px solid #263240;
        background: #0b0f14; color: inherit; font: inherit; }
button { margin-top: 12px; width: 100%; padding: 12px; border: 0; border-radius: 8px; background: #2f80ed;
         color: #fff; font: inherit; font-weight: 600; }
</style>
</head>
<body>
<form method="get" action="/">
<h1>X500 FIELD CONSOLE</h1>
<p>Enter the console token. It is printed when the console starts and stored in the token file on the companion.</p>
<input name="token" type="password" autocomplete="current-password" autocapitalize="off" spellcheck="false" required>
<button type="submit">OPEN CONSOLE</button>
</form>
</body>
</html>
"""


class ConsoleSecurityMiddleware:
    """Pure ASGI middleware that enforces ConsoleSecurity on HTTP and WebSocket scopes."""

    def __init__(self, app: ASGIApp, security: ConsoleSecurity) -> None:
        self.app = app
        self.security = security

    async def __call__(self, scope: Scope, receive: Receive, send: Send) -> None:
        kind = scope.get("type")
        if kind not in ("http", "websocket"):
            await self.app(scope, receive, send)
            return
        headers = _headers(scope)
        path = scope.get("path") or "/"
        method = "WEBSOCKET" if kind == "websocket" else str(scope.get("method", "GET")).upper()
        sec = self.security

        host = headers.get("host", "")
        if not sec.host_allowed(host):
            await self._refuse(scope, receive, send, 400, "INVALID_HOST", "the Host header does not name this console")
            return
        origin = headers.get("origin")
        if origin is not None and not sec.origin_allowed(origin, host, str(scope.get("scheme", "http"))):
            await self._refuse(scope, receive, send, 403, "FORBIDDEN_ORIGIN", "cross-origin requests are not allowed")
            return
        if kind == "http" and method in SAFE_METHODS and is_public_path(path):
            await self.app(scope, receive, send)
            return

        query = parse_qs((scope.get("query_string") or b"").decode("latin-1"), keep_blank_values=True)
        token, source = sec.request_token(headers, query)
        if not sec.token_matches(token):
            if kind == "http" and method in ("GET", "HEAD") and path == "/":
                await self._login_page(scope, send)
                return
            await self._refuse(scope, receive, send, 401, "UNAUTHORIZED", "a valid console token is required")
            return
        if kind == "http" and method == "GET" and path == "/" and source == "query":
            await self._set_cookie_and_redirect(scope, send)
            return

        if kind == "http" and method not in SAFE_METHODS:
            if headers.get(CSRF_HEADER, "").strip() != CSRF_VALUE:
                await self._refuse(
                    scope, receive, send, 403, "CSRF_HEADER_REQUIRED", "state-changing requests need the X-X500-CSRF: 1 header"
                )
                return
            media = headers.get("content-type", "").split(";", 1)[0].strip().lower()
            if media != "application/json":
                await self._refuse(
                    scope, receive, send, 415, "UNSUPPORTED_MEDIA_TYPE", "state-changing requests need Content-Type: application/json"
                )
                return
        await self.app(scope, receive, send)

    # Answers ------------------------------------------------------------

    async def _refuse(self, scope: Scope, receive: Receive, send: Send, status: int, code: str, message: str) -> None:
        if scope["type"] == "websocket":
            # Closing before accept makes the server refuse the handshake.
            await send({"type": "websocket.close", "code": WS_POLICY_VIOLATION, "reason": code})
            return
        body = json.dumps({"ok": False, "code": code, "message": message}).encode("ascii")
        headers = [
            (b"content-type", b"application/json"),
            (b"content-length", str(len(body)).encode("ascii")),
            (b"cache-control", b"no-cache, no-store, must-revalidate"),
        ]
        if status == 401:
            headers.append((b"www-authenticate", b'Bearer realm="x500-console"'))
        await send({"type": "http.response.start", "status": status, "headers": headers})
        await send({"type": "http.response.body", "body": body if scope.get("method") != "HEAD" else b""})

    async def _login_page(self, scope: Scope, send: Send) -> None:
        body = LOGIN_PAGE.encode("ascii")
        headers = [
            (b"content-type", b"text/html; charset=utf-8"),
            (b"content-length", str(len(body)).encode("ascii")),
            (b"cache-control", b"no-cache, no-store, must-revalidate"),
            (b"www-authenticate", b'Bearer realm="x500-console"'),
        ]
        await send({"type": "http.response.start", "status": 401, "headers": headers})
        await send({"type": "http.response.body", "body": body if scope.get("method") != "HEAD" else b""})

    async def _set_cookie_and_redirect(self, scope: Scope, send: Send) -> None:
        cookie = "%s=%s; Path=/; Max-Age=%d; HttpOnly; SameSite=Strict" % (COOKIE_NAME, self.security.token, COOKIE_MAX_AGE_S)
        if scope.get("scheme") == "https":
            cookie += "; Secure"
        headers = [
            (b"location", b"/"),
            (b"set-cookie", cookie.encode("latin-1")),
            (b"cache-control", b"no-cache, no-store, must-revalidate"),
            (b"referrer-policy", b"no-referrer"),
            (b"content-length", b"0"),
        ]
        await send({"type": "http.response.start", "status": 303, "headers": headers})
        await send({"type": "http.response.body", "body": b""})
