#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Who may connect to the simulation rosbridge. No ROS imports.

Any web page can open a WebSocket to localhost, and a browser says which page
it is in the ``Origin`` header. A browser therefore needs an allowed origin
and the pairing code (``?token=``). A program on this machine sends no
``Origin`` and needs nothing. A program on another machine needs the code,
unless ``allow_native_lan`` is set for a client that cannot send one.
"""

import hmac
import ipaddress
import os
import secrets
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

TOKEN_ENV = "OHHO_SIM_TOKEN"
ORIGINS_ENV = "OHHO_SIM_ALLOWED_ORIGINS"
CONSOLE_ORIGIN = "https://console.ohho-robotics.com"
CLOSE_UNAUTHORIZED = 4401
CLOSE_FORBIDDEN_ORIGIN = 4403
_LOOPBACK_NAMES = frozenset({"localhost", "127.0.0.1", "::1"})


def load_token(environ=None, home=None):
    """Return the pairing code, creating and saving one on first use."""
    env = os.environ if environ is None else environ
    value = str(env.get(TOKEN_ENV, "")).strip()
    if value:
        return value
    path = Path(home or Path.home()) / ".ohho" / "sim-token"
    try:
        value = path.read_text(encoding="utf-8").strip()
    except OSError:
        value = ""
    if value:
        return value
    value = secrets.token_urlsafe(18)
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(value + "\n")
    except OSError:
        pass  # The code then lasts for this run only.
    return value


def is_loopback(host):
    try:
        address = ipaddress.ip_address(host)
    except ValueError:
        return host.lower() == "localhost"
    mapped = getattr(address, "ipv4_mapped", None)
    return (mapped or address).is_loopback


def origin_allowed(origin, environ=None):
    env = os.environ if environ is None else environ
    extra = {
        item.strip().rstrip("/")
        for item in str(env.get(ORIGINS_ENV, "")).split(",")
        if item.strip()
    }
    if origin.rstrip("/") in extra | {CONSOLE_ORIGIN}:
        return True
    parts = urlsplit(origin)
    return parts.scheme in ("http", "https") and parts.hostname in _LOOPBACK_NAMES


def refusal(origin, peer, uri, token, environ=None, allow_native_lan=False):
    """Return ``(close_code, reason)`` when a connection must be refused."""
    if origin is None:
        if allow_native_lan or is_loopback(peer):
            return None
    elif not origin_allowed(origin, environ):
        return CLOSE_FORBIDDEN_ORIGIN, "origin not allowed"
    presented = parse_qs(urlsplit(uri).query).get("token", [""])[0]
    if presented and hmac.compare_digest(presented.encode(), token.encode()):
        return None
    return CLOSE_UNAUTHORIZED, "pairing code required"
