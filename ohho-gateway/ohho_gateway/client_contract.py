# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Dial plans for the console, Android, and VR gateway clients.

The CPU fixture connects with these plans. Each client repository implements
the same URL, bearer-or-query token, and SPKI pin rules. None of them dial
the loopback rosbridge port from the vendored registry by default.
"""

from __future__ import annotations

import hmac
import re
import ssl
from dataclasses import dataclass
from datetime import datetime, timezone
from urllib.parse import quote

from cryptography import x509

from ohho_gateway.ohho_ports import GATEWAY, ROSBRIDGE
from ohho_gateway.tls import spki_pin

TOKEN_QUERY = "token"
ROSBRIDGE_PATH = "/rosbridge"
MIN_TOKEN_LENGTH = 16
MAX_TOKEN_LENGTH = 512
_SPKI = re.compile(r"^sha256/[A-Za-z0-9+/]+={0,2}$")
_CLIENTS = frozenset({"console", "apk", "vr"})


class ClientContractError(ValueError):
    """The dial plan is not usable. The message does not contain the token."""


@dataclass(frozen=True)
class Dial:
    client: str
    url: str
    headers: dict[str, str]
    spki_pin: str

    @property
    def redacted_url(self) -> str:
        return re.sub(r"([?&]token=)[^&]*", r"\1<redacted>", self.url, flags=re.IGNORECASE)


def gateway_rosbridge_url(host: str, port: int = GATEWAY) -> str:
    if port == ROSBRIDGE:
        raise ClientContractError("refusing the direct rosbridge port")
    if port < 1 or port > 65535:
        raise ClientContractError("gateway port is invalid")
    shown = host.strip()
    if ":" in shown and not shown.startswith("["):
        shown = f"[{shown}]"
    return f"wss://{shown}:{port}{ROSBRIDGE_PATH}"


def default_client_url(host: str = "192.168.1.100") -> str:
    url = gateway_rosbridge_url(host, GATEWAY)
    if url.startswith("ws://") or f":{ROSBRIDGE}" in url:
        raise ClientContractError("default dial must be the gateway")
    return url


def _usable_token(token: str, expires_at: datetime | None, now: datetime | None) -> str:
    cleaned = token.strip()
    if len(cleaned) < MIN_TOKEN_LENGTH or len(cleaned) > MAX_TOKEN_LENGTH or any(
        character.isspace() for character in cleaned
    ):
        raise ClientContractError("pairing code is not usable")
    if expires_at is not None:
        moment = now or datetime.now(timezone.utc)
        if moment.tzinfo is None:
            moment = moment.replace(tzinfo=timezone.utc)
        deadline = expires_at if expires_at.tzinfo else expires_at.replace(tzinfo=timezone.utc)
        if moment >= deadline:
            raise ClientContractError("pairing code has expired")
    return cleaned


def plan_dial(
    client: str,
    *,
    host: str,
    token: str,
    spki_pin: str,
    port: int | None = None,
    expires_at: datetime | None = None,
    now: datetime | None = None,
) -> Dial:
    """Build one client's dial.

    ``console`` and ``vr`` put the pairing code in ``?token=`` because those
    WebSocket stacks cannot set ``Authorization``. ``apk`` sends
    ``Authorization: Bearer`` and leaves the query empty. VR does not read a
    raw ``auth_token`` column; this function has no such argument.
    """
    if client not in _CLIENTS:
        raise ClientContractError("unknown client")
    cleaned = _usable_token(token, expires_at, now)
    pin = spki_pin.strip()
    if _SPKI.fullmatch(pin) is None:
        raise ClientContractError("SPKI pin must be sha256/<base64>")
    url = gateway_rosbridge_url(host, GATEWAY if port is None else port)
    if client == "apk":
        return Dial(client, url, {"Authorization": f"Bearer {cleaned}"}, pin)
    return Dial(
        client,
        f"{url}?{TOKEN_QUERY}={quote(cleaned, safe='')}",
        {},
        pin,
    )


def ssl_context_for_pin(expected_pin: str, cert_pem: bytes) -> ssl.SSLContext:
    """Trust ``cert_pem`` only when its SPKI pin matches.

    A mismatch loads no trust anchor, so the handshake fails. This is not a
    callback that accepts every certificate.
    """
    cert = x509.load_pem_x509_certificate(cert_pem)
    actual = spki_pin(cert)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.check_hostname = True
    context.verify_mode = ssl.CERT_REQUIRED
    try:
        matches = hmac.compare_digest(actual.encode("ascii"), expected_pin.encode("ascii"))
    except ValueError:
        matches = False
    if matches:
        context.load_verify_locations(cadata=cert_pem.decode("ascii"))
    return context
