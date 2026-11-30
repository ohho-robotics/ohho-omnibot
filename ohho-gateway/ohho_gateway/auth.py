# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Bearer and query-token checks.

Presented tokens are hashed before ``hmac.compare_digest`` so the compare
itself does not walk the configured token byte by byte.
"""

from __future__ import annotations

import hashlib
import hmac
import os
import secrets
from datetime import datetime, timedelta, timezone
from pathlib import Path

from ohho_gateway.errors import ConfigError

TOKEN_QUERY_PARAM = "token"
MIN_TOKEN_LENGTH = 16
MAX_TOKEN_LENGTH = 512
# Short-lived pairing code. Env tokens and explicit token files do not expire.
PAIRING_TTL_S = 600
_BEARER = "bearer"


def tokens_equal(presented: str, expected: str) -> bool:
    """Return True when the two strings are equal, in constant time."""
    presented_digest = hashlib.sha256(presented.encode("utf-8")).digest()
    expected_digest = hashlib.sha256(expected.encode("utf-8")).digest()
    return hmac.compare_digest(presented_digest, expected_digest)


def validate_configured_token(token: str) -> str:
    """Accept a configured token. The error text never includes the token."""
    cleaned = token.strip()
    if len(cleaned) < MIN_TOKEN_LENGTH or len(cleaned) > MAX_TOKEN_LENGTH:
        raise ConfigError(
            f"token must be {MIN_TOKEN_LENGTH} to {MAX_TOKEN_LENGTH} characters"
        )
    if any(character.isspace() for character in cleaned):
        raise ConfigError("token must not contain whitespace")
    return cleaned


def bearer_token(authorization: str | None) -> str | None:
    """Return the credential from ``Authorization: Bearer <token>``."""
    if not authorization:
        return None
    scheme, separator, credential = authorization.partition(" ")
    if separator != " " or scheme.lower() != _BEARER:
        return None
    credential = credential.strip()
    if not credential or any(character.isspace() for character in credential):
        return None
    return credential


def presented_token(authorization: str | None, query_token: str | None) -> str | None:
    """Header, query, or both when they match. A mismatch is unauthenticated."""
    header = bearer_token(authorization)
    query = query_token if query_token else None
    if header is not None and query is not None:
        if not tokens_equal(header, query):
            return None
        return header
    if header is not None:
        return header
    return query


def generate_pairing_code() -> str:
    return secrets.token_urlsafe(18)


def _read_token_file(path: Path) -> str:
    try:
        raw = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise ConfigError(f"cannot read token file: {path}") from exc
    return validate_configured_token(raw)


def _write_token_file(path: Path, token: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(token + "\n", encoding="utf-8")
    try:
        os.chmod(path, 0o600)
    except OSError:
        pass


def pairing_expiry_path(pairing_file: Path) -> Path:
    return pairing_file.with_name(pairing_file.name + ".expires")


def format_expiry(moment: datetime) -> str:
    if moment.tzinfo is None:
        moment = moment.replace(tzinfo=timezone.utc)
    return moment.astimezone(timezone.utc).isoformat(timespec="seconds")


def parse_expiry(value: str) -> datetime:
    text = value.strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    parsed = datetime.fromisoformat(text)
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


def token_is_expired(expires_at: datetime | None, now: datetime | None = None) -> bool:
    """True when ``expires_at`` is set and ``now`` is at or past it."""
    if expires_at is None:
        return False
    moment = now or datetime.now(timezone.utc)
    if moment.tzinfo is None:
        moment = moment.replace(tzinfo=timezone.utc)
    deadline = expires_at if expires_at.tzinfo else expires_at.replace(tzinfo=timezone.utc)
    return moment >= deadline


def _read_expiry(path: Path) -> datetime | None:
    if not path.is_file():
        return None
    try:
        if path.stat().st_size > 80:
            raise ConfigError("pairing expiry is not a timestamp")
        raw = path.read_text(encoding="utf-8")
    except OSError as exc:
        raise ConfigError("cannot read pairing expiry") from exc
    try:
        return parse_expiry(raw)
    except ValueError as exc:
        raise ConfigError("pairing expiry is not a timestamp") from exc


def _write_expiry(pairing_file: Path, moment: datetime) -> None:
    _write_token_file(pairing_expiry_path(pairing_file), format_expiry(moment))


def _new_pairing(pairing_file: Path, moment: datetime) -> tuple[str, datetime]:
    token = generate_pairing_code()
    deadline = (moment + timedelta(seconds=PAIRING_TTL_S)).astimezone(timezone.utc).replace(microsecond=0)
    _write_token_file(pairing_file, token)
    _write_expiry(pairing_file, deadline)
    return token, deadline


def resolve_token(
    *,
    env_token: str | None,
    token_file: Path | None,
    pairing_file: Path,
    now: datetime | None = None,
) -> tuple[str, str, datetime | None]:
    """Return ``(token, source, expires_at)``.

    ``source`` is ``env``, ``file``, ``pairing``, or ``generated``.
    Env and an explicit token file do not expire. A pairing code does.
    Env and an explicit token file are not echoed on the operator banner.
    A generated or remembered pairing code is.
    """
    moment = now or datetime.now(timezone.utc)
    if moment.tzinfo is None:
        moment = moment.replace(tzinfo=timezone.utc)
    if env_token is not None and env_token.strip() != "":
        return validate_configured_token(env_token), "env", None
    if token_file is not None:
        if not token_file.is_file():
            raise ConfigError(f"token file not found: {token_file}")
        return _read_token_file(token_file), "file", None
    if pairing_file.is_file():
        token = _read_token_file(pairing_file)
        deadline = _read_expiry(pairing_expiry_path(pairing_file))
        if deadline is None:
            deadline = (moment + timedelta(seconds=PAIRING_TTL_S)).astimezone(timezone.utc).replace(microsecond=0)
            _write_expiry(pairing_file, deadline)
            return token, "pairing", deadline
        if not token_is_expired(deadline, moment):
            return token, "pairing", deadline
    token, deadline = _new_pairing(pairing_file, moment)
    return token, "generated", deadline
