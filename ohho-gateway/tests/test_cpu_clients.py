# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""CPU gateway fixture: console, Android, and VR dial plans receive /odom.

Unity and Android are not started here. The three plans are the same URL,
token, and SPKI rules those clients implement.
"""

from __future__ import annotations

import asyncio
import json
from datetime import datetime, timedelta, timezone

import aiohttp
import pytest
from aiohttp import web

from ohho_gateway.cli import open_sites, prepare
from ohho_gateway.client_contract import (
    ClientContractError,
    default_client_url,
    plan_dial,
    ssl_context_for_pin,
)
from ohho_gateway.ohho_ports import GATEWAY, ROSBRIDGE

TOKEN = "ohho-test-token-0123456789"
WRONG = "ohho-test-token-wrong-value"
PIN = "sha256/AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA="
ODOM_X = 1.25
_ODOM = json.dumps(
    {
        "op": "publish",
        "topic": "/odom",
        "msg": {
            "pose": {
                "pose": {
                    "position": {"x": ODOM_X, "y": 0.5, "z": 0.0},
                    "orientation": {"x": 0, "y": 0, "z": 0, "w": 1},
                }
            },
            "twist": {
                "twist": {
                    "linear": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "angular": {"x": 0, "y": 0, "z": 0},
                }
            },
        },
    }
)
_SUBSCRIBE = json.dumps(
    {"op": "subscribe", "id": "odom-1", "topic": "/odom", "type": "nav_msgs/Odometry"}
)


def test_default_dials_are_the_gateway_not_rosbridge():
    assert GATEWAY != ROSBRIDGE
    for client in ("console", "apk", "vr"):
        url = default_client_url("192.168.1.100")
        assert url == f"wss://192.168.1.100:{GATEWAY}/rosbridge"
        assert not url.startswith("ws://")
        assert f":{ROSBRIDGE}" not in url
        dial = plan_dial(client, host="10.0.0.8", token=TOKEN, spki_pin=PIN)
        assert dial.url.startswith("wss://")
        assert f":{ROSBRIDGE}" not in dial.url
        assert TOKEN not in dial.redacted_url
    apk = plan_dial("apk", host="10.0.0.8", token=TOKEN, spki_pin=PIN)
    assert apk.headers["Authorization"] == f"Bearer {TOKEN}"
    assert "token=" not in apk.url
    console = plan_dial("console", host="10.0.0.8", token=TOKEN, spki_pin=PIN)
    vr = plan_dial("vr", host="10.0.0.8", token=TOKEN, spki_pin=PIN)
    assert console.headers == {}
    assert vr.headers == {}
    assert f"token={TOKEN}" in console.url
    assert f"token={TOKEN}" in vr.url
    past = datetime(2020, 1, 1, tzinfo=timezone.utc)
    now = datetime(2026, 1, 1, tzinfo=timezone.utc)
    with pytest.raises(ClientContractError, match="expired"):
        plan_dial("console", host="10.0.0.8", token=TOKEN, spki_pin=PIN, expires_at=past, now=now)
    with pytest.raises(ClientContractError, match="rosbridge port"):
        plan_dial("apk", host="10.0.0.8", token=TOKEN, spki_pin=PIN, port=ROSBRIDGE)


def _odom_app(frames: list, meta: list) -> web.Application:
    app = web.Application()

    async def handler(request: web.Request) -> web.WebSocketResponse:
        meta.append(
            {
                "path": request.path,
                "query": dict(request.query),
                "authorization": request.headers.get("Authorization"),
            }
        )
        socket = web.WebSocketResponse()
        await socket.prepare(request)
        async for message in socket:
            if message.type != aiohttp.WSMsgType.TEXT:
                break
            frames.append(message.data)
            try:
                payload = json.loads(message.data)
            except json.JSONDecodeError:
                continue
            if payload.get("op") == "subscribe" and payload.get("topic") == "/odom":
                await socket.send_str(_ODOM)
        return socket

    app.router.add_get("/", handler)
    app.router.add_get("/{tail:.*}", handler)
    return app


async def _listen(app: web.Application, runners: list) -> int:
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    site = web.TCPSite(runner, "127.0.0.1", 0)
    await site.start()
    runners.append(runner)
    return site._server.sockets[0].getsockname()[1]


async def _recv_odom(dial, cert_pem: bytes) -> dict:
    context = ssl_context_for_pin(dial.spki_pin, cert_pem)
    timeout = aiohttp.ClientTimeout(total=8)
    async with aiohttp.ClientSession(timeout=timeout) as session:
        socket = await session.ws_connect(
            dial.url,
            headers=dial.headers or None,
            ssl=context,
        )
        try:
            await socket.send_str(_SUBSCRIBE)
            message = await asyncio.wait_for(socket.receive(), 5)
        finally:
            await socket.close()
    assert message.type == aiohttp.WSMsgType.TEXT, dial.client
    body = json.loads(message.data)
    assert body["topic"] == "/odom", dial.client
    assert body["msg"]["pose"]["pose"]["position"]["x"] == ODOM_X
    return body


async def _expect_unauthorized(dial, cert_pem: bytes) -> None:
    context = ssl_context_for_pin(dial.spki_pin, cert_pem)
    timeout = aiohttp.ClientTimeout(total=8)
    async with aiohttp.ClientSession(timeout=timeout) as session:
        try:
            await session.ws_connect(dial.url, headers=dial.headers or None, ssl=context)
        except aiohttp.WSServerHandshakeError as exc:
            assert exc.status == 401, dial.client
            return
    raise AssertionError(f"{dial.client} was accepted")


async def _gateway(tmp_path, *, expires: str | None = None):
    frames: list = []
    meta: list = []
    runners: list = []
    listening = None
    try:
        ros_port = await _listen(_odom_app(frames, meta), runners)
        token_file = tmp_path / "token"
        token_file.parent.mkdir(parents=True, exist_ok=True)
        token_file.write_text(TOKEN + "\n", encoding="utf-8")
        argv = [
            "--state-dir",
            str(tmp_path / "state"),
            "--bind",
            "127.0.0.1",
            "--port",
            "0",
            "--plain-host",
            "127.0.0.1",
            "--plain-port",
            "0",
            "--tls-only",
            "--token-file",
            str(token_file),
            "--rosbridge",
            f"ws://127.0.0.1:{ros_port}",
            "--video",
            "http://127.0.0.1:9",
            "--foxglove",
            "ws://127.0.0.1:9",
        ]
        env = {}
        if expires is not None:
            env["OHHO_GATEWAY_TOKEN_EXPIRES_AT"] = expires
        prepared = prepare(argv, env=env)
        assert TOKEN not in prepared.banner
        listening = await open_sites(prepared)
        yield {
            "frames": frames,
            "meta": meta,
            "port": listening.tls_address[1],
            "pin": prepared.material.spki_pin,
            "cert": prepared.material.cert_path.read_bytes(),
        }
    finally:
        if listening is not None:
            await listening.runner.cleanup()
        for runner in runners:
            await runner.cleanup()


def test_three_clients_receive_odom_and_bad_tokens_are_rejected(tmp_path):
    async def body() -> None:
        async for gateway in _gateway(tmp_path / "ok"):
            pin = gateway["pin"]
            cert = gateway["cert"]
            port = gateway["port"]
            for client in ("console", "apk", "vr"):
                dial = plan_dial(client, host="127.0.0.1", token=TOKEN, spki_pin=pin, port=port)
                await _recv_odom(dial, cert)
            assert len(gateway["meta"]) == 3
            for seen in gateway["meta"]:
                assert seen["authorization"] is None
                assert "token" not in seen["query"]
                assert TOKEN not in json.dumps(seen)
            assert all(TOKEN not in frame for frame in gateway["frames"])

            before = len(gateway["meta"])
            for client in ("console", "apk", "vr"):
                wrong = plan_dial(client, host="127.0.0.1", token=WRONG, spki_pin=pin, port=port)
                await _expect_unauthorized(wrong, cert)
            assert len(gateway["meta"]) == before

            wrong_pin = plan_dial(
                "console",
                host="127.0.0.1",
                token=TOKEN,
                spki_pin=PIN,
                port=port,
            )
            with pytest.raises(aiohttp.ClientConnectorCertificateError):
                await _recv_odom(wrong_pin, cert)
            assert len(gateway["meta"]) == before

        past = (datetime.now(timezone.utc) - timedelta(seconds=5)).isoformat()
        async for gateway in _gateway(tmp_path / "expired", expires=past):
            before = len(gateway["meta"])
            for client in ("console", "apk", "vr"):
                dial = plan_dial(
                    client,
                    host="127.0.0.1",
                    token=TOKEN,
                    spki_pin=gateway["pin"],
                    port=gateway["port"],
                )
                await _expect_unauthorized(dial, gateway["cert"])
            assert len(gateway["meta"]) == before

    asyncio.run(body())
