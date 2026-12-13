"""JSON-over-UDP samples: the DIY ESP32 station and the simulator's station emulator.

One datagram per sample: {"spd": m/s, "dir": deg-from-true} (optional "t", ignored: receipt time is used,
so the station needs no clock)."""

from __future__ import annotations

import asyncio
import json
import time
from collections.abc import AsyncIterator

from ..filters import Sample
from .base import register


def parse_datagram(data: bytes, t: float) -> Sample | None:
    try:
        d = json.loads(data)
        return Sample(t, float(d["spd"]), float(d["dir"]) % 360.0)
    except (ValueError, KeyError, TypeError):
        return None


class _Proto(asyncio.DatagramProtocol):
    def __init__(self, q: asyncio.Queue):
        self.q = q

    def datagram_received(self, data, addr):
        s = parse_datagram(data, time.monotonic())
        if s:
            self.q.put_nowait(s)


@register("udp_json")
class UdpJson:
    def __init__(self, port: int = 14660, host: str = "0.0.0.0"):
        self.host, self.port = host, port

    async def samples(self) -> AsyncIterator[Sample]:
        q: asyncio.Queue = asyncio.Queue()
        transport, _ = await asyncio.get_running_loop().create_datagram_endpoint(
            lambda: _Proto(q), local_addr=(self.host, self.port))
        try:
            while True:
                yield await q.get()
        finally:
            transport.close()
