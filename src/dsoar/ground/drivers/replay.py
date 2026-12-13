"""Replay a recorded raw CSV (columns t, speed, dir_from - as written by the bridge) in real time."""

from __future__ import annotations

import asyncio
import csv
import time
from collections.abc import AsyncIterator

from ..filters import Sample
from .base import register


@register("replay")
class Replay:
    def __init__(self, path: str, speedup: float = 1.0, loop: bool = False):
        self.path, self.speedup, self.loop = path, speedup, loop

    def _rows(self) -> list[tuple[float, float, float]]:
        with open(self.path, newline="") as f:
            return [(float(r["t"]), float(r["speed"]), float(r["dir_from"])) for r in csv.DictReader(f)]

    async def samples(self) -> AsyncIterator[Sample]:
        rows = self._rows()
        while True:
            if not rows:
                return
            t0_rec, t0 = rows[0][0], time.monotonic()
            for tr, spd, d in rows:
                delay = t0 + (tr - t0_rec) / self.speedup - time.monotonic()
                if delay > 0:
                    await asyncio.sleep(delay)
                yield Sample(time.monotonic(), spd, d)
            if not self.loop:
                return
