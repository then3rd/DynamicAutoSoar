"""NMEA 0183 MWV sentences (most ultrasonic anemometers: Calypso, Gill, LCJ, many generic RS485/RS232 units).

  $WIMWV,<angle>,<R|T>,<speed>,<N|M|K|S>,<A|V>*hh
Angle is relative to the sensor's north mark: align the mark to true north, or set the bridge's
mast_offset_deg. Units: N knots, M m/s, K km/h, S statute mph.
"""

from __future__ import annotations

import asyncio
import time
from collections.abc import AsyncIterator

from ..filters import Sample
from .base import register

UNITS = {"N": 0.514444, "M": 1.0, "K": 1 / 3.6, "S": 0.44704}


def nmea_checksum_ok(line: str) -> bool:
    if "*" not in line:
        return True  # some sensors omit it
    body, cs = line[1:].split("*", 1)
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(cs[:2], 16)
    except ValueError:
        return False


def parse_mwv(line: str, t: float) -> Sample | None:
    line = line.strip()
    if not line.startswith("$") or line[3:6] != "MWV" or not nmea_checksum_ok(line):
        return None
    f = line.split("*")[0].split(",")
    if len(f) < 6 or f[5] != "A" or f[4] not in UNITS:
        return None
    try:
        angle, speed = float(f[1]), float(f[3]) * UNITS[f[4]]
    except ValueError:
        return None
    return Sample(t, speed, angle % 360.0)


@register("nmea_mwv")
class NmeaMwv:
    def __init__(self, port: str, baud: int = 4800):
        self.port, self.baud = port, baud

    async def samples(self) -> AsyncIterator[Sample]:
        import serial  # pyserial

        ser = serial.Serial(self.port, self.baud, timeout=0.2)
        loop = asyncio.get_running_loop()
        try:
            while True:
                raw = await loop.run_in_executor(None, ser.readline)
                if not raw:
                    continue
                s = parse_mwv(raw.decode("ascii", "replace"), time.monotonic())
                if s:
                    yield s
        finally:
            ser.close()
