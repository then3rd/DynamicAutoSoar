"""Generic RS485 Modbus-RTU wind sensor (the common inexpensive ultrasonic and cup/vane transmitters).

Polls holding (fc 3) or input (fc 4) registers for speed and direction. Register addresses and scales
differ between vendors, so take them from the sensor's datasheet. Common defaults: slave 1, 9600 8N1,
speed at register 0 x0.01 m/s, direction at register 1 x1 deg. Self-contained RTU framing (no pymodbus).
"""

from __future__ import annotations

import asyncio
import struct
import time
from collections.abc import AsyncIterator

from ..filters import Sample
from .base import register


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def read_request(slave: int, fc: int, addr: int, count: int) -> bytes:
    pdu = struct.pack(">BBHH", slave, fc, addr, count)
    return pdu + struct.pack("<H", crc16(pdu))


def parse_response(resp: bytes, slave: int, fc: int, count: int) -> list[int] | None:
    n = 5 + 2 * count
    if len(resp) < n or resp[0] != slave or resp[1] != fc or resp[2] != 2 * count:
        return None
    if struct.unpack("<H", resp[n - 2:n])[0] != crc16(resp[: n - 2]):
        return None
    return list(struct.unpack(f">{count}H", resp[3: 3 + 2 * count]))


@register("modbus")
class ModbusUltrasonic:
    def __init__(self, port: str, baud: int = 9600, slave: int = 1, fc: int = 3, speed_reg: int = 0,
                 dir_reg: int = 1, speed_scale: float = 0.01, dir_scale: float = 1.0, rate_hz: float = 4.0):
        self.port, self.baud, self.slave, self.fc = port, baud, slave, fc
        self.speed_reg, self.dir_reg = speed_reg, dir_reg
        self.speed_scale, self.dir_scale, self.period = speed_scale, dir_scale, 1.0 / rate_hz

    def _poll(self, ser) -> Sample | None:
        lo = min(self.speed_reg, self.dir_reg)
        count = abs(self.speed_reg - self.dir_reg) + 1
        ser.reset_input_buffer()
        ser.write(read_request(self.slave, self.fc, lo, count))
        regs = parse_response(ser.read(5 + 2 * count), self.slave, self.fc, count)
        if regs is None:
            return None
        return Sample(time.monotonic(), regs[self.speed_reg - lo] * self.speed_scale,
                      (regs[self.dir_reg - lo] * self.dir_scale) % 360.0)

    async def samples(self) -> AsyncIterator[Sample]:
        import serial

        ser = serial.Serial(self.port, self.baud, timeout=0.3)
        loop = asyncio.get_running_loop()
        try:
            while True:
                t0 = time.monotonic()
                s = await loop.run_in_executor(None, self._poll, ser)
                if s:
                    yield s
                await asyncio.sleep(max(0.0, self.period - (time.monotonic() - t0)))
        finally:
            ser.close()
