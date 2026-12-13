"""MAVLink uplink of wind statistics as COMMAND_LONG MAV_CMD_USER_1 (31010), with ACK round-trip tracking.

The bridge has its own system id (not the GCS's) and sends no heartbeat, so it cannot mask the
vehicle's GCS-loss detection. See vehicle/scripts/modules/ds/wxlink.lua for the field layout.
"""

from __future__ import annotations

import os
import time
from collections import deque

os.environ.setdefault("MAVLINK20", "1")  # COMMAND_ACK.result_param2 (carries our seq) is a v2 extension
from pymavlink import mavutil

from .filters import WindStats

CMD_DS_WIND = 31010  # MAV_CMD_USER_1
FLAG_HEALTHY, FLAG_SIM = 1, 2


class Uplink:
    def __init__(self, url: str, target_system: int = 1, target_component: int = 1,
                 source_system: int = 252, source_component: int = 25, sim: bool = False):
        self.m = mavutil.mavlink_connection(url, source_system=source_system,
                                            source_component=source_component, autoreconnect=True)
        self.ts, self.tc, self.sim = target_system, target_component, sim
        self.seq = 0
        self.pending: dict[int, float] = {}
        self.rtt: deque[float] = deque(maxlen=50)
        self.sent = self.acked = self.denied = 0
        self.last_ack_t: float | None = None

    def send(self, st: WindStats) -> int:
        self.seq = (self.seq % (1 << 24)) + 1
        flags = (FLAG_HEALTHY if st.healthy else 0) | (FLAG_SIM if self.sim else 0)
        self.m.mav.command_long_send(self.ts, self.tc, CMD_DS_WIND, 0, st.w10, st.dir10, st.gust, st.w60,
                                     st.sigma_u, float(self.seq), float(flags))
        now = time.monotonic()
        self.pending[self.seq] = now
        for k in [k for k, t in self.pending.items() if now - t > 10]:
            del self.pending[k]
        self.sent += 1
        return self.seq

    def poll(self) -> None:
        while True:
            msg = self.m.recv_match(type="COMMAND_ACK", blocking=False)
            if msg is None:
                return
            if msg.command != CMD_DS_WIND:
                continue
            seq = getattr(msg, "result_param2", 0)
            t0 = self.pending.pop(seq, None)
            now = time.monotonic()
            if t0 is not None:
                self.rtt.append(now - t0)
            self.last_ack_t = now
            if msg.result == 0:
                self.acked += 1
            else:
                self.denied += 1

    @property
    def rtt_ms(self) -> float:
        return 1000 * sorted(self.rtt)[len(self.rtt) // 2] if self.rtt else float("nan")

    def link_age(self) -> float:
        return time.monotonic() - self.last_ack_t if self.last_ack_t else float("inf")
