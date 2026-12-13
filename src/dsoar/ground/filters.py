"""Wind statistics from a crest anemometer.

Speeds are scalar means. A vector mean under-reads in a turbulent crest flow, and DS energy scales with
the speed step across the layer, not the vector-averaged flow. Direction is a vector (circular) mean,
with Yamartino's sigma-theta as the turbulence-of-direction measure.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class Sample:
    t: float  # s (monotonic or unix, consistent per source)
    speed: float  # m/s
    dir_from: float  # deg true, direction the wind blows FROM


@dataclass(frozen=True)
class WindStats:
    t: float
    w10: float  # 10 s mean speed
    dir10: float  # 10 s circular-mean direction (from)
    gust: float  # max 3 s mean over 60 s
    w60: float  # 60 s mean speed
    sigma_u: float  # std dev of speed over 60 s
    sigma_dir: float  # Yamartino sigma-theta over 60 s, deg
    n: int  # samples in the last 10 s
    rate_hz: float
    healthy: bool
    age: float  # s since last sample


def circular_mean_deg(dirs) -> float:
    s = sum(math.sin(math.radians(d)) for d in dirs)
    c = sum(math.cos(math.radians(d)) for d in dirs)
    return math.degrees(math.atan2(s, c)) % 360.0


def yamartino_deg(dirs) -> float:
    n = len(dirs)
    if n < 2:
        return 0.0
    sa = sum(math.sin(math.radians(d)) for d in dirs) / n
    ca = sum(math.cos(math.radians(d)) for d in dirs) / n
    eps = math.sqrt(max(0.0, 1.0 - (sa * sa + ca * ca)))
    return math.degrees(math.asin(min(eps, 1.0)) * (1 + (2 / math.sqrt(3) - 1) * eps**3))


class WindFilter:
    def __init__(self, stale_s: float = 3.0, min_rate_hz: float = 0.5, mast_offset_deg: float = 0.0):
        self.buf: deque[Sample] = deque()
        self.stale_s = stale_s
        self.min_rate_hz = min_rate_hz
        self.offset = mast_offset_deg  # added to the sensor's direction (sensor north misalignment)

    def add(self, s: Sample) -> None:
        if not (0 <= s.speed < 80) or math.isnan(s.dir_from):
            return
        self.buf.append(Sample(s.t, s.speed, (s.dir_from + self.offset) % 360.0))
        while self.buf and self.buf[0].t < s.t - 60.0:
            self.buf.popleft()

    def _window(self, now: float, span: float) -> list[Sample]:
        return [s for s in self.buf if s.t > now - span]

    def stats(self, now: float) -> WindStats | None:
        if not self.buf:
            return None
        w10 = self._window(now, 10.0) or [self.buf[-1]]
        w60 = self._window(now, 60.0) or [self.buf[-1]]
        sp60 = [s.speed for s in w60]
        mean60 = sum(sp60) / len(sp60)
        sd60 = math.sqrt(sum((x - mean60) ** 2 for x in sp60) / len(sp60))
        # gust: max over 60 s of trailing 3 s means, evaluated at each sample
        gust = 0.0
        j = 0
        acc = 0.0
        for i, s in enumerate(w60):
            acc += s.speed
            while w60[j].t <= s.t - 3.0:
                acc -= w60[j].speed
                j += 1
            gust = max(gust, acc / (i - j + 1))
        age = now - self.buf[-1].t
        span = max(w10[-1].t - w10[0].t, 1e-6)
        rate = (len(w10) - 1) / span if len(w10) > 1 else 0.0
        healthy = age <= self.stale_s and (rate >= self.min_rate_hz or len(w10) == 1 and age < 1.0)
        return WindStats(
            t=now, w10=sum(s.speed for s in w10) / len(w10), dir10=circular_mean_deg([s.dir_from for s in w10]),
            gust=gust, w60=mean60, sigma_u=sd60, sigma_dir=yamartino_deg([s.dir_from for s in w60]),
            n=len(w10), rate_hz=rate, healthy=healthy, age=age,
        )
