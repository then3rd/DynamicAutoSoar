"""Pick an operating point (airspeed, loop period, loop radius) for a wind, airframe and g-limit.

For each airspeed V the cheapest loop period is the larger of t_opt(V) (Eq. 5), the period that keeps
the load factor under n_max, and a minimum flyable period. delta_v is convex in t, so that choice
minimises the wind needed. The operating airspeed is the largest V whose required wind fits in the
usable wind, W_eff = derate * W. derate ~0.8 accounts for a finite-thickness (linear) shear layer
instead of the paper's ideal step, and should be refined from flight logs.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from . import rayleigh as r


@dataclass(frozen=True)
class OperatingPoint:
    wind: float  # m/s upper-layer wind used
    v: float  # mean airspeed m/s
    t: float  # loop period s
    radius: float  # m
    load: float  # load factor (g)
    bank_deg: float
    limited_by: str  # "t_opt" | "g-limit" | "t_min"

    @property
    def diameter(self) -> float:
        return 2 * self.radius


def period_for(V: float, vc: float, n_max: float, t_min: float = 0.0) -> tuple[float, str]:
    cands = {"t_opt": r.t_opt(V, vc), "g-limit": r.t_for_load(V, n_max), "t_min": t_min}
    name = max(cands, key=cands.get)
    return cands[name], name


def operating_point(
    wind: float, vc: float, ld: float, n_max: float, t_min: float = 0.0, derate: float = 0.8
) -> OperatingPoint:
    w_eff = wind * derate

    def excess(V):
        t, _ = period_for(V, vc, n_max, t_min)
        return r.delta_v(V, t, vc, ld) - w_eff

    if excess(vc) > 0:
        raise ValueError(f"wind {wind:.1f} m/s (eff {w_eff:.1f}) too weak for this airframe")
    V = r._bisect(excess, vc, 400.0)
    t, lim = period_for(V, vc, n_max, t_min)
    return OperatingPoint(wind, V, t, V * t / (2 * math.pi), r.load_factor(V, t), r.bank_deg(V, t), lim)


def radius_for(V: float, vc: float, n_max: float, r_min: float = 0.0, r_max: float = math.inf) -> float:
    """Loop radius command used on board (mirrors guidance.lua `plan_radius`)."""
    rr = max(vc * vc / r.G, V * V / (r.G * math.sqrt(n_max * n_max - 1.0)), r_min)
    return min(rr, r_max)
