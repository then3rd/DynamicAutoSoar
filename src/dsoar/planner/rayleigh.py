"""Rayleigh-cycle model of dynamic soaring (Richardson 2012, "High-Speed Dynamic Soaring", RCSD).

Two horizontal layers: calm below, wind W above, separated by a thin shear layer. The glider flies a
near-circular loop of period t at mean airspeed V, crossing the layer twice per loop and gaining
airspeed dV = W at each crossing. Equation numbers refer to the paper's appendix. SI units throughout.
"""

from __future__ import annotations

import math

G = 9.80665
MPH = 0.44704  # m/s
FT = 0.3048  # m


def cos_bank(V: float, t: float) -> float:
    """Eq. 3: balanced circular flight at airspeed V and loop period t."""
    return 1.0 / math.sqrt((2 * math.pi * V / (G * t)) ** 2 + 1.0)


def load_factor(V: float, t: float) -> float:
    """n = 1/cos(phi); ~ 2*pi*V/(g*t) in fast DS."""
    return 1.0 / cos_bank(V, t)


def bank_deg(V: float, t: float) -> float:
    return math.degrees(math.acos(cos_bank(V, t)))


def glide_ratio(V: float, t: float, Vc: float, LD: float) -> float:
    """Eq. 2: V/Vz in a banked circle for a parabolic polar with max L/D `LD` at cruise speed Vc."""
    return 2 * LD / ((V / Vc) ** 2 + (Vc / (V * cos_bank(V, t))) ** 2)


def delta_v(V: float, t: float, Vc: float, LD: float) -> float:
    """Eq. 4: airspeed lost to drag per half loop = airspeed that each crossing must restore.

    In energy-neutral soaring this equals the wind step across the layer, i.e. the minimum wind W.
    """
    return G * t / (4 * LD) * ((V / Vc) ** 2 + (Vc / V) ** 2 + (2 * math.pi * Vc / (G * t)) ** 2)


w_required = delta_v  # alias: upper-layer wind needed for energy-neutral loops at (V, t)


def t_opt(V: float, Vc: float) -> float:
    """Eq. 5 (exact minimiser of Eq. 4 over t)."""
    return (2 * math.pi * Vc / G) / math.sqrt((V / Vc) ** 2 + (Vc / V) ** 2)


def t_opt_fast(V: float, Vc: float) -> float:
    """Eq. 6: fast-flight approximation 2*pi*Vc^2/(g*V)."""
    return 2 * math.pi * Vc**2 / (G * V)


def d_opt(Vc: float) -> float:
    """Eq. 9: optimum loop diameter, independent of airspeed."""
    return 2 * Vc**2 / G


def diameter(V: float, t: float) -> float:
    """Loop diameter d = V*t/pi."""
    return V * t / math.pi


def w_min(V: float, LD: float) -> float:
    """Eq. 7 (fast-flight): minimum wind for airspeed V at the optimum period."""
    return math.pi * V / LD


def v_max_fast(W: float, LD: float) -> float:
    """Eq. 8: V_max = (L/D)max * W / pi (fast flight, optimum period)."""
    return LD * W / math.pi


def t_for_load(V: float, n: float) -> float:
    """Shortest loop period with load factor <= n at airspeed V."""
    return 2 * math.pi * V / (G * math.sqrt(n * n - 1.0))


def _bisect(f, lo: float, hi: float, tol: float = 1e-6) -> float:
    flo = f(lo)
    if flo * f(hi) > 0:
        raise ValueError("root not bracketed")
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        fm = f(mid)
        if (fm > 0) == (flo > 0):
            lo, flo = mid, fm
        else:
            hi = mid
        if hi - lo < tol:
            break
    return 0.5 * (lo + hi)


def v_max(W: float, Vc: float, LD: float, t: float | None = None, v_hi: float = 400.0) -> float:
    """Largest mean airspeed sustainable in wind W (energy neutral), at fixed period t or at t_opt(V).

    delta_v rises with V above ~Vc, so this is the upper root of delta_v(V) = W.
    """

    def f(V):
        return delta_v(V, t if t is not None else t_opt(V, Vc), Vc, LD) - W

    lo = Vc  # delta_v is smallest near Vc; search above it
    if f(lo) > 0:
        raise ValueError(f"wind {W:.1f} m/s too weak to dynamic soar at all")
    return _bisect(f, lo, v_hi)
