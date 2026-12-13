"""Ridge-crest wind field with a separated leeside shear layer.

Frame: local NED with the origin on the crest line at crest altitude (h = -z is height above crest).
The ridge is two-dimensional: the crest runs perpendicular to `lee_az`, the horizontal direction from
the crest into the lee. s is the horizontal distance downwind of the crest along `lee_az`.

Horizontal wind speed (along the wind's direction-to) is a tanh mixing layer
    u = W/2 * (1 + tanh(2 (h - z_s(s)) / delta(s)))
whose centre z_s follows the windward slope (a surface boundary layer) and, downwind of the crest,
separates and droops slowly (`droop`) while thickening (delta0 + k_delta*s). Below the layer in the lee
is a weak reverse-flow eddy that decays over `eddy_len`. The windward slope gets an updraft (flow
following the terrain), so the sim also supports ordinary slope soaring.
Gusts: Ornstein-Uhlenbeck on the speed and direction of the upper layer.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class RidgeWind:
    W: float = 10.0  # upper-layer wind m/s
    dir_from: float = 270.0  # meteorological direction wind blows FROM, deg true
    lee_az: float = 90.0  # azimuth from crest into the lee (crest-normal), deg true
    slope_w: float = 0.6  # windward slope (rise/run)
    slope_l: float = 1.2  # lee slope (drop/run)
    crest_r: float = 3.0  # crest rounding length m
    delta0: float = 2.0  # shear-layer thickness at the crest m
    k_delta: float = 0.12  # layer growth with distance downwind (mixing-layer spreading)
    droop: float = 0.05  # layer descent per metre downwind
    eddy: float = 0.15  # lee reverse-flow fraction of W
    eddy_len: float = 120.0  # m
    updraft_h: float = 15.0  # decay height of windward updraft m
    shear_above: float = 0.0  # extra fractional wind gradient above the layer, 1/m
    gust_sigma: float = 0.0  # OU std dev of W as fraction of W
    dir_sigma: float = 0.0  # OU std dev of direction, deg
    gust_tau: float = 4.0  # s
    seed: int | None = None
    _gw: float = field(default=0.0, init=False)
    _gd: float = field(default=0.0, init=False)
    _rng: np.random.Generator = field(init=False, repr=False)

    def __post_init__(self):
        self._rng = np.random.default_rng(self.seed)

    # --- time evolution -------------------------------------------------
    def step(self, dt: float) -> None:
        a = math.exp(-dt / self.gust_tau)
        b = math.sqrt(1 - a * a)
        self._gw = a * self._gw + b * self.gust_sigma * self._rng.standard_normal()
        self._gd = a * self._gd + b * self.dir_sigma * self._rng.standard_normal()

    @property
    def w_now(self) -> float:
        return self.W * (1.0 + self._gw)

    @property
    def dir_now(self) -> float:
        return self.dir_from + self._gd

    # --- geometry -------------------------------------------------------
    def lee_unit(self) -> np.ndarray:
        a = math.radians(self.lee_az)
        return np.array([math.cos(a), math.sin(a), 0.0])

    def to_ridge(self, p: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """NED points (...,3) -> (s, h)."""
        p = np.asarray(p, dtype=float)
        lu = self.lee_unit()
        return p[..., 0] * lu[0] + p[..., 1] * lu[1], -p[..., 2]

    def terrain_h(self, s):
        """Ground height above crest at downwind distance s (rounded wedge)."""
        s = np.asarray(s, dtype=float)
        r = self.crest_r
        rounded = np.sqrt(s * s + r * r) - r
        return np.where(s < 0, -self.slope_w * rounded, -self.slope_l * rounded)

    def layer(self, s):
        """(z_s, delta) of the shear layer at downwind distance s."""
        s = np.asarray(s, dtype=float)
        sp = np.maximum(s, 0.0)
        delta = self.delta0 + self.k_delta * sp
        zs = np.where(s < 0, self.terrain_h(s) + self.delta0 / 2, self.delta0 / 2 - self.droop * sp)
        return zs, delta

    # --- field ----------------------------------------------------------
    def wind(self, p) -> np.ndarray:
        """Wind velocity (NED, m/s, air moving toward) at NED point(s) p."""
        p = np.asarray(p, dtype=float)
        s, h = self.to_ridge(p)
        zs, delta = self.layer(s)
        W = self.w_now
        frac = 0.5 * (1.0 + np.tanh(2.0 * (h - zs) / delta))
        above = np.maximum(h - zs, 0.0)
        u = W * frac * (1.0 + self.shear_above * above)
        lee = s > 0
        u = u - np.where(lee, self.eddy * W * (1.0 - frac) * np.exp(-np.maximum(s, 0) / self.eddy_len), 0.0)
        # vertical: windward flow follows terrain; lee flow follows drooping layer
        hag = np.maximum(h - self.terrain_h(s), 0.0)
        w_up = np.where(
            lee, -self.droop * u * frac, self.slope_w * u * np.exp(-hag / self.updraft_h)
        )
        # u is along the wind's direction-to, projected so the cross-ridge component drives the profile
        to = math.radians(self.dir_now + 180.0)
        out = np.empty(np.shape(p))
        out[..., 0] = u * math.cos(to)
        out[..., 1] = u * math.sin(to)
        out[..., 2] = -w_up  # NED down
        return out

    def above_ground(self, p) -> np.ndarray:
        s, h = self.to_ridge(p)
        return h - self.terrain_h(s)
