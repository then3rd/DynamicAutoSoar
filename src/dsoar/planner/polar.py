"""Parabolic drag polar CD = CD0 + k*CL^2 <-> (Vc, (L/D)max) used by the paper."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .rayleigh import G

RHO0 = 1.225


@dataclass(frozen=True)
class Polar:
    mass: float  # kg
    area: float  # m^2 wing area
    cd0: float
    k: float
    rho: float = RHO0

    @classmethod
    def from_vc_ld(cls, mass: float, area: float, vc: float, ld: float, rho: float = RHO0) -> Polar:
        cl_star = 2 * mass * G / (rho * area * vc * vc)
        return cls(mass, area, cd0=cl_star / (2 * ld), k=1.0 / (2 * ld * cl_star), rho=rho)

    @property
    def cl_star(self) -> float:
        return math.sqrt(self.cd0 / self.k)

    @property
    def ld_max(self) -> float:
        return 1.0 / (2 * math.sqrt(self.cd0 * self.k))

    @property
    def vc(self) -> float:
        return math.sqrt(2 * self.mass * G / (self.rho * self.area * self.cl_star))

    @property
    def wing_loading_g_dm2(self) -> float:
        return self.mass * 1000 / (self.area * 100)

    def cd(self, cl: float) -> float:
        return self.cd0 + self.k * cl * cl
