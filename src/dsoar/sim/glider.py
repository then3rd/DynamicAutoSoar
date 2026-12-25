"""Rate-tracking rigid-body glider for closed-loop guidance tests.

Translational dynamics are full 3-D point-mass aerodynamics in a spatially varying wind (lift from angle of
attack, parabolic-polar drag, sideslip side force). Rotational dynamics are not modelled from moments.
Instead, body rates follow the commanded rates through a first-order lag, as ArduPilot's roll/pitch/yaw
rate controllers would. Angular acceleration is limited in proportion to dynamic pressure (control
power), and the fin weathervanes the nose into sideslip. This is the model for guidance development
(P2). The moment-based 6DOF for SITL/JSON is separate.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from dsoar.planner.polar import Polar

G = 9.80665


@dataclass
class GliderParams:
    mass: float | None = None  # default: 2 kg at Vc 16, scaled so that every Vc has the same stall margin
    area: float = 0.36
    vc: float = 16.0
    ld: float = 20.0
    cla: float = 5.2  # lift slope /rad (from zero-lift line)
    clmax: float = 1.15
    cyb: float = -0.35  # side-force slope /rad
    tau_rate: float = 0.05  # s, rate-loop lag
    rate_lim_dps: tuple = (360.0, 360.0, 180.0)  # ACRO_ROLL/PITCH/YAW_RATE
    acc_ref: float = 40.0  # rad/s^2 angular-accel capability at v_ref
    v_ref: float = 20.0
    k_beta: float = 3.0  # weathervane yaw rate per rad sideslip
    rho: float = 1.225

    def __post_init__(self):
        if self.mass is None:
            self.mass = 2.0 * (self.vc / 16.0) ** 2

    def polar(self) -> Polar:
        return Polar.from_vc_ld(self.mass, self.area, self.vc, self.ld, self.rho)


def quat_to_dcm(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quat_from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def quat_from_dcm(R: np.ndarray) -> np.ndarray:
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = 2 * math.sqrt(tr + 1)
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2 * math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = 2 * math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = 2 * math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


class Glider:
    """State: p (NED), v (ground vel NED), q (body->NED), w (body rates rad/s)."""

    def __init__(self, params: GliderParams, wind, p, v, q):
        self.P = params
        pol = params.polar()
        self.cd0, self.k = pol.cd0, pol.k
        self.wind = wind
        self.x = np.concatenate([p, v, q, np.zeros(3)]).astype(float)
        self.t = 0.0
        self.out = {}

    # unpacked views
    @property
    def p(self):
        return self.x[0:3]

    @property
    def v(self):
        return self.x[3:6]

    @property
    def q(self):
        return self.x[6:10]

    @property
    def w(self):
        return self.x[10:13]

    def aero(self, x):
        P = self.P
        p, v, q = x[0:3], x[3:6], x[6:10] / np.linalg.norm(x[6:10])
        R = quat_to_dcm(q)
        wind = self.wind.wind(p)
        va = v - wind
        V = max(float(np.linalg.norm(va)), 0.1)
        ub = R.T @ va
        alpha = math.atan2(ub[2], ub[0])
        beta = math.asin(max(-1.0, min(1.0, ub[1] / V)))
        a_stall = P.clmax / P.cla
        cl = P.cla * alpha
        cd_extra = 0.0
        if abs(alpha) > a_stall:  # post-stall: lift collapses, drag rises
            cl = math.copysign(P.clmax, alpha) * max(0.4, 1 - 2.0 * (abs(alpha) - a_stall))
            cd_extra = 1.2 * (abs(alpha) - a_stall)
        qbar = 0.5 * P.rho * V * V
        vhat = va / V
        zb, yb = R[:, 2], R[:, 1]
        ldir = -(zb - np.dot(zb, vhat) * vhat)
        ldir /= max(np.linalg.norm(ldir), 1e-9)
        ydir = yb - np.dot(yb, vhat) * vhat
        ydir /= max(np.linalg.norm(ydir), 1e-9)
        F = qbar * P.area * (cl * ldir - (self.cd0 + self.k * cl * cl + cd_extra) * vhat + P.cyb * beta * ydir)
        return R, F / P.mass, V, alpha, beta, wind, qbar

    def deriv(self, x, w_cmd):
        P = self.P
        _, f, V, _, beta, _, _ = self.aero(x)
        q, w = x[6:10] / np.linalg.norm(x[6:10]), x[10:13]
        lim = np.radians(P.rate_lim_dps)
        wc = np.clip(w_cmd, -lim, lim).copy()
        wc[2] += P.k_beta * beta
        acc_max = P.acc_ref * max(0.05, (V / P.v_ref) ** 2)
        wdot = np.clip((wc - w) / P.tau_rate, -acc_max, acc_max)
        qw, qx, qy, qz = q
        wx, wy, wz = w
        qdot = 0.5 * np.array([
            -qx * wx - qy * wy - qz * wz,
            qw * wx + qy * wz - qz * wy,
            qw * wy - qx * wz + qz * wx,
            qw * wz + qx * wy - qy * wx,
        ])
        a = f + np.array([0.0, 0.0, G])
        return np.concatenate([x[3:6], a, qdot, wdot])

    def step(self, dt: float, w_cmd) -> None:
        w_cmd = np.asarray(w_cmd, dtype=float)
        x = self.x
        k1 = self.deriv(x, w_cmd)
        k2 = self.deriv(x + 0.5 * dt * k1, w_cmd)
        k3 = self.deriv(x + 0.5 * dt * k2, w_cmd)
        k4 = self.deriv(x + dt * k3, w_cmd)
        self.x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        self.x[6:10] /= np.linalg.norm(self.x[6:10])
        self.t += dt

    def sensors(self) -> dict:
        """What the flight controller would see (ideal sensors)."""
        R, f, V, alpha, beta, wind, _ = self.aero(self.x)
        f_body = R.T @ f
        return {
            "p": self.p.copy(), "v": self.v.copy(), "q": self.q.copy(), "f_body": f_body, "tas": V,
            "alpha": alpha, "beta": beta, "wind": wind, "n": -f_body[2] / G, "R": R,
        }
