"""Sensor error model: turns the simulator's ideal sensor snapshot into what the controller would see.

Magnitudes are engineering estimates for RTK GPS + EKF3 + pitot on a hard-manoeuvring glider, not fits to
flight logs. Slow errors ("bias") wander as first-order Gauss-Markov processes, already present at t=0.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .glider import quat_from_dcm, quat_from_euler, quat_to_dcm


@dataclass
class SensorErrors:
    """1-sigma values; triples are NED (body x, y, z for the accelerometer)."""

    pos_noise: tuple = (0.02, 0.02, 0.04)  # m, RTK-fixed scatter
    pos_bias: tuple = (0.3, 0.3, 0.5)  # m, EKF drift between fixes, antenna lever arm; height is worse
    vel_noise: tuple = (0.1, 0.1, 0.15)  # m/s, GPS Doppler
    vel_bias: tuple = (0.15, 0.15, 0.2)  # m/s, EKF velocity error under sustained g
    att_noise: float = 0.3  # deg per axis, gyro noise and vibration
    att_bias: tuple = (1.5, 1.5, 3.0)  # deg, tilt about N and E (long turns hide gravity), heading (compass)
    acc_noise: float = 0.5  # m/s^2, airframe vibration left after filtering
    acc_bias: float = 0.2  # m/s^2, calibration and temperature
    tas_noise: float = 0.5  # m/s, pitot pressure noise and small-scale turbulence
    tas_scale: float = 0.03  # fraction, fixed per run: pitot position error and ARSPD_RATIO calibration
    tau_bias: float = 60.0  # s, correlation time of the wandering biases
    latency: float = 0.06  # s, fixed delay of p, v and tas: EKF output, pitot tubing and filter, script cycle


class SensorModel:
    """Seeded errors, all multiplied by `scale` (0 = ideal, 1 = realistic). Call apply() once per `dt`."""

    def __init__(self, scale: float, dt: float, seed: int = 0, err: SensorErrors | None = None):
        self.scale, self.err = scale, err or SensorErrors()
        self.rng = np.random.default_rng([seed, 1])  # not the wind field's stream, which uses `seed` alone
        e = self.err
        self.sigma_b = np.array([e.pos_bias, e.vel_bias, e.att_bias, (e.acc_bias,) * 3])
        self.bias = self.sigma_b * self.rng.standard_normal((4, 3))
        self.k_bias = math.exp(-dt / e.tau_bias)
        self.tas_gain = 1 + scale * e.tas_scale * self.rng.standard_normal()
        self.buf = deque(maxlen=round(scale * e.latency / dt) + 1)

    def apply(self, sens: dict) -> dict:
        """Copy of a Glider.sensors() dict with errors on p, v, q (and the matching R), f_body and tas."""
        if self.scale == 0:
            return sens
        e, k, rng = self.err, self.scale, self.rng
        self.bias = self.k_bias * self.bias
        self.bias += math.sqrt(1 - self.k_bias**2) * self.sigma_b * rng.standard_normal((4, 3))
        n = rng.standard_normal((4, 3))
        d_p, d_v, d_att, d_acc = k * (self.bias + n * np.array([e.pos_noise, e.vel_noise, (e.att_noise,) * 3,
                                                                (e.acc_noise,) * 3]))
        self.buf.append((sens["p"], sens["v"], sens["tas"]))
        p, v, tas = self.buf[0]
        R = quat_to_dcm(quat_from_euler(*np.radians(d_att))) @ sens["R"]
        tas = max(tas * self.tas_gain + k * e.tas_noise * rng.standard_normal(), 0.0)
        return {**sens, "p": p + d_p, "v": v + d_v, "q": quat_from_dcm(R), "R": R,
                "f_body": sens["f_body"] + d_acc, "tas": tas}
