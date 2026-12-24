"""Moment-based 6DOF glider for ArduPilot SITL (via the JSON backend), driven by servo PWM.

Component build-up, evaluated in the local airflow of each component so the shear layer acts on it:
- wing: N spanwise strips (local velocity incl. omega x r and the local wind at the strip), lift slope,
  parabolic drag, stall; ailerons on the outer strips
- horizontal tail at -l_t: lift slope with downwash, elevator, incidence trimmed for Vc at zero elevator
- vertical tail: side force from local sideslip, rudder
- dihedral effect as an explicit Cl_beta
- optional motor (SITL climb-out only; DS runs with throttle 0)
Damping (Clp, Cmq, Cnr) comes from the omega x r terms. Servo lag plus a rate limit on each surface.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from dsoar.planner.polar import Polar

from .glider import G, quat_to_dcm


@dataclass
class Airframe6:
    mass: float = 2.0
    span: float = 1.8
    area: float = 0.36
    vc: float = 16.0
    ld: float = 20.0
    inertia: tuple = (0.10, 0.07, 0.16)  # Ixx, Iyy, Izz kg m^2
    n_strips: int = 8
    cla_w: float = 5.1
    clmax: float = 1.15
    i_w_deg: float = 2.0
    x_w: float = 0.02  # wing a.c. ahead of CG (static margin ~0.1 c)
    cm0_w: float = -0.02
    l_t: float = 0.75
    s_ht: float = 0.045
    cla_t: float = 3.5
    deps_da: float = 0.35
    tau_e: float = 0.5
    s_vt: float = 0.03
    h_vt: float = 0.10
    cla_v: float = 3.0
    tau_r: float = 0.5
    cl_beta: float = -0.05
    ail_strips: int = 2  # per side, outermost
    dcl_ail: float = 2.0  # strip CL per rad aileron
    defl_max_deg: tuple = (20.0, 20.0, 25.0)  # aileron, elevator, rudder at full PWM
    servo_tau: float = 0.03
    servo_rate_dps: float = 600.0
    thrust_max: float = 25.0  # N at full throttle
    rho: float = 1.225

    @property
    def chord(self) -> float:
        return self.area / self.span


class Glider6:
    """State x = [p(3) NED, v(3) NED, q(4) body->NED, w(3) body rad/s, d(3) surface deflections rad]."""

    def __init__(self, af: Airframe6, wind, p, v, q):
        self.af = af
        pol = Polar.from_vc_ld(af.mass, af.area, af.vc, af.ld, af.rho)
        self.cd0, self.k = pol.cd0, pol.k
        self.I = np.array(af.inertia)
        self.wind = wind
        n = af.n_strips
        edges = np.linspace(-af.span / 2, af.span / 2, n + 1)
        ys = 0.5 * (edges[1:] + edges[:-1])
        # component reference points in body frame: wing strips, h-tail, v-tail
        self.r_w = np.stack([np.full(n, af.x_w), ys, np.zeros(n)], 1)
        self.r_ht = np.array([-af.l_t, 0.0, 0.0])
        self.r_vt = np.array([-af.l_t, 0.0, -af.h_vt])
        self.pts = np.vstack([self.r_w, self.r_ht, self.r_vt])
        side = np.sign(ys)
        outer = np.argsort(-np.abs(ys))[: 2 * af.ail_strips]
        self.ail_sign = np.zeros(n)
        self.ail_sign[outer] = -side[outer]  # +aileron: left strips gain lift, right lose -> roll right
        self.i_w = math.radians(af.i_w_deg)
        self.i_t = 0.0
        self.i_t = self._trim_tail_incidence()
        self.x = np.concatenate([p, v, q, np.zeros(3), np.zeros(3)]).astype(float)
        self.t = 0.0
        self.thr = 0.0
        self.last = {}
        self.f_contact = None  # NED specific force while touching the ground, which accelerometers feel

    # ---------------------------------------------------------------------------------------
    def _forces(self, x, d, thr):
        af = self.af
        p, v = x[0:3], x[3:6]
        q = x[6:10] / np.linalg.norm(x[6:10])
        w = x[10:13]
        R = quat_to_dcm(q)
        wind = self.wind.wind(p + self.pts @ R.T)  # NED wind at every component
        vloc = (v - wind) @ R + np.cross(w, self.pts)  # body-frame air-relative velocity per component
        F = np.zeros(3)
        M = np.zeros(3)
        rho = af.rho
        # wing strips
        vw = vloc[: af.n_strips]
        Vxz = np.maximum(np.hypot(vw[:, 0], vw[:, 2]), 0.1)
        alpha = np.arctan2(vw[:, 2], vw[:, 0]) + self.i_w
        cl = af.cla_w * alpha + af.dcl_ail * self.ail_sign * d[0]
        a_st = af.clmax
        over = np.abs(cl) > a_st
        cl = np.where(over, np.sign(cl) * a_st * np.maximum(0.4, 1 - 0.5 * (np.abs(cl) - a_st)), cl)
        cd = self.cd0 + self.k * cl * cl + np.where(over, 0.3 * (np.abs(alpha) - a_st / af.cla_w), 0.0)
        qs = 0.5 * rho * Vxz**2 * (af.area / af.n_strips)
        lift_dir = np.stack([vw[:, 2], np.zeros_like(Vxz), -vw[:, 0]], 1) / Vxz[:, None]
        drag_dir = -np.stack([vw[:, 0], np.zeros_like(Vxz), vw[:, 2]], 1) / Vxz[:, None]
        Fw = (qs * cl)[:, None] * lift_dir + (qs * cd)[:, None] * drag_dir
        F += Fw.sum(0)
        M += np.cross(self.r_w, Fw).sum(0)
        alpha_w_mean = float(np.mean(alpha))
        qbar_w = float(np.mean(qs)) * af.n_strips
        M[1] += qbar_w * af.chord * af.cm0_w
        # horizontal tail
        vt = vloc[af.n_strips]
        Vt = max(math.hypot(vt[0], vt[2]), 0.1)
        a_t = math.atan2(vt[2], vt[0]) + self.i_t - af.deps_da * alpha_w_mean
        cl_t = float(np.clip(af.cla_t * (a_t + af.tau_e * d[1]), -1.0, 1.0))
        q_t = 0.5 * rho * Vt * Vt * af.s_ht
        Ft = q_t * cl_t * np.array([vt[2], 0.0, -vt[0]]) / Vt - q_t * 0.01 * np.array([vt[0], 0.0, vt[2]]) / Vt
        F += Ft
        M += np.cross(self.r_ht, Ft)
        # vertical tail
        vv = vloc[af.n_strips + 1]
        Vv = max(math.hypot(vv[0], vv[1]), 0.1)
        beta_v = math.atan2(vv[1], vv[0])
        cy = float(np.clip(-af.cla_v * (beta_v + af.tau_r * d[2]), -1.0, 1.0))
        Fv = np.array([0.0, 0.5 * rho * Vv * Vv * af.s_vt * cy, 0.0])
        F += Fv
        M += np.cross(self.r_vt, Fv)
        # dihedral effect (CG sideslip)
        vc = vloc[: af.n_strips].mean(0)
        Vc = max(float(np.linalg.norm(vc)), 0.1)
        beta = math.asin(max(-1.0, min(1.0, vc[1] / Vc)))
        M[0] += 0.5 * rho * Vc * Vc * af.area * af.span * af.cl_beta * beta
        # motor
        F[0] += thr * af.thrust_max
        return R, F, M, wind, vc, Vc, alpha_w_mean, beta

    def _trim_tail_incidence(self) -> float:
        """Tail incidence giving zero pitching moment in wings-level flight at Vc, zero elevator."""
        af = self.af

        class _Calm:
            @staticmethod
            def wind(p):
                return np.zeros(np.shape(p))

        saved = getattr(self, "wind", None)
        self.wind = _Calm()
        cl_star = 2 * af.mass * G / (af.rho * af.area * af.vc**2)
        alpha_b = cl_star / af.cla_w - self.i_w
        v = np.array([af.vc * math.cos(alpha_b), 0.0, af.vc * math.sin(alpha_b)])  # body-frame air velocity
        x = np.concatenate([np.zeros(3), v, [1, 0, 0, 0], np.zeros(6)])

        def moment(it):
            self.i_t = it
            return self._forces(x, np.zeros(3), 0.0)[2][1]

        lo, hi = math.radians(-10), math.radians(10)
        mlo = moment(lo)
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            mm = moment(mid)
            if (mm > 0) == (mlo > 0):
                lo, mlo = mid, mm
            else:
                hi = mid
        self.wind = saved
        return 0.5 * (lo + hi)

    def deriv(self, x, d_cmd, thr):
        af = self.af
        d = x[13:16]
        R, F, M, *_ = self._forces(x, d, thr)
        w = x[10:13]
        wdot = (M - np.cross(w, self.I * w)) / self.I
        q = x[6:10] / np.linalg.norm(x[6:10])
        qw, qx, qy, qz = q
        wx, wy, wz = w
        qdot = 0.5 * np.array([-qx * wx - qy * wy - qz * wz, qw * wx + qy * wz - qz * wy,
                               qw * wy - qx * wz + qz * wx, qw * wz + qx * wy - qy * wx])
        a = R @ F / af.mass + np.array([0.0, 0.0, G])
        rate = math.radians(af.servo_rate_dps)
        ddot = np.clip((d_cmd - d) / af.servo_tau, -rate, rate)
        return np.concatenate([x[3:6], a, qdot, wdot, ddot])

    @staticmethod
    def pwm_to_cmd(pwm, af: Airframe6, chan=(0, 1, 3), thr_chan=2):
        """ArduPlane defaults: SERVO1 aileron, SERVO2 elevator, SERVO3 throttle, SERVO4 rudder.
        High elevator PWM is nose up; a positive elevator deflection here is trailing edge down."""
        def norm(us):
            return max(-1.0, min(1.0, (us - 1500) / 400.0)) if us else 0.0

        d = np.radians([norm(pwm[chan[0]]) * af.defl_max_deg[0], -norm(pwm[chan[1]]) * af.defl_max_deg[1],
                        norm(pwm[chan[2]]) * af.defl_max_deg[2]])
        thr = max(0.0, min(1.0, (pwm[thr_chan] - 1000) / 1000.0)) if pwm[thr_chan] else 0.0
        return d, thr

    def step(self, dt: float, d_cmd, thr: float = 0.0, ground=None) -> None:
        x = self.x
        v0 = x[3:6].copy()
        k1 = self.deriv(x, d_cmd, thr)
        k2 = self.deriv(x + 0.5 * dt * k1, d_cmd, thr)
        k3 = self.deriv(x + 0.5 * dt * k2, d_cmd, thr)
        k4 = self.deriv(x + dt * k3, d_cmd, thr)
        self.x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        self.x[6:10] /= np.linalg.norm(self.x[6:10])
        self.thr = thr
        self.t += dt
        if ground is not None:
            self.f_contact = None
            if self._ground(ground):
                self.f_contact = (self.x[3:6] - v0) / dt - np.array([0.0, 0.0, G])

    def _ground(self, terrain_h) -> bool:
        """Crude ground contact: no penetration, strong friction, attitude relaxes level."""
        h_g = terrain_h(self.x[0:3])
        if -self.x[2] < h_g:
            self.x[2] = -h_g
            if self.x[5] > 0:
                self.x[5] = 0.0
            self.x[3:5] *= 0.9
            self.x[10:13] *= 0.5
            return True
        return False

    def sensors(self) -> dict:
        R, F, _, wind, _, Vc, alpha, beta = self._forces(self.x, self.x[13:16], self.thr)
        f_body = F / self.af.mass if self.f_contact is None else self.f_contact @ R
        return {"p": self.x[0:3].copy(), "v": self.x[3:6].copy(), "q": self.x[6:10].copy(), "gyro": self.x[10:13].copy(),
                "accel_body": f_body, "tas": Vc, "alpha": alpha, "beta": beta, "R": R, "wind": wind[0]}
