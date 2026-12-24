import json
import math
import struct

import numpy as np
import pytest

from dsoar.sim.glider import quat_from_euler
from dsoar.sim.glider6dof import Airframe6, Glider6
from dsoar.sim.json_backend import FMT16, MAGIC16, Backend, parse_servo_packet
from dsoar.sim.windfield import RidgeWind


class Calm:
    @staticmethod
    def wind(p):
        return np.zeros(np.shape(p))


def glide(seconds=30.0, d=(0, 0, 0)):
    g = Glider6(Airframe6(), Calm(), np.array([0, 0, -500.0]), np.array([16.0, 0, 0.8]), quat_from_euler(0, 0, 0))
    for _ in range(int(seconds / 0.01)):
        g.step(0.01, np.radians(d))
    return g


def test_trimmed_glide_matches_design_polar():
    g = glide(40)
    p0 = g.x[0:3].copy()
    for _ in range(2000):  # average over 20 s (phugoid)
        g.step(0.01, np.zeros(3))
    dp = g.x[0:3] - p0
    ld = math.hypot(dp[0], dp[1]) / dp[2]
    assert ld == pytest.approx(19.0, abs=2.5)  # design 20, minus tail drag
    assert g.sensors()["tas"] == pytest.approx(16, abs=1.5)


def test_control_signs():
    g = glide(5, d=(8, 0, 0))
    roll = math.atan2(2 * (g.x[6] * g.x[7] + g.x[8] * g.x[9]), 1 - 2 * (g.x[7] ** 2 + g.x[8] ** 2))
    assert roll > 0.3  # +aileron rolls right
    g = glide(1.0, d=(0, -5, 0))  # trailing edge up -> nose up
    pitch = math.asin(2 * (g.x[6] * g.x[8] - g.x[9] * g.x[7]))
    assert pitch > 0.05


def test_spanwise_shear_rolls_aircraft():
    # at 90 deg bank the span is vertical across the layer: the upper (left) wing sits in more wind
    wf = RidgeWind(W=12, dir_from=270, lee_az=90, delta0=1.0, droop=0, k_delta=0)
    zs = float(wf.layer(30.0)[0])
    q = quat_from_euler(math.radians(90), 0, 0)  # heading north, right wing down
    p = np.array([0.0, 30.0, -zs])
    g = Glider6(Airframe6(), wf, p, np.array([30.0, 12.0 * 0.5, 0.0]), q)
    _, _, M, *_ = g._forces(g.x, np.zeros(3), 0.0)
    gc = Glider6(Airframe6(), Calm(), p, np.array([30.0, 0.0, 0.0]), q)
    _, _, Mc, *_ = gc._forces(gc.x, np.zeros(3), 0.0)
    assert abs(M[0] - Mc[0]) > 0.5  # N m: significant shear-induced rolling moment


def test_json_backend_protocol():
    wf = RidgeWind(W=10)
    be = Backend(wf)
    pwm = [1500] * 16
    pwm[2] = 1000
    pkt = struct.pack(FMT16, MAGIC16, 400, 1, *pwm)
    assert parse_servo_packet(pkt)[0:2] == (400, 1)
    out = be.handle(pkt)
    d = json.loads(out.decode().strip())
    assert set(d) >= {"timestamp", "imu", "position", "quaternion", "velocity", "airspeed"}
    assert d["timestamp"] == pytest.approx(1 / 400)
    # duplicate frame: no physics step, same timestamp
    assert json.loads(be.handle(pkt).decode())["timestamp"] == pytest.approx(1 / 400)
    for c in range(2, 400):
        be.handle(struct.pack(FMT16, MAGIC16, 400, c, *pwm))
    d = json.loads(be.handle(struct.pack(FMT16, MAGIC16, 400, 400, *pwm)).decode())
    assert d["timestamp"] == pytest.approx(1.0)
    # resting on the crest: stays on the ground, gravity reaction ~ 1 g up in body z
    assert abs(d["velocity"][2]) < 0.5
    assert d["imu"]["accel_body"][2] == pytest.approx(-9.8, abs=0.5)
    # SITL restart (frame count goes backwards) resets time
    d = json.loads(be.handle(struct.pack(FMT16, MAGIC16, 400, 1, *pwm)).decode())
    assert d["timestamp"] == pytest.approx(1 / 400)
    assert be.handle(b"garbage") is None


def test_servo_pwm_signs_and_takeoff():
    # ArduPlane: high elevator PWM is nose up
    d, thr = Glider6.pwm_to_cmd([1500, 1700, 2000, 1500], Airframe6())
    assert d[1] < 0 and thr == 1.0
    be = Backend(RidgeWind(W=10))
    for c in range(1200):
        be.handle(struct.pack(FMT16, MAGIC16, 400, c, 1500, 1500, 2000, *[1500] * 13))
    assert np.linalg.norm(be.g.x[3:6]) > 10  # full throttle gets it off the ground
